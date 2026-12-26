#!/usr/bin/env python3
"""Compare complete low-speed series of the same motor with a fixed encoder reference."""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
from statistics import median

from low_speed import ORDERS, reference, summarize


def measurement(record, table, cogging="on"):
    """Recompute the motion metrics from the samples, ignoring any cached summary."""
    r = record
    mode = r["mode"]
    rpm = r["target"] * 60
    state = r["initial"]
    profiles = {7: (.066, .1712), 11: (.23, .2996)}
    if state["pole_pairs"] not in profiles:
        raise ValueError("Unsupported motor")
    kt, limit = profiles[state["pole_pairs"]]
    h, off, c = r["hardware"], r["off"], r["continuous"]
    if (not r["completed"] or r.get("error") or mode not in ("mit", "velocity") or
            abs(rpm) not in (6, 12, 30) or r["kd"] != (.2 if mode == "mit" else 0) or r["ff"] or
            r["cogging"] != cogging or not r["encoder_enabled"] or not r["compact"] or
            state["direction"] != 1 or state["calibration"] != 4 or
            not math.isclose(state["kt"], kt, abs_tol=.0001) or
            not math.isclose(r["current_limit"], limit, abs_tol=.0001)):
        raise ValueError("Expected a completed trial with matching motor, compensation and setpoints")
    if (off["fault"] or off["driver_awake"] or off["pwm_channels"] or off["isr_max"] >= 8000 or
            off["encoder_missed"] or h["driver_awake"] or h["gpio_b_odr"] & 1024 or
            h["timer_ccer"] & 0x111 or h["adc_errors"] or h["encoder_errors"] or
            h["missed_frames"] or h["pwm_deferred"]):
        raise ValueError("Hardware, timing or shutdown check failed")
    s = summarize(r, table)
    if (s["turns"] * (1 if rpm > 0 else -1) < 4.9998 or s["bins_128"] < 124 or
            s["limit_fraction"] >= .01 or c["windows"] < round(1000*s["steady_s"])-10 or
            not 0 <= c["longest_ms"] <= c["slow_windows"] <= c["windows"] or
            abs(c["mean_directed_rpm"] - abs(s["mean_rpm"])) > .1):
        raise ValueError("Incomplete motion, monitor coverage or excessive current limiting")
    orders = {k: s["orders"][str(k)]["rpm"] for k in ORDERS}
    values = {k: s[k] for k in ("mean_rpm", "sd_10ms_rpm", "position_rms_deg", "feedback_sd_rpm",
                                "dq_rms_ma", "iq_error_ma")}
    values["second_deg"] = s["orders"]["2"]["position_deg"]
    values["continuous_sd_rpm"] = c["raw_sd_10ms_rpm"]
    return (mode, int(rpm)), dict(values=values, orders=orders, peak_a=s["peak_a"], turns=abs(s["turns"]),
                                 steady_s=s["steady_s"], sampled_s=s["sampled_s"], isr_max=off["isr_max"],
                                 monitor=c)


def aggregate(rows):
    def medians(key):
        return {k: median(x[key][k] for x in rows) for k in rows[0][key]}
    sd = [x["values"]["sd_10ms_rpm"] for x in rows]
    return dict(**medians("values"), count=len(rows), sd_range=[min(sd), max(sd)],
                orders=medians("orders"), max_sampled_a=max(x["peak_a"] for x in rows),
                min_directed_rpm=min(x["monitor"]["min_directed_rpm"] for x in rows),
                slow_windows=sum(x["monitor"]["slow_windows"] for x in rows),
                longest_ms=max(x["monitor"]["longest_ms"] for x in rows))


def read_series(folder, table, seen, cogging="on"):
    groups = defaultdict(list)
    images = set()
    files = {}
    for path in sorted(folder.glob("*.json")):
        data = path.read_bytes()
        r = json.loads(data)
        try:
            key, row = measurement(r, table, cogging)
        except (KeyError, ValueError, TypeError) as exc:
            raise ValueError(f"{path}: {exc}") from exc
        # Renaming a trace or editing metadata cannot turn it into another run.
        fingerprint = hashlib.sha256(json.dumps(r["captures"], sort_keys=True).encode()).digest()
        if fingerprint in seen:
            raise ValueError(f"Repeated capture: {path}")
        seen.add(fingerprint)
        files[path.name] = hashlib.sha256(data).hexdigest()
        images.add((r["bin_sha256"], r["map"]["sha256"], r["initial"]["pole_pairs"]))
        groups[key].append(row)
    if len(images) != 1 or len(groups) != 12 or min(map(len, groups.values())) < 3:
        raise ValueError(f"{folder}: need one image, both modes and directions, 6/12/30 rpm, >=3 runs each")
    rows = [x for group in groups.values() for x in group]
    image, header, poles = images.pop()
    info = dict(bin_sha256=image, header_sha256=header, files=files, pole_pairs=poles, cogging=cogging,
                isr_max=max(x["isr_max"] for x in rows),
                turns=sum(x["turns"] for x in rows), steady_s=sum(x["steady_s"] for x in rows),
                sampled_s=sum(x["sampled_s"] for x in rows),
                windows=sum(x["monitor"]["windows"] for x in rows))
    return info, {key: aggregate(group) for key, group in groups.items()}


def contrast(mode, rpm, before, after):
    h = max(before["orders"], key=before["orders"].get)
    def reduction(old, new):
        return 100*(1-new/old) if old else None
    sd = reduction(before["sd_10ms_rpm"], after["sd_10ms_rpm"])
    line = reduction(before["orders"][h], after["orders"][h])
    checks = dict(current=after["dq_rms_ma"] <= 1.1*before["dq_rms_ma"],
                  slow=after["longest_ms"] <= before["longest_ms"])
    if mode == "velocity":
        checks["mean"] = abs(after["mean_rpm"] - rpm) <= .01*abs(rpm)
    if abs(rpm) == 30:
        checks["speed_sd"] = sd is not None and sd >= (30 if mode == "mit" else 20)
        checks["dominant"] = line is not None and line >= 40
    checks = {k: bool(v) for k, v in checks.items()}
    return dict(mode=mode, target_rpm=rpm, before=before, after=after, dominant=h, sd_reduction_pct=sd,
                dominant_reduction_pct=line, checks=checks, passed=all(checks.values()))


def compare(before, after, table, baseline_off=False):
    seen = set()
    base, a = read_series(before, table, seen, "off" if baseline_off else "on")
    candidate, b = read_series(after, table, seen)
    if base["pole_pairs"] != candidate["pole_pairs"]:
        raise ValueError("Cannot compare different motors")
    pairs = [contrast(*k, a[k], b[k]) for k in sorted(a)]
    return dict(encoder_table_q6=table.tolist(), before=base, after=candidate, groups=pairs,
                passed=all(x["passed"] for x in pairs))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("before", type=Path)
    p.add_argument("after", type=Path)
    p.add_argument("--reference", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--baseline-off", action="store_true", help="Require disabled cogging in the first series")
    args = p.parse_args()
    report = compare(args.before, args.after, reference(args.reference), args.baseline_off)
    content = json.dumps(report, indent=2, allow_nan=False)
    with args.output.open("x", encoding="utf8") as stream:
        stream.write(content + "\n")
    for row in report["groups"]:
        print(row["mode"], row["target_rpm"], row["sd_reduction_pct"], row["checks"])
    if not report["passed"]:
        raise SystemExit("One or more validation targets not met")


if __name__ == "__main__":
    main()
