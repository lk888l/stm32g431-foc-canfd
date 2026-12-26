#!/usr/bin/env python3
"""Multi-pass G2208 calibration. 'run' moves the unloaded motor, never saves Flash.

Each slow pass publishes exactly the same 2 x 8000 points used by the MCU.
The first two passes are reference data. A third, independent pass must
agree with both. In case of a mismatch a fourth may replace one outlier.
"""
import argparse
import hashlib
from itertools import combinations
import json
import math
from pathlib import Path
import time

import numpy as np

from bench_stream import SweepStream
from cogging_model import CPR, validate_table
from stlink_bench import Bench, ROOT, require_current_feedback


def compare(a, b):
    poles = a.get("pole_pairs", 11)
    if poles != b.get("pole_pairs", 11) or a.get("direction") != b.get("direction"):
        raise ValueError("Cannot mix motors or directions")
    x = (validate_table(a["encoder_table_q6"], poles) - validate_table(b["encoder_table_q6"], poles)) / 64
    rms = float(np.sqrt(np.mean(x*x)))
    peak = float(np.max(abs(x)))
    delta = abs(math.remainder(a["offset"] - b["offset"], math.tau))
    return dict(rms_codes=rms, max_codes=peak, delta_rad=delta,
                ok=rms <= 1 and peak <= 3 and delta <= .01)


def consistent(scans):
    """Return two mutually consistent training passes and the current RAM pass."""
    last = len(scans)-1
    for i, j in combinations(range(last), 2):
        if all(compare(scans[a], scans[b])["ok"] for a, b in combinations((i, j, last), 2)):
            return [i, j, last]
    return []


def grid_rows(samples, end):
    poles, sign = end["pole_pairs"], end["direction"]
    if len(samples) != 16000 or sign not in (-1, 1) or poles not in (7, 11):
        raise ValueError("Expected a complete G2208 or 4015 sweep")
    rows = []
    for index, (d, q, raw, point) in enumerate(samples):
        if (point != index or not 0 <= raw < CPR or not math.hypot(d, q) < 1.2):
            raise ValueError(f"Incomplete or invalid sweep point {index}")
        tick = 125 + point*250
        travel = min(tick, 4000000-tick) / 2000000
        rows.append(dict(calibration=2, calibration_ticks=tick, warnings=0, position=(sign*raw % CPR)/CPR,
                         calibration_angle=(travel*poles % 1)*math.tau, id=d, iq=q))
    return [*rows, end]


def validate_scan(rows):
    """Validate the actual grid, even when replaying an archived file."""
    if len(rows) != 16001:
        raise ValueError("Need a full synchronous grid")
    end = rows[-1]
    if (end["calibration"] != 4 or end["fault"] or end["direction"] not in (-1, 1) or
            end["pole_pairs"] not in (7, 11) or not math.isfinite(end["offset"]) or
            end["driver_awake"] or end["pwm_channels"] or end["isr_max"] >= 8000 or
            not .95 <= end["calibration_concentration"] <= 1.001):
        raise ValueError("Invalid motor calibration")
    validate_table(end["encoder_table_q6"], end["pole_pairs"])
    for index, r in enumerate(rows[:-1]):
        tick = 125 + index*250
        phase = min(tick, 4000000-tick) * end["pole_pairs"] / 2000000
        code = r["position"] * CPR
        if (r["calibration"] != 2 or r["warnings"] & 3 or r["calibration_ticks"] != tick or
                not 0 <= code < CPR or int(code) != code or
                not abs(math.remainder(r["calibration_angle"]-phase*math.tau, math.tau)) < 1e-5 or
                not math.hypot(r["id"], r["iq"]) < 1.2):
            raise ValueError(f"Invalid calibration point {index}")
    # Exclude metadata so changing timestamps cannot count as a second pass.
    return hashlib.sha256(json.dumps(rows[:-1], sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def project(rows, order=4, binned=False, size=64):
    """Independent double precision replay, in ascending field coordinates."""
    if len(rows) != 16001:
        raise ValueError("Need a full synchronous grid")
    positions = np.array([r["position"] for r in rows[:-1]])
    # Positions in the log use the commanded direction. The MCU table
    # always uses raw SSI coordinates, including for reversed phase order.
    sign = rows[-1]["direction"]
    trace = np.unwrap(positions, period=1.) * (sign * CPR)
    field = sign * (np.arange(8000)+.5) / 8000
    center = (trace[:8000] + trace[:7999:-1])*.5
    origin = float(np.mean(center - field*CPR))
    delta = center - field*CPR - origin
    phase = math.tau * (field + origin/CPR)
    if binned:
        delta = delta.reshape(64, 125).mean(axis=1)
        phase = phase.reshape(64, 125).mean(axis=1)
    h = np.arange(1, order+1)
    coefficients = (2/len(delta)) * (delta @ np.exp(1j*np.outer(phase, h)))
    grid = math.tau * np.arange(size)/size
    def evaluate(angle):
        return (np.exp(-1j*np.outer(angle, h)) @ coefficients).real
    correction = -evaluate(grid - evaluate(grid)*math.tau/CPR)
    return correction, coefficients


def analyze(scans):
    if len(scans) not in (3, 4):
        raise ValueError("Three or four passes are required")
    digests = [validate_scan(scan) for scan in scans]
    if len(set(digests)) != len(scans):
        raise ValueError("Each calibration must be a separate sweep")
    ends = [s[-1] for s in scans]
    projections = [project(scan)[0] for scan in scans]
    errors = [float(max(abs(p - validate_table(e["encoder_table_q6"], e["pole_pairs"])/64)))
              for p, e in zip(projections, ends)]
    if max(errors) > .05:
        raise ValueError(f"Independent projection disagrees with MCU in encoder counts: {errors}")
    chosen = consistent(ends)
    stats = dict(accepted=bool(chosen), selected_passes=[i+1 for i in chosen],
                 grid_hashes=digests, projection_vs_mcu_max_codes=max(errors),
                 pairs={f"{i+1}-{j+1}": compare(ends[i], ends[j]) for i, j in combinations(range(len(ends)), 2)})
    if not chosen:
        return stats
    t = scans[chosen[-1]]
    projected = projections[chosen[-1]]
    stats["binning_delta_rms_codes"] = float(np.std(project(t, binned=True)[0]-projected))
    # Cross-pass repeatability is not absolute shaft angle accuracy.
    train = [scans[i] for i in chosen[:2]]
    stats["models"] = {}
    for order in (4, 8):
        hold, h = project(t, order)
        maps = [project(x, order)[0] for x in train]
        high = project(t, order, size=CPR)[0]
        interpolation = {}
        for n in (64, 128, 256):
            low = project(t, order, size=n)[0]
            interp = np.interp(np.arange(CPR)*n/CPR, np.arange(n), low, period=n)
            interpolation[n] = float(np.sqrt(np.mean((interp-high)**2)))
        stats["models"][order] = dict(order_amplitude_codes=abs(h).tolist(),
                                      interpolation_rms_codes=interpolation,
                                      repeat_rms_codes=float(np.sqrt(np.mean((np.mean(maps, axis=0)-hold)**2))))
    return stats


def acquire(bench, slow, history):
    bench.stop()
    state = bench.snapshot()
    require_current_feedback(state)
    if (state["fault"] or state["driver_awake"] or state["pwm_channels"] or
            state["pole_pairs"] != 7 or not abs(state["velocity"]) < .05 or
            not 10 < state["bus"] < 24 or not state["temperature"] < 55 or
            not math.isclose(state["current_limit"], .8, abs_tol=.001) or
            not math.isclose(state["kt"], .066, abs_tol=.001) or
            (slow and state["calibration"] != 4) or "roller_stream_generation" not in bench.symbols):
        raise RuntimeError(f"Expected an idle unloaded G2208 and current Bench firmware: {state}")
    history.append(state)
    stream = SweepStream(bench) if slow else None
    samples = []
    started = False
    last = 0
    start = time.monotonic()

    def refresh():
        nonlocal started, last
        now = time.monotonic()
        if now - start > (220 if slow else 25):
            raise TimeoutError("Calibration timeout")
        if now - last < .15:
            return
        last = now
        s = bench.snapshot()
        history.append(s)
        if (s["fault"] or s["calibration"] == 5 or not 10 < s["bus"] <= 24 or
                not s["temperature"] < 65 or s["isr_max"] >= 8000 or
                s["encoder_missed"] != state["encoder_missed"] or not math.hypot(s["id"], s["iq"]) < .45 or
                bench.read(bench.symbols["roller_calibration_guard"], 1)[0] != 1):
            raise RuntimeError(f"Calibration failed or out of bounds: {s}")
        started |= s["calibration"] in (1, 2, 3)

    try:
        bench.guard_calibration()
        bench.sdo(0x2100, 1, 0x776F6C73 if slow else 0x696C6163)
        if stream:
            for i in range(128):
                samples.extend(stream.next_block(refresh))
                if i % 8 == 7:
                    print(f"{time.monotonic()-start:.1f} s, {len(samples)}/16000 points, "
                          f"MCU {history[-1]['temperature']:.1f} °C", flush=True)
        while True:
            refresh()
            if started and history[-1]["calibration"] == 4:
                break
            time.sleep(.03)
    finally:
        bench.stop()
    end = bench.snapshot()
    if (end["driver_awake"] or end["pwm_channels"] or end["direction"] not in (-1, 1) or end["fault"] or
            end["calibration"] != 4 or end["calibration_concentration"] < .95):
        raise RuntimeError(f"Invalid calibration or unconfirmed shutdown: {end}")
    end["encoder_table_q6"] = bench.encoder_table()
    end["seconds"] = time.monotonic()-start
    return grid_rows(samples, end) if slow else [*history, end]


def run(bench, folder):
    scans = []
    for name in ("fast", "slow1", "slow2", "slow3", "slow4"):
        history = []
        print(f"Starting {name}", flush=True)
        try:
            rows = acquire(bench, name != "fast", history)
        finally:
            (folder / f"{name}-monitor.json").write_text(json.dumps(history), encoding="utf8")
        (folder / f"{name}.json").write_text(json.dumps(rows), encoding="utf8")
        print(f"{name} offset {rows[-1]['offset']:.6f} rad, max ISR {rows[-1]['isr_max']}", flush=True)
        if name != "fast":
            scans.append(rows)
        if len(scans) >= 3:
            metrics = analyze(scans)
            (folder / "quality.json").write_text(json.dumps(metrics, indent=2)+"\n", encoding="utf8")
            if metrics["accepted"]:
                return metrics
        time.sleep(2)
    raise RuntimeError("No repeatable validation pass. Do not save. Reset to recover the saved calibration.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="action", required=True)
    run_parser = sub.add_parser("run", help="Drive the unloaded motor for 10–14 min, RAM only")
    run_parser.add_argument("--elf", type=Path, default=ROOT / "build/Bench/canopen_foc.elf")
    run_parser.add_argument("--local-dump", action="store_true", help="Use RAM bursts with a local OpenOCD")
    run_parser.add_argument("--output", type=Path, required=True, help="New directory")
    sub.add_parser("analyze").add_argument("scans", type=Path, nargs="+")
    args = p.parse_args()
    if args.action == "run":
        args.output.mkdir(parents=True, exist_ok=False)
        with Bench(args.elf, local_dump=args.local_dump) as bench:
            result = run(bench, args.output)
    else:
        result = analyze([json.loads(path.read_bytes()) for path in args.scans])
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
