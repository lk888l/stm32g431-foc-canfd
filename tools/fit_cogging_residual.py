"""Refine an installed periodic feedforward from compensated, bidirectional velocity traces."""
import argparse
import hashlib
import json
from pathlib import Path
import re

import numpy as np
from cogging_model import (DAMPING_GAIN, LEAD_S, PROFILE, map_info, predict,
                           profile_lines, sixth_cosine)


ORDERS = np.array([*range(1, 49), 50, 52, 55, 64, 66, 68, 72, 77, 88, 99, 110, 120, 132, 144, 165, 176, 198,
                   220, 264])
# The long sweeps also resolve sidebands of the stronger 48th and 66th
# orders. Keep the sparse fit for legacy captures with gaps in rotor angle.
DENSE_ORDERS = np.union1d(ORDERS, np.arange(1, 161))


def basis(phase, orders=ORDERS):
    a = 2 * np.pi * phase[:, None] * orders
    return np.column_stack((np.ones(len(a)), np.cos(a), np.sin(a)))


def load_trace(path, old, metadata, *, with_model=False):
    raw = path.read_bytes()
    r = json.loads(raw)
    state = r["initial"]
    if (not r["completed"] or r.get("error") or r["cogging"] != "on" or not 0 < abs(r["target"]) <= 0.25 or
            r.get("mode", "velocity") != "velocity" or not r.get("encoder_enabled", True) or
            not np.isfinite(state["offset"]) or not 0 < r["current_limit"] <= 4.9 or
            ("map" in r and r["map"]["sha256"] != metadata.get("sha256") and
             r["map"].get("sha256_lf", r["map"]["sha256"]) != metadata.get("sha256_lf")) or
            state["pole_pairs"] != metadata["pole_pairs"] or state["direction"] != metadata["direction"] or
            abs(np.angle(np.exp(1j * (state["offset"] - metadata["reference_offset"])))) > .1):
        raise ValueError(f"{path}: requires a completed low-speed trace with the matching map enabled")
    start = r["captures"][0][0]["samples"]
    rows = []
    for batch in r["captures"]:
        if any(((b["samples"]-a["samples"]) & 0xffffffff) != 20 for a, b in zip(batch, batch[1:])):
            raise ValueError(f"{path}: nonconsecutive trace")
        rows.extend(row for row in batch if ((row["samples"]-start) & 0xffffffff)/20000 >= r["settle"])
    if not rows:
        raise ValueError(f"{path}: no steady data")
    position, v, iq = np.array([(x["position"], x["velocity"], x["iq_target"]) for x in rows]).T
    if (not np.isfinite([position, v, iq]).all() or np.ptp(position) < 1 or
            np.max(np.abs(iq)) >= r["current_limit"] * .99):
        raise ValueError(f"{path}: coverage, feedback or saturation invalidates fit")
    # ABI 6 reports corrected output position. The cogging table always
    # follows the physical SSI code. Older captures predate the encoder LUT.
    modern = any("encoder" in x for x in rows)
    cosine = None
    if modern:
        codes = np.array([x.get("encoder", 16384) for x in rows])
        if not np.all((codes >= 0) & (codes < 16384)):
            raise ValueError(f"{path}: invalid raw encoder code")
        position = metadata["direction"] * codes / 16384
        if "encoder_table_q6" in r:
            cosine = sixth_cosine(codes, v, state, r["encoder_table_q6"])
    # ABI 6 introduced the implicit damper. The damped velocity controller
    # multiplies the installed (already gain-scaled) map by another 1.06.
    # Only use the flat part of the lead and gain schedules for fitting.
    gain = r.get("damping_gain", DAMPING_GAIN if modern else 1.)
    lead = r.get("lead_s", LEAD_S)
    if (not 0 < gain <= 2 or not 0 <= lead <= .002 or max(abs(v)) >= (2 if modern else 1)):
        raise ValueError(f"{path}: invalid feedforward model or speed outside low-speed schedule")
    model = dict(position=position, velocity=v, lead_s=lead, gain=gain, modern=modern,
                 sixth_cosine=cosine, target=iq)
    phase, applied = predict(old, model, metadata)
    trace = (phase, iq-applied, r["target"], hashlib.sha256(raw).hexdigest(), gain)
    return (*trace, model) if with_model else trace


def angle_fit(records, direction, orders=ORDERS):
    blocks = [x for x in records if x[2] * direction > 0]
    if not blocks:
        raise ValueError("Need both directions")
    phase = np.concatenate([x[0] for x in blocks])
    current = np.concatenate([x[1] for x in blocks])
    bins = (phase * 128).astype(int)
    counts = np.bincount(bins, minlength=128)
    if np.count_nonzero(counts) < 120:
        raise ValueError("Need more coverage of mechanical angle in each training direction")
    if len(orders) > len(ORDERS) and (len(phase) < 2048 or len(np.unique((phase * 512).astype(int))) < 508):
        raise ValueError("Dense fit needs at least 2048 samples and 508/512 angular bins per direction")
    # Give angular bins equal weight, even when the motor sticks briefly.
    w = 1 / counts[bins]
    w /= w.sum()
    penalty = np.r_[0., np.tile(.001 * (1 + (orders/100)**2), 2)]
    # A single direction can contain several minutes of 1 kHz samples.
    gram = np.diag(penalty)
    rhs = np.zeros_like(penalty)
    for start in range(0, len(phase), 4096):
        region = slice(start, start+4096)
        a = basis(phase[region], orders)
        gram += a.T @ (a * w[region, None])
        rhs += a.T @ (current[region] * w[region])
    return np.linalg.solve(gram, rhs)


def quantize(requested, scale, limit):
    """Bound the peak and exclude any DC component, including rounding error."""
    if not np.isfinite(requested).all() or not 0 < limit < 32768 or not 0 < scale <= 1.e-4:
        raise ValueError("Invalid table or quantizer bounds")
    units = requested / scale
    left, right = min(units), max(units)
    for _ in range(48):
        shift = (left + right) / 2
        precise = np.clip(units-shift, -limit, limit)
        if precise.mean() > 0:
            left = shift
        else:
            right = shift
    codes = np.rint(precise).astype(int)
    bias = int(codes.sum())
    if bias:
        sign = np.sign(bias)
        free = np.flatnonzero(codes*sign > -limit)
        order = np.argsort(((precise-codes)*sign)[free], kind="stable")
        codes[free[order[:abs(bias)]]] -= sign
    if codes.sum() or np.max(abs(codes)) > limit:
        raise ValueError("Cannot quantize a bounded zero-mean correction")
    return codes


def periodic_update(forward, reverse, orders, poles, electrical_weight):
    """Exclude DC and optionally shrink the line affected by phase-current zero shifts."""
    if not 0 <= electrical_weight <= 1:
        raise ValueError("Electrical fundamental weight must be in [0,1]")
    shared = (forward + reverse) / 2
    shared[0] = 0
    # A stationary error in the measured alpha/beta currents appears at
    # exactly one electrical rotation in q. It can vary between enables.
    lines = shared[1:].reshape(2, len(orders))
    lines[:, orders == poles] *= electrical_weight
    return shared


def delay_estimate(candidate, odd, speed, gain, orders=ORDERS):
    """Fit the direction-odd effort to a small phase lead at constant speed.

    Use strong lines only. Weak lines can be dominated by friction or current
    ripple. Report this as a diagnostic, never apply it to the static table.
    """
    spectrum = np.fft.rfft(candidate).conjugate()[orders] * (2*gain/len(candidate))
    weight = abs(spectrum) >= .010
    gradient = -2j * np.pi * speed * orders[weight] * spectrum[weight]
    if not gradient.size or not speed:
        return None
    cosine, sine = np.split(odd[1:], 2)
    residual = (cosine + 1j * sine)[weight]
    delay = np.vdot(gradient, residual).real / np.vdot(gradient, gradient).real
    return dict(extra_lead_s=float(delay), orders=orders[weight].tolist(),
                before_a=float(np.linalg.norm(residual)/np.sqrt(2)),
                after_a=float(np.linalg.norm(residual-delay*gradient)/np.sqrt(2)))


def validate_candidate(paths, test, candidate, profile):
    metrics = []
    for path, (_, residual, speed, digest, _, model) in zip(paths, test):
        _, static = predict(candidate, model, {})
        _, advanced = predict(candidate, model, dict(profile, sixth_a_per_rev_s=0))
        _, applied = predict(candidate, model, profile)
        target = model["target"]
        metrics.append(dict(file=path.name, sha256=digest, speed=speed, before_a=float(np.std(residual)),
                            static_a=float(np.std(target-static)), advanced_a=float(np.std(target-advanced)),
                            after_a=float(np.std(target-applied))))
    return metrics


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--base", type=Path, required=True, help="Exact header compiled into the training firmware")
    p.add_argument("--train", nargs="+", type=Path, required=True)
    p.add_argument("--validate", nargs="+", type=Path, required=True, help="Independent compensated traces")
    p.add_argument("--fraction", type=float, default=.8)
    p.add_argument("--dense", action="store_true", help="Include all mechanical orders through 160")
    p.add_argument("--electrical-weight", type=float, default=1.,
                   help="Fraction of the first electrical order update to retain across independent boots")
    p.add_argument("--extra-lead-us", type=float, default=0., help="Additional time lead in microseconds")
    p.add_argument("--phase-counts", type=float, default=0., help="Signed lead magnitude in raw SSI codes")
    p.add_argument("--sixth-ma", type=float, default=0., help="Electrical sixth order in mA/(rev/s)")
    p.add_argument("--header", type=Path, required=True)
    p.add_argument("--report", type=Path, required=True)
    args = p.parse_args(argv)
    if not 0 < args.fraction <= 1 or args.header.resolve() == args.base.resolve():
        p.error("Choose a fraction in (0,1] and a separate candidate header")
    if not (0 <= args.extra_lead_us <= 1000 and 0 <= args.phase_counts <= 5 and abs(args.sixth_ma) <= 12):
        p.error("Use 0–1000 us, 0–5 encoder counts and at most 12 mA/(rev/s)")
    profile = dict(extra_lead_s=args.extra_lead_us*1e-6, phase_lead_counts=args.phase_counts,
                   sixth_a_per_rev_s=args.sixth_ma*.001)
    meta, old = map_info(args.base)
    train = [load_trace(f, old, meta, with_model=True) for f in args.train]
    test = [load_trace(f, old, meta, with_model=True) for f in args.validate]
    # Reject replay of the same samples even if the summary or file name changed.
    fingerprints = {hashlib.sha256(np.stack((m["position"], m["velocity"], m["target"])).tobytes()).digest()
                    for *_, m in train+test}
    if (len(fingerprints) != len(train+test) or
            {np.sign(x[2]) for x in test} != {-1, 1}):
        raise ValueError("Require independent validation in both directions")
    if len({x[4] for x in train + test}) != 1:
        raise ValueError("Do not mix different controller gain schedules")
    damping_gain = train[0][4]
    orders = DENSE_ORDERS if args.dense else ORDERS
    forward, reverse = (angle_fit(train, sign, orders) for sign in (1, -1))
    shared = periodic_update(forward, reverse, orders, meta["pole_pairs"], args.electrical_weight)
    grid = np.arange(1024) / 1024
    requested = old + (basis(grid, orders) @ shared) * (args.fraction / damping_gain)
    # Retain the installed peak bound and a zero-mean table after clipping.
    scale = meta["gain"] * 1e-4
    codes = quantize(requested, scale, round(max(abs(old))/scale))
    candidate = codes * (meta["gain"] * 1e-4)
    correction = candidate - old
    metrics = validate_candidate(args.validate, test, candidate, profile)
    if max(abs(correction)) > .12 or max(abs(old + correction)) > .25:
        raise ValueError("Candidate exceeds low-speed feedforward bounds")
    summary = dict(base_sha256=meta["sha256"], base_lf_sha256=meta["sha256_lf"],
                   damping_gain=damping_gain, profile=profile, dense=args.dense,
                   electrical_weight=args.electrical_weight,
                   train=[dict(file=f.name, sha256=x[3]) for f, x in zip(args.train, train)], validation=metrics,
                   fraction=args.fraction, forward_bias_a=forward[0], reverse_bias_a=reverse[0],
                   direction_odd_a=(forward[0]-reverse[0])/2, direction_even_a=(forward[0]+reverse[0])/2,
                   correction_peak_a=float(max(abs(correction))), correction_rms_a=float(np.std(correction)),
                   candidate_peak_a=float(max(abs(candidate))), candidate_mean_a=float(np.mean(candidate)),
                   dominant_orders=sorted([dict(order=int(h), amplitude_a=float(v)) for h,v in
                        zip(orders, np.hypot(*np.split(shared[1:], 2)))], key=lambda x:-x["amplitude_a"])[:8])
    if len({abs(x[2]) for x in train}) == 1:
        summary["directional_delay"] = delay_estimate(candidate, (forward-reverse)/2,
                                                       abs(train[0][2]), damping_gain, orders)
    args.report.write_text(json.dumps(summary, indent=2)+"\n", encoding="utf8")
    print(json.dumps(summary, indent=2))
    if any(x["after_a"] >= x["before_a"] for x in metrics):
        raise ValueError("Held-out feedback did not improve in every validation run")
    if any(profile.values()) and any(x["after_a"] >= x["static_a"] for x in metrics):
        raise ValueError("Dynamic terms did not improve the static map in every validation run")
    source = args.base.read_text(encoding="utf8")
    for key in PROFILE:
        source = re.sub(rf"^inline constexpr float {key} = .*?;\n", "", source, flags=re.M)
    source = source.replace("inline constexpr std::array", "\n".join(profile_lines(profile))+
                            "\ninline constexpr std::array", 1)
    table = re.search(r"(current_100ua\{\{)(.*?)(\}\};)", source, re.S)
    rows = "\n".join("    " + ", ".join(map(str, codes[i:i+16])) + "," for i in range(0, 1024, 16))
    refined = source[:table.start(2)] + "\n" + rows + "\n" + source[table.end(2):]
    refined = refined.replace("inline constexpr float reference_offset",
                              "// Bidirectional velocity residual fit, base map SHA256 (LF): " +
                              summary["base_lf_sha256"] + "\ninline constexpr float reference_offset", 1)
    args.header.write_bytes(refined.encode("utf8"))


if __name__ == "__main__":
    main()
