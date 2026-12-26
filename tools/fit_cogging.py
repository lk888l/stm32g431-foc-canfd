#!/usr/bin/env python3
"""Fit a zero-mean periodic current map from a completed bidirectional slow scan.

Requires numpy. Calibration id/iq are in the commanded stator frame; rotate them
into the calibrated rotor frame before separating forward/reverse friction.
The generated map is specific to this motor and encoder mounting.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from cogging_model import profile_lines, quantize, validate_table


def fit(rows):
    if not rows or rows[-1]["calibration"] != 4 or rows[-1]["fault"]:
        raise ValueError("A successfully completed slow calibration is required")
    end = rows[-1]
    poles, direction, offset = end["pole_pairs"], end["direction"], end["offset"]
    if not 1 <= poles <= 32 or direction not in (-1, 1) or not np.isfinite(offset):
        raise ValueError("Invalid motor or encoder calibration")
    selected = [r for r in rows if r["calibration"] == 2 and not r["warnings"] & 3 and
                4000 < r["calibration_ticks"] < 3996000 and
                abs(r["calibration_ticks"] - 2000000) > 4000]
    if len(selected) < 1500:
        raise ValueError("Insufficient valid scan samples")
    p = np.array([r["position"] % 1 for r in selected])
    forward = np.array([r["calibration_ticks"] <= 2000000 for r in selected])
    delta = np.array([r["calibration_angle"] - r["position"] * 2 * np.pi * poles + offset for r in selected])
    if "encoder_table_q6" in end:
        table = validate_table(end["encoder_table_q6"], poles)
        # The field sweep always records raw position. Correct the angle for
        # the Park rotation only, leaving the torque map indexed by raw code.
        correction = np.interp(p * direction * 64, np.arange(64), table, period=64)
        delta -= direction * correction * (2*np.pi*poles / (64*16384))
    current = np.array([r["id"] for r in selected]) * np.sin(delta) + np.array([r["iq"] for r in selected]) * np.cos(delta)
    if not np.isfinite([p, current]).all():
        raise ValueError("Nonfinite position or current in scan")
    # Resolve the higher pole and slot harmonics of the 12-slot, 14-pole motor.
    high = [98, 112, 126, 140, 154, 168, 196, 210, 252] if poles == 7 else [110, 132, 176, 220, 264]
    harmonics = np.array(list(range(1, 97)) + high)
    phase = 2 * np.pi * p[:, None] * harmonics
    basis = np.column_stack((np.sin(phase), np.cos(phase)))
    model = np.column_stack((np.ones(len(p)), np.where(forward, 1, -1), basis))
    bins = np.floor(p * 128).astype(int)
    counts = [np.bincount(bins[forward == flag], minlength=128) for flag in (True, False)]
    if min(np.count_nonzero(c) for c in counts) < 126:
        raise ValueError("Scan does not cover a complete revolution in both directions")
    weight = 1 / np.maximum(1, np.where(forward, counts[0][bins], counts[1][bins]))
    weight /= weight.mean()
    penalty = np.concatenate(([0, 0], np.tile(1 + (harmonics / 100) ** 4, 2))) * len(p) * 1e-4
    robust = np.ones(len(p))
    for _ in range(4):
        w = weight * robust
        coefficients = np.linalg.solve(model.T @ (model * w[:, None]) + np.diag(penalty),
                                       model.T @ (current * w))
        residual = current - model @ coefficients
        robust = np.minimum(1, 0.025 / np.maximum(np.abs(residual), 1e-8))
    angles = np.arange(1024) / 1024
    grid_phase = 2 * np.pi * angles[:, None] * harmonics
    grid = np.column_stack((np.sin(grid_phase), np.cos(grid_phase)))
    table = grid @ coefficients[2:]
    amplitudes = np.hypot(coefficients[2:2 + len(harmonics)], coefficients[2 + len(harmonics):])
    summary = dict(samples=len(p), pole_pairs=poles, direction=direction, electrical_offset=offset,
                   forward_samples=int(forward.sum()), reverse_samples=int((~forward).sum()),
                   bias_a=float(coefficients[0]), friction_a=float(coefficients[1]),
                   fit_rms_a=float(np.sqrt(np.mean(residual ** 2))),
                   map_rms_a=float(np.sqrt(np.mean(table ** 2))), map_peak_a=float(np.max(np.abs(table))),
                   harmonics=sorted([dict(order=int(h), amplitude_a=float(a)) for h, a in zip(harmonics, amplitudes)],
                                    key=lambda v: -v["amplitude_a"])[:15])
    if not np.isfinite(table).all() or summary["map_peak_a"] > 0.3 or summary["fit_rms_a"] > 0.04:
        raise ValueError(f"Map fit rejected: {summary}")
    return table, summary


def repeated_fit(paths):
    """Average independently fitted, zero-mean maps on the same raw-code grid."""
    hashes, maps, fits = [], [], []
    sweeps = set()
    for path in paths:
        data = path.read_bytes()
        sha = hashlib.sha256(data).hexdigest()
        rows = json.loads(data)
        # Exclude metadata such as capture time and the final status sample.
        points = [(r["calibration_ticks"], r["position"], r["calibration_angle"], r["id"], r["iq"])
                  for r in rows if r["calibration"] == 2]
        fingerprint = hashlib.sha256(np.asarray(points, dtype="<f8").tobytes()).digest()
        if fingerprint in sweeps:
            raise ValueError("Repeated scan must be a separate run")
        sweeps.add(fingerprint)
        table, info = fit(rows)
        if fits and (info["pole_pairs"] != fits[0]["pole_pairs"] or info["direction"] != fits[0]["direction"]
                     or abs(np.angle(np.exp(1j*(info["electrical_offset"]-fits[0]["electrical_offset"])))) > .01):
            raise ValueError("Direction, pole pairs or calibration offset mismatch")
        hashes.append(sha)
        maps.append(table)
        fits.append(info)
    if len(maps) == 1:
        return maps[0], fits[0], hashes
    mean = np.mean(maps, axis=0)
    spread = [float(np.std(x-mean)) for x in maps]
    if max(spread) > .005:
        raise ValueError("Non-repeatable scan maps (more than 5 mA RMS from mean)")
    info = dict(pole_pairs=fits[0]["pole_pairs"], direction=fits[0]["direction"],
                electrical_offset=float(np.angle(np.mean(np.exp(1j*np.array(
                    [x["electrical_offset"] for x in fits])))) % (2*np.pi)),
                map_rms_a=float(np.std(mean)), map_peak_a=float(np.max(np.abs(mean))),
                friction_a=float(np.mean([x["friction_a"] for x in fits])),
                pass_rms_from_mean_a=spread, passes=fits)
    return mean, info, hashes


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path)
    parser.add_argument("--repeat", action="append", type=Path, default=[],
                        help="Additional independent slow scan on the same mounting (repeatable)")
    parser.add_argument("--header", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--gain", type=float, default=0.8)
    args = parser.parse_args(argv)
    if not 0 < args.gain <= 1:
        parser.error("gain must be in (0, 1]")
    table, summary, hashes = repeated_fit([args.scan, *args.repeat])
    values = quantize(table, 1.e-4, 3000)
    lines = ["#pragma once", "#include <array>", "#include <cstdint>", "namespace roller::control::cogging {",
             *(f"// Motor/encoder-specific slow scan SHA256: {sha}" for sha in hashes),
             f"inline constexpr float reference_offset = {summary['electrical_offset']:.9f}F;",
             f"inline constexpr unsigned pole_pairs = {summary['pole_pairs']};",
             f"inline constexpr int direction = {summary['direction']};",
             f"inline constexpr float gain = {args.gain:.6f}F;",
             *profile_lines({}),
             "inline constexpr std::array<std::int16_t, 1024> current_100ua{{"]
    lines += ["    " + ", ".join(str(v) for v in values[i:i + 16]) + "," for i in range(0, 1024, 16)]
    lines += ["}};", "} // namespace roller::control::cogging", ""]
    args.header.parent.mkdir(parents=True, exist_ok=True)
    args.header.write_bytes("\n".join(lines).encode("utf8"))
    summary.update(scan_sha256=hashes[0], gain=args.gain)
    if args.repeat:
        summary["scan_hashes"] = hashes
    args.report.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
