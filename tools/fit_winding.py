#!/usr/bin/env python3
"""Fit the G2208 equivalent phase R and L from saved 20 kHz Bench kind 11 traces.

Offline only. Each JSON file contains the starting calibration, its encoder_table_q6,
the temporary limit in A and trials with signed target and winding_capture() samples.
Use both directions and more than one limit. Overlapping windows are correlated.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from cogging_model import CPR, validate_table

DT = 1 / 20000
CLARKE = np.array([2/3, -1/3 + 1j/math.sqrt(3), -1/3 - 1j/math.sqrt(3)])
WIDTHS = (8, 12, 17)


def windows(record, width, ke):
    start = record["initial"]
    if (not record["completed"] or record["kind"] != 11 or not .1 <= record["limit"] <= .8 or
            start["pole_pairs"] != 7 or start["direction"] != 1 or start["calibration"] != 4 or
            not 0 <= start["offset"] < math.tau or start["fault"] or record["final"]["fault"]):
        raise ValueError("Expected a completed G2208 winding trace")
    table = validate_table(record["encoder_table_q6"], 7)
    for trial in record["trials"]:
        rows = trial["samples"]
        if len(rows) != 96 or any((b["samples"]-a["samples"]) & 0xffffffff != 1
                                  for a, b in zip(rows, rows[1:])):
            raise ValueError("Expected 96 consecutive PWM samples")
        abc = np.array([r["raw_abc"] for r in rows])
        voltage = np.array([complex(*r["applied_ab"]) for r in rows])
        mask, code, speed, iq = np.array([(r["mask"], r["encoder"], r["velocity"], r["iq_target"])
                                         for r in rows]).T
        sign = np.sign(trial["target"])
        if (not math.isfinite(trial["target"]) or abc.shape != (96, 3) or
                not np.isfinite(abc).all() or not np.isfinite(voltage).all() or
                not np.isfinite(speed).all() or not np.isfinite(iq).all() or
                not np.all((code >= 0) & (code < CPR) & (code == np.floor(code))) or
                not np.isin(mask, range(8)).all() or
                not sign * iq[0] >= .1 or max(abs(iq)) > record["limit"] + .001):
            raise ValueError("Invalid current step, angle or voltage samples")
        usable = (mask == 7) & (abs(abc.sum(axis=1)) <= .13)
        # Align the 1 ms difference and 0.25 ms filter to current sample time.
        # All windows end before the final 15 samples.
        omega = speed[15:] * math.tau
        correction = np.interp(code[:-15]/256, np.arange(64), table, period=64) / 64
        theta = (code[:-15] + correction) * (7 * math.tau / CPR) - start["offset"] + 31e-6 * 7 * omega
        unit_q = 1j * np.exp(1j * theta)
        net = voltage[:-15] - ke * omega * unit_q
        current = abc @ CLARKE
        # Approximate the odd voltage drop with a smooth per-phase sign.
        drop = np.tanh(abc/.035) @ CLARKE
        for i in range(1, 52):
            j = i + width
            if not usable[i:j+1].all():
                continue
            axis = sign * unit_q[(i+j)//2].conjugate()

            def average(x):
                return (axis * (x[i:j].sum() + .5 * (x[j]-x[i]))).real / width

            q = average(current)
            if q > .025:
                delta = (axis * (current[j]-current[i])).real / (width * DT * 1000)
                yield q, delta, average(drop), average(net), sign, record["limit"]


def fit(records, width, ke):
    if width not in WIDTHS or not math.isfinite(ke) or ke <= 0:
        raise ValueError("Invalid width or back EMF coefficient")
    rows = np.array([row for record in records for row in windows(record, width, ke)])
    if len(rows) < 30 or len(set(rows[:, 4])) != 2 or np.ptp(rows[:, 5]) < .04:
        raise ValueError("Need both directions and distinct step amplitudes with valid current samples")
    design, volts = rows[:, :3], rows[:, 3]
    weights = np.ones(len(rows))
    for _ in range(10):
        params, _, rank, _ = np.linalg.lstsq(design * weights[:, None], volts * weights, rcond=None)
        if rank != 3:
            raise ValueError("Winding parameters are unidentifiable")
        residual = design @ params - volts
        weights = np.sqrt(np.minimum(1, .115 / np.maximum(abs(residual), 1e-5)))
    if not np.isfinite(params).all() or min(params[:2]) <= 0:
        raise ValueError("Nonphysical fit")
    return dict(window_us=width * 50, windows=len(rows), resistance_ohm=float(params[0]),
                inductance_mh=float(params[1]), odd_drop_v=float(params[2]),
                residual_rms_v=float(np.sqrt(np.mean(residual**2))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path)
    parser.add_argument("--ke", type=float, default=.044)
    parser.add_argument("--report", required=True, type=Path)
    args = parser.parse_args()
    samples = [p.read_bytes() for p in args.traces]
    records = [json.loads(b) for b in samples]
    report = dict(ke=args.ke, sources=[dict(file=p.name, sha256=hashlib.sha256(b).hexdigest())
                                       for p, b in zip(args.traces, samples)],
                  fits=[fit(records, n, args.ke) for n in WIDTHS])
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(json.dumps(report["fits"], indent=2))


if __name__ == "__main__":
    main()
