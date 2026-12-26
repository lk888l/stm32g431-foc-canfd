#!/usr/bin/env python3
"""Unloaded MIT trials with a running OpenOCD server and a matching Bench ABI 6 image.

The SWD transport exercises the CANopen state machine. It bypasses USB and
physical CAN. Each capture is contiguous. The readout gaps between captures
must never be treated as one PWM period.
"""
import argparse
import json
import math
from pathlib import Path
import statistics
import struct
import time

from stlink_bench import Bench, MODES, ROOT, finite_between, require_current_feedback


def position_speeds(codes, stride):
    """rpm from modulo 14-bit codes at 1 kHz. All supported speeds are below half a turn per window."""
    return [(((b - a + 8192) % 16384) - 8192) * 60000 / (16384 * stride)
            for a, b in zip(codes, codes[stride:])]


def step_response(rows, speed):
    """Report the 1 kHz feedback response relative to the first observed current command."""
    sign = math.copysign(1, speed)
    edge = next((i for i, x in enumerate(rows) if x["iq_target"] * sign >= 0.10), None)
    if edge is None or edge == 0 or len(rows) - edge < 60:
        raise RuntimeError("Missing pre-step baseline or incomplete speed trace")
    rpm = [x["velocity"] * sign * 60 for x in rows[edge:]]
    goal = abs(speed) * 60
    if not all(math.isfinite(v) and abs(v) < goal + 90 for v in rpm):
        raise RuntimeError("Excessive speed during step")
    # Use an absolute tolerance around the command. Low Kd can have a real
    # steady-state error. Do not redefine a missed target as settling.
    last = max((i for i, v in enumerate(rpm) if abs(v - goal) > 0.05 * goal), default=-1)
    return dict(edge_index=edge, peak_rpm=max(rpm), overshoot_rpm=max(0, max(rpm) - goal),
                t90_ms=next((i for i, v in enumerate(rpm) if v >= 0.9 * goal), None),
                settled_5pct_ms=last + 1 if len(rpm) - last - 1 >= 20 else None)


def summarize(record):
    codes = [x["counts"] for x in record["motion"]]
    pairs = record["paired"]
    v10 = position_speeds(codes, 10)
    peaks = record["current"]["peaks"]
    result = dict(rpm=statistics.mean(v10), rpm_sd_10ms=statistics.pstdev(v10),
                  rpm_sd_2ms=statistics.pstdev(position_speeds(codes, 2)),
                  feedback_sd_rpm=60 * statistics.pstdev(x["velocity"] for x in record["motion"]),
                  dq_peak_ma=1000 * max(x["peak"] for x in peaks),
                  dq_rms_ma=1000 * math.sqrt(sum(x["sum_squares"] for x in peaks) /
                                              sum(x["frames"] for x in peaks)))
    for key in ("raw", "corrected"):
        v = position_speeds([x[key] for x in pairs], 10)
        result[key + "_sd_10ms_rpm"] = statistics.pstdev(v)

    # Adjacent-sample differences include both measurement noise and physical
    # ripple. Only compare complete raw and estimated vectors at identical ticks.
    delta_raw, delta_estimate = [], []
    for burst in record["adc"]:
        previous = None
        for frame in burst:
            if frame["mask"] != 7:
                previous = None
                continue
            a, b, c = frame["raw_abc"]
            angle = frame["electrical_angle"]
            raw = complex((2*a - b - c)/3, (b - c)/math.sqrt(3)) * complex(math.cos(angle), -math.sin(angle))
            estimate = complex(frame["id"], frame["iq"])
            if previous is not None:
                delta_raw.append(abs(raw - previous[0])**2)
                delta_estimate.append(abs(estimate - previous[1])**2)
            previous = raw, estimate
    result["adjacent_pairs"] = len(delta_raw)
    if delta_raw:
        result["raw_delta_ma"] = 1000 * math.sqrt(statistics.mean(delta_raw)/2)
        result["estimated_delta_ma"] = 1000 * math.sqrt(statistics.mean(delta_estimate)/2)
    return result


def validate(args):
    if args.response and (args.step or not 0.2 <= args.limit <= 0.3 or min(args.kd) < 0.2):
        raise ValueError("Speed response requires Kd >= 0.2 and a 0.2 to 0.3 A limit")
    finite_between(args.limit, 0.05, 1.2 if args.step else 0.6, "Current target limit (A)")
    finite_between(args.ff, 0, 0.016, "Feedforward magnitude (Nm)")
    finite_between(args.kp, 0, 5, "Kp (Nm/rev)")
    for kd in args.kd:
        finite_between(kd, 0.05, 0.8 if args.step else 1.5, "Kd (Nm/(rev/s))")
    for v in args.speed:
        finite_between(v, -6, 6, "Speed (rev/s)")
        if v and args.kp:
            raise ValueError("Use zero speed for a position hold")
        if (args.step or args.response) and (args.kp or args.ff or not 0.5 <= abs(v) <= 2):
            raise ValueError("A step needs 0.5 to 2 rev/s magnitude with zero Kp and feedforward")
    if not 1 <= args.bursts <= 20:
        raise ValueError("Choose 1 to 20 current captures per trial")


def supply_ok(state):
    return 10 < state["bus"] <= 24 if state.get("pole_pairs") == 7 else 16 < state["bus"] < 28


def check_state(state, record):
    limit = record.get("steady_limit", record["limit"])
    if (state["fault"] or state["status"] & 0x6F != 0x27 or state["isr_max"] >= 8000 or
            state["encoder_missed"] != record["start"]["encoder_missed"] or
            not supply_ok(state) or not state["temperature"] < 70 or
            not abs(state["velocity"]) < abs(record["speed"]) + 1.5 or
            not math.hypot(state["id"], state["iq"]) < min(1.4, limit * 1.6 + 0.1)):
        raise RuntimeError(f"MIT trial left its operating bounds {state}")


def trial(bench, record, bursts):
    speed, kd, kp = record["speed"], record["kd"], record["kp"]
    state = bench.prepare_mode(MODES["mit"])
    record["start"] = state
    if (not abs(state["velocity"]) < 0.1 or not supply_ok(state) or
            not state["temperature"] < 60 or state["isr_max"] >= 8000):
        raise RuntimeError("Drive must be stationary with valid supply, temperature and timing")
    if record["limit"] > 0.85 and not (
            record["step"] and state["pole_pairs"] == 11 and math.isclose(state["current_limit"], 1.4, abs_tol=1e-4)
            and math.isclose(state["kt"], 0.23, abs_tol=1e-4) and 20 < state["bus"] < 26
            and state["temperature"] < 45):
        raise RuntimeError("Higher current steps are qualified only for the unloaded 4015 setup")
    limit = math.floor(record["limit"] * 1000 / state["current_limit"])
    finite_between(limit, 1, 1000, "Current limit (per mille)")
    sdo = bench.sdo
    if int.from_bytes(sdo(0x2003, 6)[:2], "little") < limit:
        raise RuntimeError("MIT-specific limit is below the requested trial limit")
    record["effective_limit"] = limit * state["current_limit"] / 1000
    scale, = struct.unpack("<f", sdo(0x2003, 7))
    if not math.isclose(scale, 0.001, rel_tol=1e-5):
        raise RuntimeError("Expected the standard MIT gain resolution of 0.001")
    sdo(0x6072, 0, limit, size=2)
    sdo(0x2004, 1, 0, size=1)
    for sub, value in ((1, state["position"]), (2, 0), (3, 0)):
        sdo(0x2003, sub, value, fmt="<f")
    for sub, value in ((4, kp), (5, kd)):
        sdo(0x2003, sub, round(value / scale), size=2)
    if (int.from_bytes(sdo(0x6072)[:2], "little") != limit or
            int.from_bytes(sdo(0x2003, 5)[:2], "little") != round(kd / scale)):
        raise RuntimeError("Current limit or damping readback mismatch")

    last = 0
    ff = 0.0

    def refresh(force=False):
        nonlocal last
        if force or time.monotonic() - last > 0.04:
            last = time.monotonic()
            sdo(0x2003, 3, ff, fmt="<f")
            check_state(bench.snapshot(), record)

    def ramp(indices):
        for i in indices:
            sdo(0x2003, 2, speed * i / steps, fmt="<f")
            refresh()
            time.sleep(0.007)

    try:
        bench.activate()
        steps = max(1, math.ceil(abs(speed) / 0.1))
        if record["step"] or record["response"]:
            # Wait for nSLEEP wake and the zero-current refinement to finish.
            refresh(True)
            time.sleep(0.03)
            refresh(True)
            generation = bench.arm_capture(2 if record["step"] else 0)
            if record["response"]:
                time.sleep(0.006)
            sdo(0x2003, 2, speed, fmt="<f")
        else:
            ramp(range(1, steps + 1))
        if record["step"]:
            record["transient"] = bench.peak_capture(refresh, generation=generation)
            peak = max(record["transient"]["peaks"], key=lambda x: x["peak"])
            if not 0 < ((peak["samples"] - record["transient"]["first"]) & 0xFFFFFFFF) < 1900:
                raise RuntimeError("Peak lies outside the usable transient capture")
            if not 0 <= peak["peak"] <= min(1.4, record["limit"] * 1.4 + 0.05):
                raise RuntimeError("Excessive transient current")
            if record["limit"] > 0.3:
                # Keep the larger target envelope only for the step. Never
                # sustain this setting throughout stationary data collection.
                steady = math.floor(300 / state["current_limit"])
                sdo(0x6072, 0, steady, size=2)
                if int.from_bytes(sdo(0x6072)[:2], "little") != steady:
                    raise RuntimeError("Steady current limit readback mismatch")
                record["steady_limit"] = steady * state["current_limit"] / 1000
        elif record["response"]:
            rows = bench.capture(refresh, generation=generation)
            record["velocity_step"] = rows
            record["response_metrics"] = step_response(rows, speed)
        ff = math.copysign(record["ff"], speed) if speed else 0
        refresh(True)
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            refresh()
            time.sleep(0.005)
        record["motion"] = bench.motion_capture(refresh)
        record["paired"] = bench.encoder_capture(refresh)
        record["current"] = bench.peak_capture(refresh)
        if max(x["peak"] for x in record["current"]["peaks"]) > record.get("steady_limit", record["limit"]) * 1.6 + 0.1:
            raise RuntimeError("Captured current peak exceeded trial bound")
        record["adc"] = [bench.current_capture(refresh) for _ in range(bursts)]
        refresh(True)
        record["end"] = bench.snapshot()
        ff = 0
        refresh(True)
        ramp(reversed(range(steps)))
    finally:
        bench.stop()
        record["off"] = bench.snapshot()
        if record["off"]["driver_awake"] or record["off"]["pwm_channels"]:
            raise RuntimeError("Unconfirmed bridge shutdown")
    record["summary"] = summarize(record)
    if record["step"]:
        record["summary"]["transient_dq_peak_ma"] = 1000 * peak["peak"]
    if record["response"]:
        record["summary"].update(record["response_metrics"])
    if record["summary"]["feedback_sd_rpm"] > 12:
        raise RuntimeError("Excessive velocity ripple")


def run(bench, args, report):
    state = bench.snapshot()
    require_current_feedback(state)
    if (bench.version != 6 or "roller_bench_guard" not in bench.symbols or state["driver_awake"] or
            state["pwm_channels"] or state["fault"] or state["calibration"] != 4):
        raise RuntimeError("An idle calibrated Bench ABI 6 drive with the SWD guard is required")
    bench.stop()
    # Only change volatile OD fields. Restore these after disabling the bridge.
    fields = [(0x6060, 0, 1), (0x6072, 0, 2), (0x2004, 1, 1)]
    fields += [(0x2003, sub, 4 if sub < 4 else 2) for sub in range(1, 6)]
    saved = [(index, sub, size, int.from_bytes(bench.sdo(index, sub)[:size], "little"))
             for index, sub, size in fields]
    try:
        for kd in args.kd:
            for v in args.speed:
                record = dict(speed=v, kd=kd, kp=args.kp, ff=args.ff, limit=args.limit,
                              step=args.step, response=args.response)
                report["trials"].append(record)
                trial(bench, record, args.bursts)
                print(f"{v:g} rev/s Kd {kd:g}", json.dumps(record["summary"]), flush=True)
                time.sleep(0.25)
    finally:
        bench.stop()
        for index, sub, size, value in reversed(saved):
            bench.sdo(index, sub, value, size=size)
        report["off"] = bench.snapshot()
    report["complete"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", type=float, nargs="+", required=True, help="Signed rev/s")
    parser.add_argument("--kd", type=float, nargs="+", required=True)
    parser.add_argument("--kp", type=float, default=0)
    parser.add_argument("--ff", type=float, default=0, help="Nm, sign follows speed")
    parser.add_argument("--limit", type=float, default=0.3, help="Target limit in A")
    parser.add_argument("--bursts", type=int, default=4)
    transient = parser.add_mutually_exclusive_group()
    transient.add_argument("--step", action="store_true",
                           help="Apply a bounded velocity step and capture current peaks at 20 kHz")
    transient.add_argument("--response", action="store_true",
                           help="Apply a low-current step and record 96 ms of feedback at 1 kHz")
    parser.add_argument("--elf", type=Path, default=ROOT / "build/Bench/canopen_foc.elf")
    parser.add_argument("--local-dump", action="store_true", help="Use RAM bursts with a local OpenOCD")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    validate(args)
    report = dict(complete=False, trials=[])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        with Bench(args.elf) as bench:
            bench.local_dump = args.local_dump
            run(bench, args, report)
    except BaseException as error:
        report["error"] = str(error)
        raise
    finally:
        args.output.write_text(json.dumps(report, allow_nan=False) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
