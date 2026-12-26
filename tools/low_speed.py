#!/usr/bin/env python3
"""Guarded, angle-resolved tests on the unloaded G2208. 'capture' moves the motor.

Use an idle Bench build, an exact copy of the compiled cogging header and an
independent, fixed encoder reference for comparisons. The original 1 kHz
blocks are retained. Between blocks the motor runs but the SWD reader has gaps.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
import time

import numpy as np

from bench_stream import monitor, monitor_result, speed_capture
from cogging_model import CPR, DAMPING_GAIN, LEAD_S, map_info, validate_table
from hardware_probe import HardwareProbe
from mit_bench import check_state
from stlink_bench import Bench, MODES, ROOT, finite_between, require_current_feedback

MAP = ROOT / "Application/include/roller/control/cogging_map.hpp"
# Resolve the neighboring lines together so that a strong sideband is not
# attributed to the central order when SWD leaves gaps in angular coverage.
ORDERS = (1, 2, 3, 4, 6, 7, 8, 10, 11, 12, 13, 14, 15, 20, 21, 22, 24, 26, 28, 33, 35, 36, 41, 42, 43,
          44, 46, 48, 49, 50, 51, 52, 55, 56, 60, 62, 64, 65, 66, 67, 68, 70, 72, 74, 83, 84, 85, 88,
          94, 96, 98, 108, 110, 126, 130, 132, 134, 168, 252, 264)


def check_image(elf, header):
    """Catch stale candidate headers before arming the power stage."""
    meta, current = map_info(header)
    codes = np.rint(current * (10000 / meta["gain"])).astype("<i2").tobytes()
    image = elf.with_suffix(".bin").read_bytes()
    if codes not in image or codes not in elf.read_bytes():
        raise ValueError("Compiled map differs from the selected header")
    return hashlib.sha256(image).hexdigest()


def reference(path):
    record = json.loads(path.read_bytes())
    return validate_table((record[-1] if isinstance(record, list) else record)["encoder_table_q6"])


def angular_series(captures, table):
    """Return 10 ms speeds centered on the middle sample of each interval."""
    table = validate_table(table)
    codes = np.asarray([[x["encoder"] for x in c] for c in captures])
    ticks = np.asarray([[x["samples"] for x in c] for c in captures], dtype=np.int64)
    if (codes.ndim != 2 or codes.shape[1] < 11 or not np.all((codes >= 0) & (codes < CPR)) or
            np.any(abs((np.diff(codes, axis=1)+CPR/2) % CPR-CPR/2) > 64) or
            np.any((np.diff(ticks, axis=1) & 0xffffffff) != 20)):
        raise ValueError("Bad raw encoder or interrupted 1 kHz block")
    corrected = codes + np.interp(codes / 256, np.arange(64), table, period=64) / 64
    def rpm(x):
        delta = (x[:, 10:] - x[:, :-10] + CPR / 2) % CPR - CPR / 2
        return delta.ravel() * (6000 / CPR)
    return codes[:, 5:-5].ravel() / CPR, rpm(corrected), rpm(codes)


def position_residual(rows, table):
    """Shaft position relative to a constant-speed fit on the MCU time axis.

    The controller's turn number only selects the revolution. Reconstruct the
    fractional part in the same reference for every run, even if the firmware
    was using a different calibration. Time gaps stay in the regression.
    """
    raw = np.asarray([x["encoder"] for x in rows])/CPR
    turns = np.rint(np.asarray([x["position"] for x in rows])-raw)
    p = turns + raw + np.interp(raw*64, np.arange(64), validate_table(table), period=64)/(64*CPR)
    elapsed = np.asarray([(x["samples"]-rows[0]["samples"]) & 0xffffffff for x in rows])/20000
    dt = np.diff(elapsed)
    if (not np.isfinite(p).all() or np.any(dt <= 0) or np.any(abs(np.diff(p)) > 2*dt + 4/CPR)):
        raise ValueError("Invalid multi-turn position or time reference")
    t = elapsed - elapsed.mean()
    residual = p - p.mean()
    residual -= t * ((t @ residual)/(t @ t))
    return float(p[-1]-p[0]), residual*360


def spatial_fit(phase, data, orders=ORDERS):
    """Simultaneously fit selected mechanical orders with equal angular weight."""
    bins = np.floor(phase * 128).astype(int) % 128
    counts = np.bincount(bins, minlength=128)
    angle = 2 * np.pi * np.outer(phase, orders)
    design = np.column_stack((np.ones(len(phase)), np.cos(angle), np.sin(angle)))
    w = 1 / np.sqrt(counts[bins])
    design *= w[:, None]
    coef, _, rank, singular = np.linalg.lstsq(design, data * w[:, None], rcond=None)
    if rank < design.shape[1] or singular[0] / singular[-1] > 30:
        raise ValueError("Poor angular coverage for spatial fit")
    c, s = np.split(coef[1:], 2)
    return c + 1j * s


def summarize(record, table):
    caps = record["captures"]
    phase, rpm, raw_rpm = angular_series(caps, table)
    rows = [x for c in caps for x in c]
    v, iq, id_, target = np.array([(x["velocity"], x["iq"], x["id"], x["iq_target"]) for x in rows]).T
    if not np.isfinite([v, iq, id_, target]).all():
        raise ValueError("Invalid feedback")
    width = len(caps[0])
    middle = lambda x: x.reshape(-1, width)[:, 5:-5].ravel()
    turns, error = position_residual(rows, table)
    harmonics = spatial_fit(phase, np.column_stack((rpm, middle(iq), middle(target), middle(error))))
    signspeed = rpm * np.sign(record["target"])
    # Conservative lower bound. Never join a slow interval across a gap.
    slow = signspeed.reshape(-1, width - 10) < 0.1 * abs(record["target"]) * 60
    longest = 0
    for block in slow:
        edges = np.flatnonzero(np.diff(np.r_[False, block, False]))
        if len(edges):
            longest = max(longest, int(max(edges[1::2] - edges[::2])))
    begin, end = rows[0], rows[-1]
    seconds = ((end["samples"] - begin["samples"]) & 0xffffffff) / 20000
    return dict(steady_s=seconds, turns=turns, batches=len(caps), sampled_s=len(rows)/1000,
                bins_128=int(len(np.unique(np.floor(phase * 128)))),
                mean_rpm=60 * turns / seconds, sd_10ms_rpm=float(np.std(rpm)),
                raw_sd_10ms_rpm=float(np.std(raw_rpm)), feedback_sd_rpm=float(60*np.std(v)),
                position_rms_deg=float(np.std(error)),
                min_directed_rpm=float(min(signspeed)), peak_to_peak_rpm=float(np.ptp(rpm)),
                slow_interval_ms=longest, slow_fraction=float(slow.mean()), iq_mean_ma=float(iq.mean()*1000),
                directed_p05_rpm=float(np.percentile(signspeed, 5)),
                directed_p95_rpm=float(np.percentile(signspeed, 95)),
                dq_rms_ma=float(1000*np.sqrt(np.mean(iq**2 + id_**2))),
                peak_a=float(np.hypot(iq, id_).max()), iq_error_ma=float(1000*np.std(iq-target)),
                limit_fraction=float(np.mean(abs(target) >= .99 * record["current_limit"])),
                orders={str(h): dict(rpm=float(abs(a)), phase_rad=float(np.angle(a)), position_deg=float(abs(d)),
                                     iq_ma=float(abs(b)*1000), target_ma=float(abs(c)*1000))
                        for h, (a, b, c, d) in zip(ORDERS, harmonics)})


def controls(bench, enabled, angle):
    bench.sdo(0x2100, 1, int.from_bytes(b"con " if enabled else b"coff", "little"))
    bench.sdo(0x2100, 1, int.from_bytes(b"lon " if angle else b"loff", "little"))


def wait_blocks(bins, last, state, velocity):
    """Choose a short delay that covers missing mechanical sectors in the next SWD block."""
    # At 28 rpm a 357 ms capture cycle revisits the same six sectors.
    # Project the usable interior of the next block into 128 angular bins.
    age = ((state["samples"] - last["samples"]) & 0xffffffff) / 20000
    origin = last["encoder"] / CPR
    best, coverage = 0, 0.
    for blocks in range(9):
        t = age + .04*blocks
        a, b = sorted(128*(origin + velocity*(t+x)) for x in (.005, .250))
        score = sum(min(b, i+1)-max(a, i) for i in range(math.floor(a), math.ceil(b)) if i % 128 not in bins)
        if score > coverage + .01:
            best, coverage = blocks, score
    return best


def capture(bench, args, report):
    target = finite_between(args.target, -.5, .5, "Target")
    if abs(target) < .1 or args.mode not in ("velocity", "mit"):
        raise ValueError("Use 0.1 to 0.5 rev/s magnitude in velocity or MIT mode")
    finite_between(args.kd, .02, .8, "Kd")
    finite_between(args.turns, 1, 12, "Turns")
    finite_between(args.ff, 0, .012, "Feedforward magnitude")
    if args.mode == "velocity" and args.ff:
        raise ValueError("Feedforward is only available in MIT mode")
    meta, _ = map_info(args.map)
    start = bench.snapshot()
    require_current_feedback(start)
    if (bench.version != 6 or "roller_bench_guard" not in bench.symbols or start["driver_awake"] or
            start["pwm_channels"] or start["fault"] or start["calibration"] != 4 or
            start["pole_pairs"] != 7 or meta["pole_pairs"] != 7 or
            start["direction"] != 1 or meta["direction"] != 1 or
            not abs(math.remainder(start["offset"] - meta["reference_offset"], math.tau)) <= .1 or
            not math.isclose(start["kt"], .066, abs_tol=.0001) or
            not math.isclose(start["current_limit"], .8, abs_tol=.0001) or
            not abs(start["velocity"]) < .06 or not 10 < start["bus"] < 24 or
            not start["temperature"] < 55 or start["isr_max"] >= 8000):
        raise RuntimeError(f"Expected idle, calibrated G2208 with Bench ABI 6 and matching map: {start}")
    bench.stop()
    sdo = bench.sdo
    fields = [(0x6060, 0, 1), (0x6072, 0, 2), (0x2004, 1, 1),
              (0x60ff, 0, 4), (0x6083, 0, 4), (0x6084, 0, 4)]
    fields += [(0x2003, i, 4 if i < 4 else 2) for i in range(1, 6)]
    saved = [(i, j, n, int.from_bytes(sdo(i, j)[:n], "little")) for i, j, n in fields]
    limit = min(214, int.from_bytes(sdo(0x6072)[:2], "little"),
                int.from_bytes(sdo(0x2003, 6)[:2], "little"))
    if limit < 1 or not math.isclose(struct.unpack("<f", sdo(0x2003, 7))[0], .001, rel_tol=1e-5):
        raise RuntimeError("Check the current limit and MIT resolution")
    ff = math.copysign(args.ff, target)
    mit = args.mode == "mit"
    report.update(initial=start, current_limit=limit*start["current_limit"]/1000, mode=args.mode,
                  target=target, kd=args.kd if mit else 0, ff=ff, settle=0, map=meta,
                  cogging="off" if args.no_cogging else "on", encoder_enabled=not args.no_angle,
                  encoder_table_q6=bench.encoder_table(), captures=[], snapshots=[], completed=False,
                  # In the qualified range the gain and delay schedules are flat.
                  damping_gain=DAMPING_GAIN, lead_s=LEAD_S)
    check = dict(start=start, speed=target, limit=report["current_limit"])
    def write(v):
        if mit:
            sdo(0x2003, 2, v, fmt="<f")
        else:
            sdo(0x60ff, 0, v, fmt="<f")

    def status():
        state = bench.snapshot()
        check_state(state, check)
        return state

    def ramp(up):
        # The velocity mode also applies its internal 2 rev/s² ramp.
        n = math.ceil(abs(target)/.02)
        for k in (range(1, n+1) if up else reversed(range(n))):
            write(target*k/n)
            if ff:
                sdo(0x2003, 3, ff*k/n, fmt="<f")
            if k % 5 == 0:
                status()
            time.sleep(.01)

    last = 0
    continuous = "roller_speed_summary" in bench.symbols
    def refresh():
        nonlocal last
        if time.monotonic()-last > .15:
            write(target)
            last = time.monotonic()

    try:
        if continuous:
            monitor(bench, 0)
        controls(bench, not args.no_cogging, not args.no_angle)
        sdo(0x6060, 0, MODES[args.mode], size=1)
        sdo(0x2004, 1, 0, size=1)
        sdo(0x6072, 0, limit, size=2)
        for i in (0x6083, 0x6084):
            sdo(i, 0, 2., fmt="<f")
        for sub, val in ((1, start["position"]), (2, 0), (3, 0)):
            sdo(0x2003, sub, val, fmt="<f")
        sdo(0x2003, 4, 0, size=2)
        sdo(0x2003, 5, round(args.kd*1000) if mit else 0, size=2)
        write(0)
        if (int.from_bytes(sdo(0x6072)[:2], "little") != limit or
                int.from_bytes(sdo(0x2003, 5)[:2], "little") != (round(args.kd*1000) if mit else 0)):
            raise RuntimeError("Limit or damping readback mismatch")
        bench.activate()
        ramp(True)
        deadline = time.monotonic() + .65
        while time.monotonic() < deadline:
            refresh()
            status()
            time.sleep(.025)
        # Collect by actual travel. A slow MIT drive can have substantial droop.
        deadline = time.monotonic() + min(300, 8 + 4*args.turns/abs(target))
        progress = time.monotonic()
        previous = status()["position"]
        bins = set()
        compact = "roller_stream_position" in bench.symbols
        report["compact"] = compact
        correction = np.interp(np.arange(CPR) / 256, np.arange(64), report["encoder_table_q6"],
                               period=64) / (64 * CPR)
        if continuous:
            monitor(bench, target)
        while time.monotonic() < deadline:
            refresh()
            rows = speed_capture(bench, refresh) if compact else bench.capture(refresh)
            if compact and report["encoder_enabled"]:
                for row in rows:
                    row["position"] += float(correction[row["encoder"]])
            state = status()
            if any(not (0 <= x["encoder"] < CPR and abs(x["velocity"]) < abs(target)+1.5 and
                        math.hypot(x["id"], x["iq"]) < check["limit"]*1.6+.1 and
                        abs(x["iq_target"]) <= check["limit"]+1e-5) for x in rows):
                raise RuntimeError("Invalid SSI code, speed or current outside bounds")
            report["captures"].append(rows)
            report["snapshots"].append(state)
            bins.update(x["encoder"] // 128 for x in rows[5:-5])
            if (state["position"] - previous)*math.copysign(1, target) >= .003:
                progress, previous = time.monotonic(), state["position"]
            if time.monotonic()-progress > 1:
                raise RuntimeError("No sustained progress in the commanded direction")
            travel = (rows[-1]["position"] - report["captures"][0][0]["position"])*math.copysign(1, target)
            # Up to four isolated empty bins are permissible on a legacy
            # segmented capture. Avoid accepting a blind sector at the seam.
            if (travel >= args.turns and len(bins) >= 124 and
                    all(i in bins or (i+1) % 128 in bins for i in range(128))):
                break
            # Shift only the next acquisition. Keep the continuous monitor
            # running and the command lease serviced throughout.
            if compact and travel >= 2 and len(bins) < 128:
                ticks = (rows[-1]["samples"] - report["captures"][0][0]["samples"]) & 0xffffffff
                velocity = math.copysign(20000*travel/ticks, target)
                for _ in range(wait_blocks(bins, rows[-1], state, velocity)):
                    refresh()
                    time.sleep(.04)
        else:
            raise TimeoutError("Insufficient full-turn coverage")
        if continuous:
            monitor(bench, 0)
            first = report["captures"][0][0]["samples"]
            duration_ms = ((rows[-1]["samples"]-first) & 0xffffffff) // 20
            report["continuous"] = monitor_result(bench, duration_ms-10)
        ramp(False)
        for _ in range(30):
            write(0)
            if abs(status()["velocity"]) < .05:
                break
            time.sleep(.02)
        else:
            raise RuntimeError("Drive did not decelerate")
    finally:
        bench.stop()
        report["off"] = bench.snapshot()
        if report["off"]["driver_awake"] or report["off"]["pwm_channels"]:
            raise RuntimeError("Unconfirmed bridge shutdown")
        if continuous:
            monitor(bench, 0)
        controls(bench, True, True)
        for i, j, n, value in reversed(saved):
            sdo(i, j, value, size=n)
    report["completed"] = True


def record_trial(args, digest, fixed_table):
    record = dict(completed=False, bin_sha256=digest)
    with args.output.open("x", encoding="utf8") as stream:
        try:
            with Bench(args.elf, local_dump=args.local_dump) as bench:
                capture(bench, args, record)
            with HardwareProbe(args.elf) as probe:
                board = record["hardware"] = probe.snapshot()
            if (board["driver_awake"] or board["timer_ccer"] & 0x111 or board["gpio_b_odr"] & 1024 or
                    board["encoder_errors"] or board["pwm_deferred"] or board["missed_frames"] or
                    board["adc_errors"] or record["off"]["isr_max"] >= 8000 or record["off"]["fault"]):
                raise RuntimeError(f"Hardware or timing check failed: {board}")
            table = record["encoder_table_q6"] if fixed_table is None else fixed_table
            record["analysis_table_q6"] = validate_table(table).tolist()
            record["summary"] = summarize(record, table)
        except BaseException as exc:
            record.update(error=str(exc), completed=False)
            raise
        finally:
            json.dump(record, stream, separators=(",", ":"))
    return record["summary"]


def series(args, digest, table):
    """Each direction starts from disabled. Alternate direction order on each repeat."""
    args.output.mkdir(parents=True, exist_ok=False)
    result = {}
    for rpm in args.rpm:
        for rep in range(1, args.repeat+1):
            for mode in args.modes:
                for sign in ((1, -1) if rep % 2 else (-1, 1)):
                    trial = argparse.Namespace(**vars(args))
                    trial.mode, trial.target = mode, rpm*sign/60
                    name = f"{mode}-{rpm*sign:+d}-{rep}"
                    trial.output = args.output / f"{name}.json"
                    print(f"Starting {name}", flush=True)
                    summary = record_trial(trial, digest, table)
                    result[name] = {k: summary[k] for k in ("turns", "mean_rpm", "sd_10ms_rpm",
                                                            "slow_interval_ms", "dq_rms_ma")}
                    print(json.dumps(result[name]), flush=True)
                    time.sleep(.4)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    subs = p.add_subparsers(dest="action", required=True)
    for command in ("capture", "series"):
        c = subs.add_parser(command, help="Drive an unloaded G2208 through a guarded Bench build")
        c.add_argument("--local-dump", action="store_true", help="Use RAM bursts with a local OpenOCD")
        if command == "capture":
            c.add_argument("mode", choices=["velocity", "mit"])
            c.add_argument("target", type=float, help="Signed rev/s")
        else:
            c.add_argument("--modes", nargs="+", choices=["mit", "velocity"], default=["mit", "velocity"])
            c.add_argument("--rpm", type=int, nargs="+", choices=[6, 12, 30], default=[30, 12, 6])
            c.add_argument("--repeat", type=int, choices=range(1, 6), default=3)
        c.add_argument("--kd", type=float, default=.2)
        c.add_argument("--ff", type=float, default=0, help="Nm, sign follows target")
        c.add_argument("--turns", type=int, default=5)
        c.add_argument("--no-cogging", action="store_true")
        c.add_argument("--no-angle", action="store_true")
        c.add_argument("--map", type=Path, default=MAP, help="Exact header compiled into the Bench image")
        c.add_argument("--elf", type=Path, default=ROOT / "build/Bench/canopen_foc.elf")
        c.add_argument("--reference", type=Path, help="Fixed reference scan or trace for 10 ms speeds")
        c.add_argument("--output", type=Path, required=True, help="New file for capture, new folder for series")
    a = subs.add_parser("analyze")
    a.add_argument("trace", type=Path)
    a.add_argument("--reference", type=Path, required=True, help="Fixed reference scan or trace")
    args = p.parse_args()
    if args.action == "analyze":
        record = json.loads(args.trace.read_bytes())
        if not record.get("completed") or record.get("error"):
            p.error("Incomplete trace")
        result = summarize(record, reference(args.reference))
    else:
        table = reference(args.reference) if args.reference else None
        digest = check_image(args.elf, args.map)
        if args.action == "series":
            if (args.ff and "velocity" in args.modes or len(args.modes) != len(set(args.modes)) or
                    len(args.rpm) != len(set(args.rpm))):
                p.error("Use unique modes and speeds. Feedforward is only available in MIT.")
            result = series(args, digest, table)
        else:
            result = record_trial(args, digest, table)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
