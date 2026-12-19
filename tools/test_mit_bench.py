#!/usr/bin/env python3
"""Regression checks for the unloaded MIT measurement tool, with no hardware access."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import struct

import mit_bench


def options(**changes):
    args = dict(kd=[0.5], speed=[2], ff=0, kp=0, limit=0.3, bursts=1, step=False, response=False)
    args.update(changes)
    return SimpleNamespace(**args)


class SimulatedDrive:
    version = 6
    symbols = {"roller_bench_guard": 1}

    def __init__(self):
        self.fields = {(0x6060, 0): b'\x03', (0x6072, 0): b'\xd6\0', (0x2004, 1): b'\x01',
                       (0x2003, 7): struct.pack("<f", 0.001), (0x2003, 6): struct.pack("<H", 1000)}
        for sub in range(1, 6):
            self.fields[0x2003, sub] = struct.pack("<f" if sub < 4 else "<H", sub)
        self.enabled = False

    def snapshot(self):
        return dict(status=0x27 if self.enabled else 0x40, fault=0, calibration=4, temperature=25,
                    offsets_valid=1, encoder_missed=0, bus=23, velocity=0, position=1.9, isr_max=7600,
                    pole_pairs=11, kt=0.23,
                    id=0, iq=0, current_limit=1.4, driver_awake=self.enabled, pwm_channels=self.enabled)

    def prepare_mode(self, mode):
        self.sdo(0x6060, 0, mode, size=1)
        return self.snapshot()

    def activate(self):
        self.enabled = True

    def stop(self):
        self.enabled = False

    def sdo(self, index, sub=0, value=None, size=4, fmt=None):
        if value is None:
            return self.fields[index, sub].ljust(4, b"\0")
        self.fields[index, sub] = struct.pack(fmt, value) if fmt else value.to_bytes(size, "little")

    def motion_capture(self, refresh):
        raise TimeoutError("lost capture")


class MitBenchTest(unittest.TestCase):
    def test_response_uses_signed_edge_and_requires_final_dwell(self):
        mit_bench.validate(options(response=True, kd=[1.5], speed=[-2]))
        for changes in (dict(limit=0.5), dict(step=True), dict(ff=0.01), dict(kd=[0.1]), dict(speed=[3])):
            with self.assertRaises(ValueError):
                mit_bench.validate(options(response=True, **changes))
        idle = dict(iq_target=0, velocity=0)
        rows = [idle] * 8 + [dict(iq_target=-0.2, velocity=-v) for v in [0, 1.5, 2.5] + [2]*85]
        result = mit_bench.step_response(rows, -2)
        self.assertEqual(result, dict(edge_index=8, peak_rpm=150, overshoot_rpm=30, t90_ms=2, settled_5pct_ms=3))
        rows[-16] = idle
        self.assertIsNone(mit_bench.step_response(rows, -2)["settled_5pct_ms"])
        with self.assertRaises(RuntimeError):
            mit_bench.step_response(rows, 2)
        with self.assertRaises(RuntimeError):
            mit_bench.step_response(rows[8:], -2)

    def test_both_wrap_directions(self):
        for step in (32, -32):
            codes = [(step * (i - 5)) % 16384 for i in range(31)]
            self.assertEqual(mit_bench.position_speeds(codes, 10), [step * 60000/16384] * 21)

    def test_burst_and_mask_boundaries(self):
        def adc(value, mask=7):
            return dict(raw_abc=[value, -value/2, -value/2], electrical_angle=0,
                        id=value/4, iq=0, mask=mask)
        r = dict(motion=[dict(counts=i, velocity=1) for i in range(31)],
                 paired=[dict(raw=i, corrected=i) for i in range(31)],
                 current=dict(peaks=[dict(peak=0.3, sum_squares=0.09, frames=1),
                                     dict(peak=0.1, sum_squares=0.03, frames=3)]),
                 adc=[[adc(0), adc(0.01), adc(1, 3), adc(3)], [adc(1), adc(1.01)]])
        result = mit_bench.summarize(r)
        self.assertEqual(result["adjacent_pairs"], 2)
        self.assertAlmostEqual(result["raw_delta_ma"], 10 / 2**0.5)
        self.assertAlmostEqual(result["estimated_delta_ma"], 2.5 / 2**0.5)
        self.assertAlmostEqual(result["dq_rms_ma"], 1000 * 0.03**0.5)
        self.assertEqual(result["dq_peak_ma"], 300)
        self.assertEqual(result["corrected_sd_10ms_rpm"], 0)

    def test_validation_and_active_bounds(self):
        mit_bench.validate(options())
        mit_bench.validate(options(speed=[0], kp=3, kd=[1.5]))
        mit_bench.validate(options(step=True, speed=[-1], limit=0.8))
        mit_bench.validate(options(step=True, speed=[2], limit=1.2))
        for changes in [dict(speed=[0]), dict(speed=[3]), dict(limit=1.21), dict(ff=0.01), dict(kd=[1])]:
            with self.assertRaises(ValueError):
                mit_bench.validate(options(step=True, **changes))
        for changes in [dict(kd=[float("nan")]), dict(kd=[1.51]), dict(speed=[-7]),
                        dict(kp=1), dict(limit=0.61), dict(ff=-0.01), dict(bursts=0)]:
            with self.assertRaises(ValueError):
                mit_bench.validate(options(**changes))
        start = SimulatedDrive().snapshot()
        active = dict(start, status=0x27)
        record = dict(start=start, limit=0.3, speed=2)
        mit_bench.check_state(active, record)
        for changes in [dict(encoder_missed=1), dict(velocity=4), dict(isr_max=8000),
                        dict(id=0.6), dict(iq=float("nan")), dict(status=0x40), dict(temperature=70)]:
            with self.assertRaises(RuntimeError):
                mit_bench.check_state(dict(active, **changes), record)

    def test_stop_and_restore_on_capture_error(self):
        drive = SimulatedDrive()
        before = dict(drive.fields)
        report = dict(complete=False, trials=[])
        with patch("mit_bench.time.sleep"), patch("mit_bench.time.monotonic", side_effect=range(1000)):
            with self.assertRaisesRegex(TimeoutError, "lost capture"):
                mit_bench.run(drive, options(), report)
        self.assertFalse(drive.enabled)
        self.assertFalse(report["complete"])
        self.assertFalse(report["off"]["driver_awake"])
        self.assertEqual(before, drive.fields)

    def test_step_arms_before_command_and_reduces_limit_even_across_wrap(self):
        drive = SimulatedDrive()
        before = dict(drive.fields)

        def arm(kind):
            self.assertEqual(kind, 2)
            self.assertTrue(drive.enabled)
            self.assertEqual(struct.unpack("<f", drive.fields[0x2003, 2])[0], 0)
            return 19

        def capture(refresh, generation):
            self.assertEqual(generation, 19)
            self.assertEqual(struct.unpack("<f", drive.fields[0x2003, 2])[0], 2)
            self.assertGreater(int.from_bytes(drive.fields[0x6072, 0], "little"), 800)
            return dict(first=0xfffffff0, peaks=[dict(samples=3, peak=1.18)])

        def steady(refresh):
            self.assertEqual(int.from_bytes(drive.fields[0x6072, 0], "little"), 214)
            raise TimeoutError("stopped at steady capture")

        drive.arm_capture, drive.peak_capture, drive.motion_capture = arm, capture, steady
        report = dict(complete=False, trials=[])
        with patch("mit_bench.time.sleep"), patch("mit_bench.time.monotonic", side_effect=range(1000)):
            with self.assertRaisesRegex(TimeoutError, "stopped at steady capture"):
                mit_bench.run(drive, options(step=True, limit=1.2), report)
        self.assertFalse(drive.enabled)
        self.assertAlmostEqual(report["trials"][0]["steady_limit"], 0.2996)
        self.assertEqual(drive.fields, before)

    def test_step_excessive_peak_shuts_down_and_restores_parameters(self):
        drive = SimulatedDrive()
        before = dict(drive.fields)
        drive.arm_capture = lambda kind: 11
        drive.peak_capture = lambda refresh, generation: dict(first=300, peaks=[dict(samples=341, peak=1.41)])
        report = dict(complete=False, trials=[])
        with patch("mit_bench.time.sleep"):
            with self.assertRaisesRegex(RuntimeError, "Excessive transient"):
                mit_bench.run(drive, options(step=True, limit=1.2), report)
        self.assertFalse(drive.enabled)
        self.assertEqual(drive.fields, before)


if __name__ == "__main__":
    unittest.main()
