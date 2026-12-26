"""Replay and transport checks for full-turn acquisition. No device access."""
import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bench_stream import SweepStream, decode_speed, monitor, monitor_result
from stlink_bench import Bench
from test_mit_bench import SimulatedDrive

try:
    import numpy as np
except ImportError:
    np = None
else:
    import low_speed as ls
    from low_speed_report import aggregate, contrast, measurement, read_series
    from fit_cogging_residual import LEAD_S, load_trace
    from precision_calibration import analyze, compare, consistent, grid_rows, project, validate_scan


class BenchStreamTests(unittest.TestCase):
    def test_direct_capture_retries_mismatch_and_services_lease(self):
        bench = Mock()
        first = list(range(256))
        bench.read.side_effect = [[99]*256, first, first, [256, 257], [256, 257]]
        refresh = Mock()
        data = Bench.stable_bytes(bench, 0x20000000, 1032, refresh)
        self.assertEqual(data, struct.pack("<258I", *range(258)))
        self.assertEqual(refresh.call_count, 5)
        bench.read.assert_called_with(0x20000400, 2)
        for address, size in [(1, 16), (0, 33), (0, 0), (0, 3076)]:
            with self.assertRaisesRegex(ValueError, "trace block"):
                Bench.stable_bytes(bench, address, size)

    def test_direct_capture_falls_back_to_short_verified_blocks(self):
        bench = Mock()
        bench.read.side_effect = [[k]*20 for k in range(4)]
        bench.frozen_words.side_effect = [list(range(16)), list(range(16, 20))]
        data = Bench.stable_bytes(bench, 0x20001000, 80)
        self.assertEqual(data, struct.pack("<20I", *range(20)))
        bench.frozen_words.assert_called_with(0x20001040, 4)

    def test_continuous_monitor_covers_gaps_and_preserves_sign(self):
        bench = Mock(symbols={"roller_speed_request": 1, "roller_speed_ack": 2, "roller_speed_summary": 3})
        threshold = 2**32 - 9
        bench.read.return_value = [threshold]
        bench.frozen_words.return_value = [threshold]
        monitor(bench, -.5)
        bench.write.assert_called_once_with(1, [threshold])
        data = struct.pack("<4I2iqQ", 50000, 1, 1, 0, -3, 60, 49999*60-3, 49999*3600+9)
        bench.frozen_words.return_value = struct.unpack("<10I", data)
        result = monitor_result(bench, 48000)
        self.assertEqual(result["longest_ms"], 1)
        self.assertEqual(result["min_directed_rpm"], -3*6000/16384)
        with self.assertRaisesRegex(RuntimeError, "incomplete"):
            monitor_result(bench, 50001)

    def test_preoperational_guard_must_be_acknowledged(self):
        bench = Mock(symbols={"roller_bench_guard": 1, "roller_calibration_guard": 2},
                     _guard_armed=False)
        bench.frozen_words.side_effect = [[2], [0]]
        with self.assertRaisesRegex(RuntimeError, "did not arm"):
            Bench.guard_calibration(bench)
        bench.write.assert_called_once_with(1, [2])
        bench.nmt.assert_called_once_with(128)
        self.assertFalse(bench._guard_armed)
        bench.frozen_words.side_effect = [[2], [1]]
        Bench.guard_calibration(bench)
        self.assertTrue(bench._guard_armed)

    def test_reconstructs_across_zero_and_tick_wrap(self):
        raw = b"".join(struct.pack("<fH3h", -.3, code, 32, -13, 500) for code in (4, 1, 16382, 16379))
        rows = decode_speed(raw, -2., 15)
        self.assertAlmostEqual(rows[0]["position"], -2 + 4/16384)
        self.assertAlmostEqual(rows[-1]["position"], -2 - 5/16384)
        self.assertEqual(rows[0]["samples"], 2**32-45)
        self.assertEqual(rows[-1]["iq"], -.0013)
        with self.assertRaisesRegex(ValueError, "SSI"):
            decode_speed(struct.pack("<fH3h", .2, 16384, 0, 0, 0), 0, 0)

    def test_missing_or_reordered_bins_invalidate_scan(self):
        bench = SimpleNamespace(symbols={"roller_stream_generation": 1}, arm_capture=lambda kind: 3)
        stream = SweepStream(bench)
        stream.read = lambda field: 3 if field == "stream_generation" else 250
        with self.assertRaisesRegex(RuntimeError, "block"):
            stream.next_block(lambda: None)
        stream.read = lambda field: 3 if field == "stream_generation" else 125
        stream.fetch = lambda count, refresh: struct.pack("<ffHH", .4, 0., 0, 0) * 125
        with self.assertRaisesRegex(RuntimeError, "grid sample"):
            stream.next_block(lambda: None)


@unittest.skipIf(np is None, "numpy unavailable")
class LowSpeedTests(unittest.TestCase):
    def test_acquisition_can_fill_synchronous_readout_gaps_in_both_directions(self):
        # With exactly six blocks per turn, waiting any number of complete
        # revolutions at the original cadence still leaves the same gaps.
        for sign in (-1, 1):
            velocity = sign / (6 * .357)
            seen = set()
            start = 0.
            for i in range(30):
                phase = .98 + velocity*(start + np.arange(256)/1000)
                raw = np.floor(phase*ls.CPR).astype(int) % ls.CPR
                seen.update(raw[5:-5]//128)
                if i == 11:
                    self.assertLess(len(seen), 110)
                blocks = 0
                if i >= 11:
                    blocks = ls.wait_blocks(seen, dict(samples=0xffffff80, encoder=raw[-1]),
                                            dict(samples=(0xffffff80+2040) % 2**32), velocity)
                    self.assertIn(blocks, range(9))
                start += .357 + blocks * .04
            self.assertEqual(len(seen), 128)

    def test_report_compares_the_same_order_and_uses_worst_stall(self):
        def trial(sd, minimum, slow=0):
            return dict(values=dict(mean_rpm=-30., sd_10ms_rpm=sd, dq_rms_ma=60.),
                        orders={2: sd*.7, 48: .24}, peak_a=.2,
                        monitor=dict(min_directed_rpm=minimum, slow_windows=slow, longest_ms=slow))
        before = aggregate([trial(1., 24), trial(1.1, 25), trial(.9, 26)])
        test = [trial(.5, 27), trial(.3, 28), trial(.4, 26)]
        result = contrast("mit", -30, before, aggregate(test))
        self.assertEqual(result["dominant"], 2)
        self.assertAlmostEqual(result["sd_reduction_pct"], 60.)
        self.assertTrue(result["passed"])
        test[0] = trial(.4, 0, 8)
        after = aggregate(test)
        self.assertEqual(after["min_directed_rpm"], 0)
        self.assertFalse(contrast("mit", -30, before, after)["checks"]["slow"])
        after.update(mean_rpm=np.float64(-29.), dq_rms_ma=70.)
        report = contrast("velocity", -30, before, after)
        checks = json.loads(json.dumps(report, allow_nan=False))["checks"]
        self.assertFalse(checks["current"])
        self.assertFalse(checks["mean"])

    def test_report_uses_samples_and_requires_continuous_coverage_and_shutdown(self):
        # Rotate a little over five turns. Force a wrap in the 32-bit MCU timer.
        rows = []
        for i in range(40*256):
            p = round(.5*i*ls.CPR/1000)
            rows.append(dict(samples=(0xffffff00 + 20*i) & 0xffffffff, position=p/ls.CPR,
                             encoder=p % ls.CPR, velocity=.5, id=0., iq=.05, iq_target=.05))
        record = dict(completed=True, mode="velocity", kd=0., ff=0., target=.5, current_limit=.2996,
                      cogging="on", encoder_enabled=True, compact=True, summary=dict(mean_rpm=0.),
                      initial=dict(direction=1, pole_pairs=11, calibration=4, kt=.23),
                      hardware=dict(driver_awake=0, gpio_b_odr=0, timer_ccer=4096, adc_errors=0,
                                    encoder_errors=0, missed_frames=0, pwm_deferred=0),
                      off=dict(fault=0, driver_awake=0, pwm_channels=0, isr_max=7500, encoder_missed=0),
                      continuous=dict(windows=len(rows), slow_windows=0, longest_ms=0,
                                      raw_sd_10ms_rpm=.1, mean_directed_rpm=30.),
                      captures=[rows[i:i+256] for i in range(0, len(rows), 256)])
        key, measured = measurement(record, [0]*64)
        self.assertEqual(key, ("velocity", 30))
        self.assertAlmostEqual(measured["values"]["mean_rpm"], 30., places=3)
        self.assertGreater(measured["turns"], 5.)
        with patch.dict(record["initial"], pole_pairs=7, kt=.066):
            with self.assertRaises(ValueError):
                measurement(record, [0]*64)
            with patch.dict(record, current_limit=.1712, cogging="off"):
                with self.assertRaises(ValueError):
                    measurement(record, [0]*64)
                self.assertEqual(measurement(record, [0]*64, "off")[0], key)
        for section, field, value in (("hardware", "timer_ccer", 4097), ("hardware", "adc_errors", 1),
                                      ("off", "isr_max", 8000), ("continuous", "windows", 5000)):
            with self.subTest(field=field), patch.dict(record[section], {field: value}):
                with self.assertRaises(ValueError):
                    measurement(record, [0]*64)

    def test_report_does_not_count_renamed_capture_twice(self):
        with tempfile.TemporaryDirectory() as tmp:
            for i in (1, 2):
                record = dict(bin_sha256="image", map=dict(sha256="table"), initial=dict(pole_pairs=7),
                              captures=[[{"encoder": 4}]],
                              summary=dict(mean_rpm=i))
                (Path(tmp)/f"trial-{i}.json").write_text(json.dumps(record))
            with patch("low_speed_report.measurement", return_value=(("mit", 30), {})):
                with self.assertRaisesRegex(ValueError, "Repeated capture"):
                    read_series(Path(tmp), [0]*64, set())

    def test_image_contains_matching_codes_and_direction_order_alternates(self):
        with tempfile.TemporaryDirectory() as tmp:
            elf = Path(tmp)/"sample.elf"
            elf.write_bytes(b"stale")
            elf.with_suffix(".bin").write_bytes(b"stale")
            with self.assertRaisesRegex(ValueError, "map differs"):
                ls.check_image(elf, ls.MAP)
            args = SimpleNamespace(output=Path(tmp)/"matrix", rpm=[30], repeat=2, modes=["mit"])
            stats = dict(turns=5, mean_rpm=27, sd_10ms_rpm=.45, slow_interval_ms=0, dq_rms_ma=65)
            with patch.object(ls, "record_trial", return_value=stats) as trial, patch("low_speed.time.sleep"), \
                    patch("builtins.print"):
                ls.series(args, "abc", None)
                self.assertEqual([call.args[0].target for call in trial.call_args_list], [.5, -.5, -.5, .5])

    def test_gap_and_angle_seam(self):
        caps = [[dict(encoder=(k + i*5) % ls.CPR, samples=(k + i*20) & 0xffffffff)
                 for i in range(128)] for k in (0xffffff00, 675)]
        phase, v, raw = ls.angular_series(caps, [0]*64)
        self.assertEqual(len(phase), 236)
        np.testing.assert_allclose(v, 50 * 6000/ls.CPR)
        np.testing.assert_array_equal(v, raw)
        caps[0][2]["samples"] += 20
        with self.assertRaisesRegex(ValueError, "interrupted"):
            ls.angular_series(caps, [0]*64)

    def test_position_error_uses_elapsed_time_across_blocks(self):
        rows = []
        for ms in (*range(300), *range(1900, 2300), *range(10000, 10400)):
            p = 1.04 - ms*.0005
            rows.append(dict(samples=(2**32-123+20*ms) & 0xffffffff, position=p+.001,
                             encoder=round(p*ls.CPR) % ls.CPR))
        turns, error = ls.position_residual(rows, [0]*64)
        self.assertAlmostEqual(turns, -5.1995, places=4)
        self.assertLess(max(abs(error)), .012)
        rows[-1]["position"] += 1
        with self.assertRaisesRegex(ValueError, "multi-turn"):
            ls.position_residual(rows, [0]*64)

    def test_resolves_close_orders_with_unequal_sampling(self):
        x = np.r_[np.arange(2048)/2048, np.arange(128)/2048]
        v = .3*np.sin(50*2*np.pi*x) - .6*np.cos(48*2*np.pi*x) + 3
        coeff = ls.spatial_fit(x, v[:, None], [48, 50, 68])
        np.testing.assert_allclose(coeff[:, 0], [-.6, .3j, 0], atol=1e-6)

    def test_fitting_uses_applied_gain_and_advanced_raw_code(self):
        old = .06*np.sin(np.arange(1024)*2*np.pi*48/1024)
        meta = dict(pole_pairs=11, direction=1, reference_offset=3.1)
        pos = np.arange(2048)/1024
        phase = (pos + .1*LEAD_S) % 1
        interp = np.interp(phase*1024, np.arange(1024), old, period=1024)
        for modern, gain in [(False, 1.), (True, 1.06)]:
            rows = []
            for i, (p, q) in enumerate(zip(pos, gain*interp+.05)):
                x = dict(position=p, velocity=.1, samples=i*20, iq_target=q)
                if modern:
                    x.update(encoder=round(p*ls.CPR) % ls.CPR, position=p+.002)
                rows.append(x)
            r = dict(completed=True, cogging="on", target=.1, settle=0., current_limit=.3,
                     initial=dict(meta, offset=3.1), captures=[rows])
            with tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp)/"run.json"
                path.write_text(json.dumps(r))
                p, y, _, _, g = load_trace(path, old, meta)
                np.testing.assert_allclose(y, .05, atol=1e-9)
                self.assertEqual(g, gain)
                r["mode"] = "mit"
                path.write_text(json.dumps(r))
                with self.assertRaises(ValueError):
                    load_trace(path, old, meta)

    def test_trip_stops_and_restores_volatile_settings(self):
        b = SimulatedDrive()
        b.fields.update({(i, 0): struct.pack("<f", 1.) for i in (0x60ff, 0x6083, 0x6084)})
        before = b.fields.copy()
        snapshot = b.snapshot
        meta, _ = ls.map_info(ls.MAP)
        b.snapshot = lambda: dict(snapshot(), offset=meta["reference_offset"], direction=1,
                                  pole_pairs=7, current_limit=.8, kt=.066)
        b.encoder_table = lambda: [0]*64
        b.capture = b.motion_capture
        args = SimpleNamespace(mode="mit", target=.5, turns=5, kd=.2, ff=0., map=ls.MAP,
                               no_angle=False, no_cogging=True)
        record = {}
        with patch("low_speed.time.sleep"), patch("low_speed.time.monotonic", side_effect=range(1000)):
            with self.assertRaisesRegex(TimeoutError, "lost capture"):
                ls.capture(b, args, record)
        self.assertFalse(b.enabled)
        self.assertFalse(record["completed"])
        self.assertEqual(int.from_bytes(b.fields.pop((0x2100, 1)), "little"), int.from_bytes(b"lon ", "little"))
        self.assertEqual(before, b.fields)

    def test_direction_averaging_and_alias_rejection(self):
        phase = np.arange(16000)+.5
        x = np.minimum(phase, 16000-phase)/8000
        raw = np.rint(x*ls.CPR + 30*np.cos(2*np.pi*66*x) + np.sign(8000-phase)*16)
        grid = [(.4, 0., int(v % ls.CPR), i) for i, v in enumerate(raw)]
        rows = grid_rows(grid, dict(direction=1, pole_pairs=11))
        self.assertLess(max(abs(project(rows)[0])), .06)
        self.assertGreater(max(abs(project(rows, binned=True)[0])), .7)
        with self.assertRaises(ValueError):
            grid_rows(grid[:-1], rows[-1])

    def test_g2208_reverse_mount_keeps_raw_correction_and_signed_position(self):
        phase = np.arange(16000)+.5
        field = np.minimum(phase, 16000-phase)/8000
        ends = []
        for sign in (1, -1):
            raw = .91 + field*sign
            codes = np.rint(raw * ls.CPR + 12*np.cos(2*np.pi*raw))
            grid = [(.2, 0., int(v % ls.CPR), i) for i, v in enumerate(codes)]
            end = dict(direction=sign, pole_pairs=7, calibration=4, fault=0, offset=.1,
                       driver_awake=0, pwm_channels=0, isr_max=7400, calibration_concentration=.99)
            rows = grid_rows(grid, end)
            self.assertAlmostEqual(rows[1000]["calibration_angle"], (field[1000]*7 % 1)*2*np.pi)
            self.assertAlmostEqual(rows[0]["position"], (sign*codes[0] % ls.CPR)/ls.CPR)
            values, _ = project(rows)
            self.assertAlmostEqual(values[0], -12, delta=.06)
            self.assertAlmostEqual(values[32], 12, delta=.06)
            end["encoder_table_q6"] = np.rint(values*64).tolist()
            validate_scan(rows)
            ends.append(end)
        with self.assertRaisesRegex(ValueError, "mix"):
            compare(*ends)

    def test_validation_must_include_current_table_and_two_consistent_references(self):
        a = dict(encoder_table_q6=[0]*64, offset=2*np.pi-.001)
        b = dict(encoder_table_q6=[30, -30]*32, offset=.001)
        bad = dict(encoder_table_q6=[300, -300]*32, offset=0.)
        self.assertTrue(compare(a, b)["ok"])
        self.assertFalse(consistent([a, b, bad]))
        self.assertEqual(consistent([a, bad, b, a]), [0, 2, 3])
        self.assertFalse(consistent([a, a, b, bad]))

    def test_full_grid_replay_rejects_duplicates_and_corrupt_points(self):
        phase = np.arange(16000)+.5
        x = np.minimum(phase, 16000-phase)/8000
        raw = np.rint(x*ls.CPR + 12*np.cos(2*np.pi*2*x))
        end = dict(direction=1, pole_pairs=11, calibration=4, fault=0, offset=.1,
                   driver_awake=0, pwm_channels=0, isr_max=7430, calibration_concentration=.98)
        scans = [grid_rows([(.4, q, int(v % ls.CPR), i) for i, v in enumerate(raw)], end.copy())
                 for q in (0., .001, -.001)]
        for data in scans:
            data[-1]["encoder_table_q6"] = np.rint(64*project(data)[0]).tolist()
        self.assertTrue(analyze(scans)["accepted"])
        with self.assertRaisesRegex(ValueError, "separate"):
            analyze([scans[0], scans[1], scans[0]])
        scans[2][-1]["encoder_table_q6"][0] += 64
        with self.assertRaisesRegex(ValueError, "projection"):
            analyze(scans)
        scans[0][1234]["calibration_ticks"] += 1
        with self.assertRaisesRegex(ValueError, "point 1234"):
            validate_scan(scans[0])
