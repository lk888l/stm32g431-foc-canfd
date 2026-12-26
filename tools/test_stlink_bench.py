#!/usr/bin/env python3
"""Transport-free checks for the attended bench command sequences and cleanup."""
import contextlib
import io
import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import stlink_bench


class SimulatedBench(stlink_bench.Bench):
    def __init__(self, *_):
        self.symbols = {}
        self.events = []
        self.status = 0x40
        self.position = 3.9
        self.velocity = 0
        self.active = False

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def stop(self):
        self.events.append(("stop",))
        self.active = False
        self.status = 0x40

    def snapshot(self):
        self.events.append(("snapshot", self.active))
        return dict(status=self.status, position=self.position, velocity=self.velocity,
                    iq=0.0, id=0.0, current_limit=0.25, calibration=4, fault=0)

    def nmt(self, command):
        self.events.append(("nmt", command))

    def sdo(self, index, sub=0, value=None, size=4, fmt=None):
        self.events.append(("sdo", index, sub, value, size, fmt))
        if value is None and index == 0x6041:
            return struct.pack("<I", self.status)
        if index == 0x6040:
            self.status = {6: 0x21, 7: 0x23, 15: 0x27, 31: 0x1027, 95: 0x1027}[value]
            self.active = self.status & 0x6F == 0x27
        return b"\0" * 4


class BenchCommandsTest(unittest.TestCase):
    def test_local_swd_dump_only_for_complete_ram_blocks(self):
        bench = SimulatedBench()
        bench.local_dump = True
        block = list(range(16))
        def reply(command):
            if command.startswith("dump_image"):
                path = Path(command.split("{")[1].split("}")[0])
                self.assertFalse(path.exists())
                path.write_bytes(struct.pack("<16I", *block))
                return ""
            return " ".join(map(str, block))
        with patch.object(bench, "command", side_effect=reply) as run:
            self.assertEqual(bench.frozen_words(0x20001000, 16), block)
            self.addCleanup(bench._dump_dir.cleanup)
            self.assertEqual(run.call_count, 2)
            self.assertTrue(run.call_args.args[0].startswith("dump_image"))
            self.assertEqual(bench.read(0x40000000, 16), block)
            self.assertTrue(run.call_args.args[0].startswith("read_memory"))
            with self.assertRaisesRegex(RuntimeError, "Incomplete"):
                bench.read(0x20001000, 17)

    def test_startup_trace_is_signed_and_rotated_before_use(self):
        bench = SimulatedBench()
        bench.symbols = dict(roller_zero_frames=4, roller_trace_request=8, roller_trace_data=12)
        bench.snapshot = lambda: dict(zero_state=2, driver_awake=0, pwm_channels=0)
        buffer = struct.pack("<3b", -128, 0, 127) + bytes([1, 2, 3]) * 1023
        words = struct.unpack("<768I", buffer)
        request = 0

        def read(address, count):
            if address in (4, 8):
                return [1025 if address == 4 else request]
            i = (address-12)//4
            return words[i:i+count]

        bench.frozen_words = read
        r = bench.zero_capture()
        self.assertEqual(len(r["delta"]), 1024)
        self.assertEqual(r["delta"][0], (1, 2, 3))
        self.assertEqual(r["delta"][-1], (-128, 0, 127))
        request = 1
        with self.assertRaisesRegex(RuntimeError, "replaced"):
            bench.zero_capture()

    def test_single_turn_shortest_path_and_half_turn_tie(self):
        self.assertAlmostEqual(stlink_bench.position_distance(3.9, 0.1, True), 0.2)
        self.assertAlmostEqual(stlink_bench.position_distance(3.1, 0.9, True), -0.2)
        self.assertEqual(stlink_bench.position_distance(3, 0.5, True), -0.5)
        self.assertAlmostEqual(stlink_bench.position_distance(3.9, 1.2, True, True), 0.2)
        self.assertAlmostEqual(stlink_bench.position_distance(3.9, 1.2, False, True), 1.2)

    def test_far_multi_turn_target_rejected_before_enable(self):
        bench = SimulatedBench()
        with self.assertRaisesRegex(ValueError, "travel"):
            bench.enable_position(20)
        self.assertFalse(bench.active)
        self.assertNotIn(("nmt", 1), bench.events)

    def test_enable_uses_lightweight_status_reads(self):
        bench = SimulatedBench()
        bench.enable_velocity()
        self.assertTrue(bench.active)
        self.assertNotIn(("snapshot", True), bench.events)
        reads = [event for event in bench.events if event[:3] == ("sdo", 0x6041, 0)]
        self.assertEqual(len(reads), 3)

    def test_relative_position_refresh_does_not_retrigger(self):
        bench = SimulatedBench()
        with patch.object(stlink_bench, "Bench", return_value=bench), contextlib.redirect_stdout(io.StringIO()):
            stlink_bench.main(["multi-position", "1.25", "--relative", "--seconds", "1"])
        targets = [event for event in bench.events if event[:2] == ("sdo", 0x607A)]
        self.assertEqual(len(targets), 1)
        controlwords = [event[3] for event in bench.events if event[:2] == ("sdo", 0x6040)]
        self.assertEqual(controlwords[:3], [6, 7, 15])
        self.assertTrue(controlwords[3:] and all(value == 0x5F for value in controlwords[3:]))
        self.assertFalse(bench.active)

    def test_mit_is_complete_before_enable_and_disables_packed_mode(self):
        bench = SimulatedBench()
        initial, target = bench.enable_mit(position=0.1, relative=True, kp=0.0104, kd=0.0024)
        self.assertAlmostEqual(target, initial["position"] + 0.1)
        setup = bench.events[:bench.events.index(("nmt", 1))]
        self.assertIn(("sdo", 0x2004, 1, 0, 1, None), setup)
        for sub, value, size, fmt in ((1, target, 4, "<f"), (2, 0, 4, "<f"),
                                     (3, 0, 4, "<f"), (4, 10, 2, None), (5, 2, 2, None)):
            self.assertIn(("sdo", 0x2003, sub, value, size, fmt), setup)

    def test_records_preserve_pre_motion_origin_and_resolve_position_target(self):
        for mode, target, relative, expected in (
            ("position", 0.1, False, 4.1),
            ("multi-position", 1.25, True, 5.15),
            ("multi-position", 1.25, False, 1.25),
        ):
            with self.subTest(mode=mode, relative=relative):
                bench = SimulatedBench()
                args = SimpleNamespace(operation=mode, target=target, relative=relative, speed=1, seconds=1)
                records = []
                # Activation and ACK polling also consume monotonic reads; advance only in sleep.
                clock = [0.0]
                original_snapshot = bench.snapshot
                def moving_snapshot():
                    state = original_snapshot()
                    if bench.active:
                        state["position"] += 0.03
                    return state
                with patch.object(stlink_bench.time, "monotonic", side_effect=lambda: clock[0]), \
                     patch.object(bench, "snapshot", side_effect=moving_snapshot), \
                     patch.object(stlink_bench.time, "sleep", side_effect=lambda _: clock.__setitem__(0, 2)):
                    stlink_bench.run_motion(bench, args, records)
                self.assertEqual(len(records), 1)
                self.assertEqual(records[0]["initial_position"], 3.9)
                self.assertAlmostEqual(records[0]["position"], 3.93)
                self.assertAlmostEqual(records[0]["resolved_target"], expected)

    def test_invalid_inputs_never_open_transport(self):
        cases = (["velocity", "nan"], ["velocity", "1", "--seconds", "inf"],
                 ["torque", "201"], ["position", "0", "--speed", "0"],
                 ["mit", "--kp", "nan"], ["mit", "--torque", "0.006"],
                 ["velocity", "1", "--current-limit", "nan"])
        for argv in cases:
            with self.subTest(argv=argv), patch.object(stlink_bench, "Bench") as bench:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    stlink_bench.main(argv)
                bench.assert_not_called()

    def test_motion_requires_current_feedback_and_motion_build(self):
        for state, message in (({"no_motion": 1}, "Bringup"),
                               ({"offsets_valid": 0, "zero_reason": 1}, "offset outside range")):
            bench = SimulatedBench()
            snapshot = dict(bench.snapshot(), **state)
            with patch.object(bench, "snapshot", return_value=snapshot):
                with self.assertRaisesRegex(RuntimeError, message):
                    bench.enable_velocity()
            self.assertNotIn(("nmt", 1), bench.events)

    def test_run_motion_sets_current_limit_before_enable(self):
        bench = SimulatedBench()
        args = SimpleNamespace(operation="velocity", target=0.1, seconds=0, current_limit=0.05)
        stlink_bench.run_motion(bench, args, [])
        limit = ("sdo", 0x6072, 0, 200, 2, None)
        self.assertIn(limit, bench.events[:bench.events.index(("nmt", 1))])

    def test_mit_higher_stiffness_preserves_wire_units(self):
        bench = SimulatedBench()
        bench.enable_mit(position=0.08, relative=True, kp=3, kd=0.04)
        self.assertIn(("sdo", 0x2003, 4, 3000, 2, None), bench.events)
        self.assertIn(("sdo", 0x2003, 5, 40, 2, None), bench.events)
        with self.assertRaises(ValueError):
            bench.enable_mit(kp=5.1)

    def test_calibration_block_preserves_diagnostics_and_stops(self):
        bench = SimulatedBench()
        state = dict(bench.snapshot(), offsets_valid=0, zero_reason=1, fault=0x5210)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "blocked.json"
            with patch.object(stlink_bench, "Bench", return_value=bench), \
                 patch.object(bench, "snapshot", return_value=state):
                with self.assertRaisesRegex(RuntimeError, "Current-zero"):
                    stlink_bench.main(["--output", str(path), "calibrate"])
            self.assertEqual(json.loads(path.read_text())[0]["zero_reason"], 1)
        self.assertFalse(bench.active)
        self.assertFalse(any(e[:3] == ("sdo", 0x2100, 1) for e in bench.events))

    def test_overspeed_stops_and_preserves_fault_sample(self):
        bench = SimulatedBench()
        bench.velocity = 8
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "trial.json"
            with patch.object(stlink_bench, "Bench", return_value=bench):
                with self.assertRaisesRegex(RuntimeError, "Motion trial aborted"):
                    stlink_bench.main(["--output", str(output), "torque", "100"])
            self.assertFalse(bench.active)
            records = json.loads(output.read_text(encoding="utf8"))
            self.assertEqual(records[-1]["velocity"], 8)
            self.assertEqual(records[-1]["target_iq"], 0.025)

    def test_stop_transport_failure_still_saves_telemetry(self):
        bench = SimulatedBench()
        def fail_trial(_bench, _args, records):
            records.append({"fault": 0x8130})
            raise RuntimeError("trial failure")
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "trial.json"
            with patch.object(stlink_bench, "Bench", return_value=bench), \
                 patch.object(stlink_bench, "run_motion", side_effect=fail_trial), \
                 patch.object(bench, "stop", side_effect=ConnectionError("stop failure")):
                with self.assertRaises(ConnectionError):
                    stlink_bench.main(["--output", str(output), "torque", "100"])
            self.assertEqual(json.loads(output.read_text(encoding="utf8")), [{"fault": 0x8130}])

    def test_stop_failure_halts_before_disabling_power(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench._guard_armed = False
        halted = False
        registers = {0x48000418: 0, 0x40012C20: 0x1111}
        def command(value):
            nonlocal halted
            self.assertEqual(value, "halt")
            halted = True
        def write(address, values):
            # A running ISR can undo a raw nSLEEP write; the fallback must
            # first remove that race and preserve the ADC trigger channel.
            self.assertTrue(halted)
            registers[address] = values[0]
        with patch.object(bench, "nmt", side_effect=TimeoutError("NMT failed")), \
             patch.object(bench, "command", side_effect=command), \
             patch.object(bench, "write", side_effect=write), \
             patch.object(bench, "read", side_effect=lambda address, _: [registers[address]]):
            with self.assertRaisesRegex(TimeoutError, "NMT failed"):
                bench.stop()
        self.assertTrue(halted)
        self.assertEqual(registers[0x48000418], 1 << (10 + 16))
        self.assertEqual(registers[0x40012C20], 0x1000)

    def test_lost_guarded_stop_keeps_board_timeout_running(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench._guard_armed = True
        with patch.object(bench, "nmt", side_effect=TimeoutError("SWD offline")), \
             patch.object(bench, "command") as command:
            with self.assertRaisesRegex(TimeoutError, "SWD offline"):
                bench.stop()
            command.assert_not_called()

    def test_snapshot_waits_for_new_sequence_before_bulk_read(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench.state, bench.request = 0x20000000, 0x20000100
        polls = iter((2, 2, 3, 4, 4))
        calls = []
        words = [0x524C4142, 2, 4] + [0] * 28
        def read(address, count):
            calls.append((address, count))
            if address == bench.state + 8:
                return [next(polls)]
            if address == bench.request:
                return [10]
            return words
        with patch.object(bench, "read", side_effect=read), patch.object(bench, "write"):
            bench.snapshot()
        bulk = calls.index((bench.state, 31))
        self.assertEqual(sum(call == (bench.state + 8, 1) for call in calls[:bulk]), 4)
        self.assertEqual(calls.count((bench.state, 31)), 2)  # Confirm the frozen data agree.

    def test_local_snapshot_checks_publication_and_both_copies(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench.local_dump = True
        bench.symbols = {"roller_stream_generation": 1}
        bench.state, bench.request = 0x20000000, 0x20000100
        blob = struct.pack("<48I3f", 0x524C4142, 6, 4, 100, *([0]*44), 1., -1., 0.)
        first, second = bench._dump_path("a.bin"), bench._dump_path("b.bin")
        self.addCleanup(bench._dump_dir.cleanup)
        for answer, tail in (("2 4 6", blob), ("2 4 4", bytes(204)), ("2 6 6", blob),
                             ("4 4 4", blob), ("2 3 3", blob), ("2 4 4", blob[:-1])):
            first.write_bytes(blob)
            second.write_bytes(tail)
            with patch.object(bench, "command", return_value=answer):
                self.assertIsNone(bench._local_snapshot())
            self.assertFalse(first.exists() or second.exists())
        first.write_bytes(blob)
        second.write_bytes(blob)
        with patch.object(bench, "command", return_value="2 4 4") as run:
            state = bench.snapshot()
            self.assertEqual(run.call_count, 1)
            self.assertEqual((state["samples"], state["voltage_a"], state["voltage_b"]), (100, 1., -1.))

    def test_trace_is_frozen_complete_and_consecutive(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench._version = 5
        bench.symbols = dict(roller_trace_request=1, roller_trace_ack=2,
                             roller_trace_count=3, roller_trace_data=4)
        data = b"".join(struct.pack("<I5f", n*20, 0.2, 0.1, 0.05, 0, 0.04) for n in range(96))
        memory = {1: 9, 2: 10, 3: 96}
        def read(address, count):
            if address in memory:
                return [memory[address]]
            return struct.unpack_from(f"<{count}I", data, address-4)
        with patch.object(bench, "read", side_effect=read), \
             patch.object(bench, "write", side_effect=lambda address, words: memory.update({address: words[0]})):
            rows = bench.capture()
        self.assertEqual(len(rows), 96)
        self.assertEqual(rows[-1]["samples"], 1900)
        self.assertAlmostEqual(rows[0]["velocity"], 0.1)

    def test_version_five_voltage_snapshot(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench.state, bench.request = 0x20000000, 0x20000100
        sequences = iter((2, 4, 4, 4, 4))
        words = [0x524C4142, 5, 4] + [0] * 28
        def read(address, count):
            if address == bench.state + 8:
                return [next(sequences)]
            if address == bench.request:
                return [0]
            if address == bench.state + 124:
                return [0] * 17
            if address == bench.state + 192:
                return list(struct.unpack("<3I", struct.pack("<3f", 2, -1, -1)))
            return words
        with patch.object(bench, "read", side_effect=read), patch.object(bench, "write"):
            state = bench.snapshot()
        self.assertEqual((state["voltage_a"], state["voltage_b"], state["voltage_c"]), (2, -1, -1))

    def test_pwm_trace_uses_every_period_and_valid_compares(self):
        bench = SimulatedBench()
        good = struct.pack("<3H", 0, 2000, 4000)
        bad = struct.pack("<3H", 1, 4001, 2000)
        with patch.object(bench, "arm_capture", return_value=3) as arm, \
             patch.object(bench, "capture_ticks") as ticks, \
             patch.object(bench, "frozen_capture", side_effect=[good*512, good*511 + bad]) as read:
            self.assertEqual(bench.pwm_capture(), [(0, 2000, 4000)] * 512)
            arm.assert_called_once_with(12)
            read.assert_called_once_with(3, 512, 3072, None)
            ticks.assert_called_once_with(3, 511, 1)
            with self.assertRaisesRegex(RuntimeError, "TIM1"):
                bench.pwm_capture()

    def test_winding_step_includes_raw_current_and_applied_voltage(self):
        bench = SimulatedBench()
        good = struct.pack("<7f2H", -.5, .25, .25, 2., -1., 3., -.5, 7, 1234)
        bad = struct.pack("<7f2H", -.5, .25, .25, 2., -1., 3., 0., 7, 1234)
        with patch.object(bench, "capture_ticks", return_value=(0xffffffff, 94)), \
             patch.object(bench, "frozen_capture", side_effect=[good*96, bad*96]):
            row = bench.winding_capture(3)[1]
            self.assertEqual(row["samples"], 0)
            self.assertEqual(row["raw_abc"], [-.5, .25, .25])
            self.assertEqual(row["applied_ab"], [2., -1.])
            with self.assertRaisesRegex(RuntimeError, "winding"):
                bench.winding_capture(4)

    def test_v6_sample_formats_and_frozen_lut(self):
        bench = stlink_bench.Bench.__new__(stlink_bench.Bench)
        bench._version = 6
        frames = b"".join(struct.pack("<I5fI", i*20, 0.2, 1, 0, 0, 0, i*16) for i in range(96))
        adc = struct.pack("<7f2H", -0.5, 0.25, 0.25, 0.1, 0, 0.5, 0.6, 7, 1234) * 96
        ranks = struct.pack("<16H", *range(14), 7, 345) * 96
        encoder = struct.pack("<HHh", 1234, 1200, -45) * 512
        table = [0]*64
        table[0], table[63] = 123, -123
        valid = struct.pack("<64hI", *table, 1)
        with patch.object(bench, "arm_capture", return_value=1), \
             patch.object(bench, "capture_ticks", return_value=(0xFFFFFFF0, 0)), \
             patch.object(bench, "snapshot", return_value=dict(driver_awake=0, calibration=4, pole_pairs=11)), \
             patch.object(bench, "frozen_capture", side_effect=[frames, adc, ranks, encoder, valid, bytes(132)]):
            self.assertEqual(bench.capture()[1]["encoder"], 16)
            row = bench.current_capture(decimate=True)[1]
            self.assertEqual((row["samples"], row["mask"], row["encoder"]), (4, 7, 1234))
            self.assertEqual(bench.rank_capture()[0]["c"], (6, 8, 10))
            self.assertAlmostEqual(bench.encoder_capture()[0]["iq_target"], -0.045)
            self.assertEqual(bench.encoder_table(), table)
            with self.assertRaisesRegex(RuntimeError, "invalid encoder"):
                bench.encoder_table()


if __name__ == "__main__":
    unittest.main()
