import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

try:
    import numpy as np
    from cogging_model import LEAD_S, map_info, predict, sixth_cosine
    from fit_cogging_residual import (DENSE_ORDERS, angle_fit, basis, delay_estimate, load_trace, main,
                                      periodic_update, quantize)
except ImportError:
    np = None


@unittest.skipIf(np is None, "numpy unavailable")
class ResidualFitTests(unittest.TestCase):
    def test_current_zero_weight_is_local_to_the_electrical_fundamental(self):
        h = np.array([2, 11, 22])
        a = np.array([.04, 1., 2., 3., 4., 5., 6.])
        b = np.array([-.03, 1., 4., 5., 6., 7., 8.])
        np.testing.assert_allclose(periodic_update(a, b, h, 11, .5), [0, 1, 1.5, 4, 5, 3, 7])
        with self.assertRaises(ValueError):
            periodic_update(a, b, h, 11, 2)

    def test_direction_bias_does_not_enter_periodic_map(self):
        # Oversample one quadrant to exercise the equal-angle weighting.
        phase = np.r_[np.arange(1024)/1024, np.tile(np.arange(256)/1024, 3)]
        periodic = .035*np.cos(4*np.pi*phase) + .008*np.sin(44*np.pi*phase)
        data = [(phase, periodic+.003+sign*.042, sign*.1, "") for sign in (1,-1)]
        forward, reverse = (angle_fit(data, sign) for sign in (1,-1))
        mean = (forward+reverse)/2
        self.assertAlmostEqual((forward[0]-reverse[0])/2, .042, places=5)
        self.assertAlmostEqual(mean[0], .003, places=5)
        mean[0] = 0
        self.assertLess(np.max(abs(basis(phase) @ mean - periodic)), .0002)

    def test_requires_both_directions_and_angle_coverage(self):
        phase = np.arange(1100)/4096
        block = (phase, np.zeros(len(phase)), .1, "")
        for sign in (-1, 1):
            with self.assertRaises(ValueError):
                angle_fit([block], sign)

    def test_dense_fit_resolves_sidebands_only_with_angular_coverage(self):
        phase = np.arange(4096)/4096
        wave = .0013*np.cos(2*np.pi*49*phase) - .0007*np.sin(2*np.pi*134*phase)
        data = [(phase, wave, .1, "")]
        dense = angle_fit(data, 1, DENSE_ORDERS)
        self.assertLess(np.max(abs(basis(phase, DENSE_ORDERS) @ dense - wave)), .00001)
        sparse = angle_fit(data, 1)
        self.assertGreater(np.std(basis(phase) @ sparse - wave), .001)
        with self.assertRaisesRegex(ValueError, "508/512"):
            angle_fit([(np.tile(phase[::16], 16), wave, .1, "")], 1, DENSE_ORDERS)

    def test_clipping_and_rounding_add_no_friction_term(self):
        phase = np.arange(1024)/1024
        table = .02 + .04*np.cos(44*np.pi*phase) + .055*np.cos(96*np.pi*phase)
        codes = quantize(table, .8e-4, 975)
        self.assertEqual(codes.sum(), 0)
        self.assertEqual(np.max(abs(codes)), 975)
        with self.assertRaises(ValueError):
            quantize(table*np.nan, .8e-4, 975)

    def test_estimate_additional_lead_with_friction_and_weak_interference(self):
        phase = np.arange(8192)/8192
        table = .031*np.cos(44*np.pi*phase) + .042*np.sin(96*np.pi*phase)
        data = []
        for speed in (-.1, .1):
            theta = (phase + speed*.0006)*2*np.pi
            y = 1.06*(.031*np.cos(22*theta) + .042*np.sin(48*theta) - table)
            y += np.sign(speed)*(.042 + .003*np.sin(2*np.pi*66*phase))
            data.append((phase, y, speed, ""))
        odd = (angle_fit(data, 1)-angle_fit(data, -1))*.5
        estimate = delay_estimate(table, odd, .1, 1.06)
        self.assertEqual(estimate["orders"], [22, 48])
        self.assertAlmostEqual(estimate["extra_lead_s"], .0006, delta=.000005)
        self.assertLess(estimate["after_a"], .01 * estimate["before_a"])

    def test_corrected_sixth_and_signed_advance_use_different_angles(self):
        codes = np.array([0, 3, 120, 7900, 16382, 16383])
        v = np.array([-.5, -.1, -.02, 0., .1, .5])
        table = np.rint(64*23*np.cos(np.arange(64)*np.pi/16))
        offset = 3.12
        model = dict(position=codes/16384, velocity=v, modern=True, gain=1.06, lead_s=LEAD_S,
                     sixth_cosine=sixth_cosine(codes, v, dict(direction=1, pole_pairs=11, offset=offset), table))
        profile = dict(extra_lead_s=.000329, phase_lead_counts=3, sixth_a_per_rev_s=.0075)
        data = .05*np.sin(np.arange(1024)*np.pi*22/512)
        phase, applied = predict(data, model, profile)
        expected = (codes/16384 + v*(LEAD_S+.000329) + 3*np.clip(v*10, -1, 1)/16384) % 1
        np.testing.assert_allclose(phase, expected)
        p = (codes+np.interp(codes/256, np.arange(64), table, period=64)/64)/16384
        angle = 11*2*np.pi*(p + v*31e-6)-offset
        lookup = 1.06*np.interp(expected*1024, np.arange(1024), data, period=1024)
        np.testing.assert_allclose(applied, np.clip(lookup+.0075*v*np.cos(6*angle), -.053, .053))
        with self.assertRaisesRegex(ValueError, "flat schedule"):
            predict(data, dict(model, velocity=v*2), profile)
        with self.assertRaisesRegex(ValueError, "encoder table"):
            predict(data, dict(model, sixth_cosine=None), profile)

    def test_cli_replay_independence_and_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            base = folder/"old.hpp"
            grid = np.arange(1024)/1024
            data = .03*np.cos(grid*2*np.pi*22)
            codes = np.rint(10000*(data+.008*np.cos(grid*2*np.pi*2))).astype(int)
            base.write_text("inline constexpr float reference_offset = 3.1F;\n"
                            "inline constexpr float gain = 1.0F;\n"
                            "inline constexpr int direction = 1;\n"
                            "inline constexpr unsigned pole_pairs = 11;\n"
                            "inline constexpr std::array<std::int16_t, 1024> current_100ua{{\n" +
                            ", ".join(map(str, codes))+"\n}};\n")
            meta, original = map_info(base)
            files = []
            for v in (.1, -.1, .2, -.2):
                p = np.sign(v)*np.arange(2048)/1024
                phase = p + v*(LEAD_S+.000329) + np.sign(v)*3/16384
                y = 1.06*np.interp(phase*1024, np.arange(1024), data, period=1024) + np.sign(v)*.04
                capture = [dict(samples=20*i, position=x, velocity=v,
                                encoder=int(x*16384) % 16384, iq_target=q)
                           for i, (x, q) in enumerate(zip(p, y))]
                r = dict(completed=True, target=v, cogging="on", mode="velocity", current_limit=.3, settle=0,
                         map=meta, initial=dict(offset=3.1, direction=1, pole_pairs=11), captures=[capture])
                path = folder/f"trace{v}.json"
                path.write_text(json.dumps(r))
                files.append(str(path))
            header, report = folder/"new.hpp", folder/"result.json"
            args = ["--base", str(base), "--train", *files[:2], "--validate", *files[2:],
                    "--header", str(header), "--report", str(report), "--fraction", "1",
                    "--extra-lead-us", "329", "--phase-counts", "3"]
            with patch("builtins.print"):
                main(args)
            updated, candidate = map_info(header)
            self.assertAlmostEqual(updated["phase_lead_counts"], 3.)
            self.assertLess(max(abs(candidate)), max(abs(original)))
            self.assertAlmostEqual(float(np.sum(candidate)), 0.)
            for run in json.loads(report.read_bytes())["validation"]:
                self.assertLess(run["after_a"], run["static_a"])
            with self.assertRaisesRegex(ValueError, "matching map"):
                load_trace(Path(files[0]), candidate, updated)
            duplicate = json.loads(Path(files[0]).read_bytes())
            duplicate["extra"] = "renamed copy"
            Path(files[2]).write_text(json.dumps(duplicate))
            with self.assertRaisesRegex(ValueError, "independent"):
                main(args)
