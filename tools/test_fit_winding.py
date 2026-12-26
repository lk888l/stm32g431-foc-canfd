import math
import unittest

from fit_winding import DT, WIDTHS, fit


def winding(limit):
    record = dict(initial=dict(pole_pairs=7, direction=1, calibration=4, fault=0, offset=0.),
                  final=dict(fault=0), completed=True, kind=11, encoder_table_q6=[0]*64,
                  trials=[], limit=limit)
    for sign in (-1, 1):
        rows = []
        # A stationary q-axis quadratic with known derivative. Trapezoidal
        # integration is exact for its derivative, even across timer wrap.
        for i in range(96):
            t = i * DT / .005
            q = sign * limit * (2*t - t*t)
            derivative = sign * limit * (2 - 2*t) / .005
            b = q * math.sqrt(3) / 2
            voltage = 9.3*q + .0017*derivative + .12*2/math.sqrt(3)*math.tanh(b/.035)
            rows.append(dict(raw_abc=[0., b, -b], applied_ab=[0., voltage], mask=7, encoder=0,
                             samples=(i-38) & 0xffffffff, velocity=0., iq_target=sign*limit))
        record["trials"].append(dict(target=sign, samples=rows))
    return record


class WindingFitTests(unittest.TestCase):
    def test_known_parameters_with_rejected_samples(self):
        records = [winding(.25), winding(.45)]
        rows = records[0]["trials"][0]["samples"]
        rows[18].update(mask=3, applied_ab=[0., 80.])
        rows[40]["raw_abc"][1] += .2
        for width in WIDTHS:
            result = fit(records, width, .044)
            self.assertAlmostEqual(result["resistance_ohm"], 9.3)
            self.assertAlmostEqual(result["inductance_mh"], 1.7)
            self.assertAlmostEqual(result["odd_drop_v"], .12)

    def test_requires_both_directions_and_multiple_limits(self):
        records = [winding(.2), winding(.4)]
        with self.assertRaises(ValueError):
            fit(records[:1], 8, .044)
        for record in records:
            record["trials"].pop()
        with self.assertRaises(ValueError):
            fit(records, 8, .044)

    def test_bad_calibration_gap_and_invalid_frames(self):
        for key, value in (("pole_pairs", 11), ("direction", -1), ("calibration", 0)):
            record = winding(.25)
            record["initial"][key] = value
            with self.assertRaises(ValueError):
                fit([record, winding(.4)], 8, .044)
        for key, value in (("samples", 65), ("mask", 8), ("encoder", 16384),
                           ("velocity", math.nan), ("iq_target", .6)):
            record = winding(.25)
            record["trials"][0]["samples"][2][key] = value
            with self.assertRaises(ValueError):
                fit([record, winding(.4)], 8, .044)


if __name__ == "__main__":
    unittest.main()
