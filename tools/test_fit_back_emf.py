import json
import math
from pathlib import Path
import tempfile
import unittest

from fit_back_emf import fit, plateau


class BackEmfFitTests(unittest.TestCase):
    def test_plateau_ignores_ramp_and_accepts_timer_wrap(self):
        state = dict(velocity=5., id=0., iq=0., fault=0, status=39, warnings=0,
                     position=0., pole_pairs=7, offset=0., voltage_a=0., voltage_b=1., voltage_c=-1.)
        rows = [dict(state, samples=0xfffffd00, voltage_b=8.)]
        rows.extend(dict(state, samples=i*100) for i in range(10))
        record = dict(completed=True, captures=[[dict(samples=0xffffff00)]], settle=.01, snapshots=rows)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"trial.json"
            path.write_text(json.dumps(record))
            result = plateau(path, 10.1, .0015, 0.)
        self.assertEqual(result["points"], 10)
        self.assertAlmostEqual(result["emf"], 2/math.sqrt(3))

    def test_separates_voltage_drop_from_back_emf_in_both_directions(self):
        groups = [dict(omega=w, emf=0.104*w+math.copysign(0.12, w)) for w in (40, 75, -40, -75)]
        result = fit(groups)
        self.assertAlmostEqual(result["ke_v_per_mechanical_rad_s"], 0.104)
        self.assertAlmostEqual(result["odd_voltage_offset"], 0.12)
        self.assertLess(result["residual_rms_v"], 1e-12)

    def test_rejects_unidentifiable_or_single_direction_data(self):
        for speeds in ((40, 40, -40, -40), (40, 60, 75, 80), (40, -75)):
            with self.assertRaises(ValueError):
                fit([dict(omega=w, emf=w*.104) for w in speeds])


if __name__ == "__main__":
    unittest.main()
