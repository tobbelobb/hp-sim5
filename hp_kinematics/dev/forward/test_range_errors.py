"""Measure the noise and bias actually delivered to the Forward solver."""
from dataclasses import replace
import math
import random
import subprocess
import unittest

import numpy as np

from run_tests import (
    BUILD, add_bias, add_gaussian_noise, load_samples, make_config_header,
    make_input_lines, perturb_ranges,
)


def payouts(samples):
    header = make_config_header(samples[0].config, len(samples[0].anchors))
    lines, _, skipped = make_input_lines(samples, use_flex=False)
    assert not skipped
    result = subprocess.run(
        [BUILD / "solver_quadratic", "--payouts"], input="\n".join([header, *lines]) + "\n",
        capture_output=True, text=True, check=True)
    return np.array([list(map(float, s.split())) for s in result.stdout.splitlines()])


class RangeErrorTests(unittest.TestCase):
    def setUp(self):
        self.sample = load_samples("clean_baseline_HP5.jsonl")[0]

    def test_requested_mm_reach_the_fractional_encoder_decoder(self):
        # The old constant 75 mm, 1:1 conversion delivered 0.098 to 0.196 mm.
        for pattern in ("HP5", "Slideprinter", "Spidercam", "CubeCorners"):
            sample = load_samples(f"clean_baseline_{pattern}.jsonl")[0]
            positive, negative = (add_bias([sample], [mm])[0] for mm in (5., -5.))
            baseline, high, low = payouts([sample, positive, negative])
            np.testing.assert_allclose(high - baseline, 5., atol=2e-4, rtol=0)
            np.testing.assert_allclose(low - baseline, -5., atol=2e-4, rtol=0)

    def test_constant_radius_at_zero_and_changing_radius_away_from_zero(self):
        for buildup in (0., .35, -.2):
            cfg = dict(self.sample.config, spool_buildup_factor=buildup,
                       spool_r_in_origin=[27., 45., 30., 50., 70.],
                       lines_per_spool=[2, 1, 1, 2, 3], mechanical_advantage=[1, 2, 4, 3, 5])
            sample = replace(self.sample, config=cfg, motor_deg=[0., 1050., -2000., 1500., -1000.])
            original = list(sample.motor_deg)
            biased = add_bias([sample], [5., -5.])[0]
            noisy = add_gaussian_noise([sample], 3., random.Random(42))[0]
            rng = random.Random(42)
            errors = [rng.gauss(0., 3.) for _ in original]
            base, bias, noise = payouts([sample, biased, noisy])
            np.testing.assert_allclose(bias - base, [5., -5., 5., -5., 5.], atol=5e-5, rtol=0)
            np.testing.assert_allclose(noise - base, errors, atol=5e-5, rtol=0)
            self.assertEqual(original, sample.motor_deg)
            self.assertEqual(original, add_bias([sample], [0.])[0].motor_deg)
            if not buildup:
                self.assertAlmostEqual(biased.motor_deg[0], 5 * 360 * (255 / 20) / (math.tau * 27))

    def test_invalid_motor_settings_and_out_of_range_requests_are_rejected(self):
        for key, value in (("spool_r_in_origin", 0), ("motor_gear_teeth", 0),
                           ("lines_per_spool", -1), ("mechanical_advantage", math.nan)):
            cfg = {**self.sample.config, key: value}
            with self.assertRaisesRegex(ValueError, key):
                add_bias([replace(self.sample, config=cfg)], [5.])
        with self.assertRaisesRegex(ValueError, "physical drum branch"):
            add_bias([self.sample], [1e6])
        with self.assertRaisesRegex(ValueError, "per anchor"):
            perturb_ranges(self.sample, [1.])


if __name__ == "__main__":
    unittest.main()
