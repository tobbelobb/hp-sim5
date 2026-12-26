"""Independent range errors through the pinned Klipper winch C helper and Autocal."""
from dataclasses import replace
import random

import numpy as np
import pytest

from autocal.spool_model import WinchSpoolModel
from hp_kinematics.dev.forward import run_tests as comparison


def decode(sample):
    ffi, lib = comparison.klipper_ffi()
    wf, motors = comparison.klipper_inputs(ffi, lib, sample, use_flex=True)
    return np.array([lib.winch_flex_motor_to_line_pos(wf, i, m) for i, m in enumerate(motors)])


@pytest.mark.parametrize("buildup", [0., .043003, .35])
@pytest.mark.parametrize("gears", [(255, 20), (1, 1)])
def test_requested_errors_reach_klipper_and_autocal(buildup, gears):
    sample = comparison.load_samples("clean_baseline_HP5.jsonl")[0]
    radii, reeving = [30., 45., 55., 24., 65.], [1, 2, 3, 4, 2]
    spool, motor = gears
    cfg = dict(sample.config, spool_buildup_factor=buildup, spool_gear_teeth=spool,
               motor_gear_teeth=motor, spool_r_in_origin=radii, mechanical_advantage=reeving)
    sample = replace(sample, config=cfg, motor_deg=[-640., 240., 0., 370., -100.])
    reference = [WinchSpoolModel.from_firmware(
        base_radius=r, buildup_factor=buildup, spool_to_motor_gearing_factor=spool / motor,
        mechanical_advantage=u, lines_per_spool=1) for r, u in zip(radii, reeving)]
    rng = random.Random(162)
    for noisy, errors in (
        (comparison.add_bias([sample], [5.])[0], [5.] * 5),
        (comparison.add_bias([sample], [-5.])[0], [-5.] * 5),
        (comparison.add_gaussian_noise([sample], 5., random.Random(162))[0],
         [rng.gauss(0., 5.) for _ in range(5)]),
    ):
        np.testing.assert_allclose(decode(noisy) - decode(sample), errors, atol=1e-10, rtol=0)
        decoded = [model.delta_linepos_mm(m, m0) for model, m, m0 in
                   zip(reference, noisy.motor_deg, sample.motor_deg)]
        np.testing.assert_allclose(decoded, errors, atol=1e-10, rtol=0)


def test_klipper_comparison_uses_production_cost_cutoff():
    sample = comparison.load_samples("clean_baseline_HP5.jsonl")[0]
    biased = comparison.add_bias([sample], [5.])[0]
    clean, rejected = comparison.run_solver([sample, biased], "klipper", use_flex=True)
    assert clean.ok and clean.cost < 1
    assert not rejected.ok and rejected.cost > 10
    assert clean.iterations > 0 and rejected.iterations > 0


def test_klipper_does_not_silently_change_winding_or_reeving():
    sample = comparison.load_samples("clean_baseline_HP5.jsonl")[0]
    for key, value in (("lines_per_spool", [2]), ("mechanical_advantage", [1.1])):
        cfg = {**sample.config, key: value}
        with pytest.raises(ValueError, match="Klipper"):
            decode(replace(sample, config=cfg))
