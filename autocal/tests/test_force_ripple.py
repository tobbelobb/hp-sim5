import numpy as np
import pytest

from autocal.force_ripple import _PERIODS, _force_period
from autocal import fit_stage


@pytest.mark.parametrize("ripple", [True, False])
def test_force_period_requires_a_signal_across_sweeps(ripple):
    rng = np.random.default_rng(14)
    groups = np.repeat(np.arange(6), 24)
    theta = rng.uniform(0, 2 * np.pi, len(groups))
    motor = np.tile(np.arange(3), len(groups) // 3)
    geometry = np.column_stack([np.ones(len(groups)), rng.normal(size=(len(groups), 3))])
    sensitivity = rng.uniform(.03, .10, size=len(groups))
    phase = theta[:, None] * _PERIODS
    trig = np.stack([np.sin(phase), np.cos(phase)], axis=-1)
    harmonics = (sensitivity[:, None, None, None] * np.eye(3)[motor, None, :, None]
                 * trig[:, :, None, :]).reshape(len(groups), len(_PERIODS), 6)
    coefficients = np.array([[.6, 0.], [-.29, .23], [.3, -.11]])
    residuals = geometry @ np.array([.02, -.04, .08, .017]) + rng.normal(0, .001, len(groups))
    if ripple:
        residuals -= harmonics[:, 136] @ coefficients.ravel()
    fit = _force_period(residuals, geometry, harmonics, groups)
    if not ripple:
        assert fit is None
        return
    period, fitted, gain = fit
    assert period == 137
    assert fitted == pytest.approx(coefficients, abs=.007)
    assert gain > .99


def test_force_ripple_refit_uses_the_applied_stiffness_for_both_solves(monkeypatch):
    dataset = {"machine_type": "hangprinter_3"}
    corrected = {"machine_type": "hangprinter_3", "corrected": True}
    shifted = {"machine_type": "hangprinter_3", "shifted": True}
    anchors = np.ones((4, 3))
    home = np.ones(4)
    baseline = {"anchors": anchors, "num_points": 2, "rejected_points": np.array([], dtype=int),
                "point_residuals_mm": np.array([1.0, 1.0])}
    calls = []

    def fit(data, seed, **options):
        calls.append((data, options["fit_home_offsets"], options["structural_compliance_mm_per_n"]))
        return {**baseline, "success": True, "home_offsets_mm": home,
                "point_residuals_mm": np.array([0.1, 0.1])}

    monkeypatch.setattr(fit_stage, "_at_far_bound", lambda *_: False)
    monkeypatch.setattr(fit_stage, "correct_hp3_force_ripple", lambda *_, **_options: (corrected, {}))
    monkeypatch.setattr(fit_stage, "shift_dataset_home_offsets", lambda *_: shifted)
    monkeypatch.setattr(fit_stage, "fit_pose_least_squares", fit)
    c = (0.08,) * 4
    result = fit_stage._refit_force_ripple(dataset, baseline, home, True, structural_compliance_mm_per_n=c)
    assert result is not None
    assert calls == [(corrected, True, c), (shifted, False, c)]
