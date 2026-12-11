import numpy as np
import pytest

from autocal.bootstrap_validation import bootstrap_path_errors, corroborated_checkpoint
from autocal.pose_fit import PosePhysicalModel
from autocal.stopping import StoppingPolicy


def fit(iteration, error, uncertainty=1.):
    return dict(iteration=iteration, bootstrap_path_errors_mm=error, anchor_uncertainty_mm=uncertainty)


def test_two_bad_acquisitions_can_retire_a_fit_even_when_their_jackknives_diverge():
    history = [fit(1, [0.] * 4), fit(2, [.1] * 4), fit(3, [.11] * 4, .8),
               fit(4, [.3] * 4, 200.), fit(5, [.4] * 4, 100.)]
    assert corroborated_checkpoint(history[:-1]) is None
    assert corroborated_checkpoint(history) == 2


@pytest.mark.parametrize("change", ["late improvement", "too small", "single path", "missing validation",
                                     "skipped acquisition", "no trusted active fit"])
def test_insufficient_evidence_keeps_normal_policy(change):
    history = [fit(1, [.05] * 3), fit(2, [.1] * 3), fit(3, [.3] * 3), fit(4, [.3] * 3)]
    if change == "late improvement":
        history[-1]["bootstrap_path_errors_mm"] = [.099] * 3
    elif change == "too small":
        history[-1]["bootstrap_path_errors_mm"] = [.11] * 3
    elif change == "single path":
        history[-1]["bootstrap_path_errors_mm"] = [.095, .095, .9]
    elif change == "missing validation":
        history[-2]["bootstrap_path_errors_mm"] = None
    elif change == "skipped acquisition":
        history[-1]["iteration"] += 1
    else:
        history[1]["anchor_uncertainty_mm"] = np.inf
    assert corroborated_checkpoint(history) is None


@pytest.mark.parametrize("precision,failed,underconstrained", [(0., False, False), (1., True, False), (1., False, True)])
def test_validation_respects_explicit_precision_and_fit_guards(tmp_path, precision, failed, underconstrained):
    policy = StoppingPolicy(stable_step_mm=precision, patience=8, stop_file=tmp_path / "stop")
    history = [fit(i, [error] * 4) for i, error in enumerate([.1, .1, .4, .5], start=1)]
    assert corroborated_checkpoint(history) == 1
    stop = policy.update(history, iteration=4, admissible=True, underconstrained=underconstrained,
                         refit_failed=failed, log_line=lambda _: None)
    assert stop.decision == "collect" and stop.checkpoint is None


@pytest.mark.parametrize("accepted, decision", [([True, False], "collect"), ([False, False], "accept")])
def test_validation_defers_to_independent_ranges_on_refined_points(tmp_path, accepted, decision):
    history = [fit(i, [error] * 4) for i, error in enumerate([.1, .1, .4, .5], start=1)]
    history[-1]["plan"] = {"dataset": {"sweeps": [{"data_points": [
        {"extra_sensor_ranges": [{"accepted": flag}]} for flag in accepted
    ]}]}}
    stop = StoppingPolicy(patience=8, stop_file=tmp_path / "stop").update(
        history, iteration=4, admissible=True, underconstrained=False, log_line=lambda _: None)
    assert stop.decision == decision


@pytest.fixture
def rough_paths():
    # Three exact encoder paths through known poses, with unloaded lines.
    anchors = np.array([[0., -1900., -280.], [1645., 950., -280.],
                        [-1645., 950., -280.], [0., 0., 1900.]])
    sweeps = []
    for drive in range(3):
        sensor = (drive + 1) % 3
        fixed = [(drive + 2) % 3, 3]
        position = [20. * drive, -30., 50.]
        lengths = np.linalg.norm(anchors - position, axis=1) - np.linalg.norm(anchors, axis=1)
        sweeps.append(dict(fixed_anchors=fixed, fixed_lengths=lengths[fixed], drive_anchor=drive,
                           sensor_anchor=sensor, data_points=[dict(l_drive=lengths[drive],
                           l_sensor=lengths[sensor], sensor_force_n=0.)]))
    data = dict(sweeps=sweeps, dimensions=3, num_anchors=4, machine_type="hangprinter_3",
                config={"m666_before_data_collection": {"S": 20000.}})
    plan = dict(anchors=anchors, home_offsets_mm=np.zeros(4), fit_model="point", physical_model=PosePhysicalModel())
    return data, plan


def test_bootstrap_scores_localize_a_range_discrepancy(rough_paths):
    data, plan = rough_paths
    np.testing.assert_allclose(bootstrap_path_errors(data, plan), np.zeros(3), atol=1e-8)
    data["sweeps"][1]["data_points"][0]["l_sensor"] += 2.
    errors = bootstrap_path_errors(data, plan)
    assert errors[1] > .1
    np.testing.assert_allclose([errors[0], errors[2]], np.zeros(2), atol=1e-8)


@pytest.mark.parametrize("stage", ["stretch", "pose"])
def test_numerically_unscorable_fit_continues_collection(rough_paths, tmp_path, monkeypatch, stage):
    data, plan = rough_paths
    if stage == "stretch":
        def overflow(*args, **kwargs):
            raise FloatingPointError("overflow during reconstruction")
        monkeypatch.setattr(PosePhysicalModel, "stretch_inputs", overflow)
    else:
        def singular(*args, **kwargs):
            raise np.linalg.LinAlgError("singular pose solve")
        monkeypatch.setattr(np.linalg, "solve", singular)
    score = bootstrap_path_errors(data, plan)
    assert score is None
    history = [fit(1, [.1] * 3), fit(2, [.1] * 3), fit(3, [.4] * 3), fit(4, score)]
    stop = StoppingPolicy(patience=8, stop_file=tmp_path / "stop").update(
        history, iteration=4, admissible=True, underconstrained=False, log_line=lambda _: None)
    assert stop.decision == "collect" and stop.checkpoint is None


def test_invalid_recorded_force_still_raises(rough_paths):
    data, plan = rough_paths
    data["sweeps"][0]["data_points"][0]["extra_sensor_ranges"] = [
        {"anchor": 2, "force_n": -1., "accepted": False}]
    with pytest.raises(ValueError, match="positive finite recorded force"):
        bootstrap_path_errors(data, plan)
