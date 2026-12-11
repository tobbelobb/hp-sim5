import numpy as np
import pytest

from autocal.bootstrap_validation import corroborated_checkpoint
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
