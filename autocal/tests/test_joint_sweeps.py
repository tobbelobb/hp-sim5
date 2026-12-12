"""End-to-end checks with ideal cables and deliberately inconsistent sensor readings."""
import numpy as np
import pytest

from autocal import autocal as cli
from autocal.active_learning import SweepConfig, dataset_sweep_configs
from autocal.closure_fit import RecoverableFitError, fit_closures
from autocal.design import _joint_grid, collect_joint_paths, design_profile, joint_fit
from autocal.pose_planning import predict_sweep_positions
from autocal.rough_bootstrap import JOINT_SWEEPS, assess_rough_geometry, bootstrap_state_error, write_bootstrap_state


ANCHORS = np.array([[0., -1940., -290.], [1690., 870., -260.],
                    [-1590., 1040., -310.], [0., 0., 2020.]])


def ideal_sweep(cfg, index, *, profiled, count=8, min_share=.2):
    """Exact arc intersections on an asymmetric machine in the rigid limit."""
    curve = predict_sweep_positions(ANCHORS, cfg, count, min_share)
    assert len(curve) == count
    rows = np.linalg.norm(ANCHORS - curve[:, None], axis=2) - np.linalg.norm(ANCHORS, axis=1)
    points = [dict(l_drive=row[cfg.drive_anchor], l_sensor=row[cfg.sensor_anchor], sensor_force_n=2.0,
                   raw_angles_deg=(row / (np.pi / 6)).tolist()) for row in rows]
    return dict(id=f"sweep_{index}", fixed_anchors=list(cfg.fixed_anchors), fixed_lengths=list(cfg.fixed_deltas_mm),
                drive_anchor=cfg.drive_anchor, sensor_anchor=cfg.sensor_anchor, data_points=points,
                metadata={"sensor_force_profile": profiled})


def measurements():
    sweeps = []
    scale = np.pi / 6
    for target, z in [(415., 0.), (490., -480.), (565., -875.)]:
        for low in range(3):
            drive, sensor = [i for i in range(3) if i != low]
            cfg = SweepConfig((low, 3), (target, z), drive, sensor)
            sweeps.append(ideal_sweep(cfg, len(sweeps), profiled=len(sweeps) >= 5))
    header = dict(version="2.0", machine_type="hangprinter_3", num_anchors=4, dimensions=3, config={
        "mm_per_degree": [scale] * 4, "max_travel_mm": 420.,
        "force_tuning": {"force_low_n": .01, "force_mid_n": .4, "force_max_n": 5.},
        "m666_before_data_collection": {"S": 1.e14, "U": [1] * 4, "Y": [0] * 4, "R": [30] * 4,
                                          "N": [2, 2, 2, 3], "W": .08},
    })
    return dict(header, sweeps=sweeps[:5]), dict(header, sweeps=sweeps[5:])


def solve(rough, profiles):
    return joint_fit(rough, profiles, ANCHORS * 1.01, precision_mm=1., use_noise_mean=True, log=lambda _: None, dataset_path="fixture")


def bias_sensor(sweep, points):
    for point in points:
        point["l_sensor"] += 1.5
        point["raw_angles_deg"][sweep["sensor_anchor"]] += 1.5 / (np.pi / 6)


def test_one_epoch_geometry_and_no_material_export():
    rough, profiles = measurements()
    seed, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    np.testing.assert_allclose(seed["anchors"], ANCHORS, atol=1e-4)
    plan, checks = solve(rough, profiles)
    assert checks["accepted"] and checks["points"] == 72
    np.testing.assert_allclose(plan["anchors"], ANCHORS, atol=1e-4)
    assert checks["max_shift_mm"] < 1e-4
    assert checks["one_percent_scale_mm"] == pytest.approx(20.2)
    assert cli._m669_from_plan(plan).startswith("M669 ")
    assert cli._m666_from_plan(plan) is None
    assert cli._m666_1_from_plan(plan) is None


@pytest.mark.parametrize("damaged", ["last_path", "late_bias", "single_point"])
def test_corrupt_ranges_cannot_silently_move_solution(damaged):
    rough, profiles = measurements()
    for sweep in profiles["sweeps"][-(2 if damaged == "late_bias" else 1):]:
        points = sweep["data_points"]
        bias_sensor(sweep, points[:1] if damaged == "single_point" else points)
    if damaged == "late_bias":
        with pytest.raises(RecoverableFitError, match="did not converge"):
            solve(rough, profiles)
        return
    plan, checks = solve(rough, profiles)
    if damaged == "single_point":
        assert np.max(np.abs(plan["anchors"] - ANCHORS)) < .25
    else:
        assert not checks["accepted"]


def test_repeated_paths_cannot_hide_a_lost_direction():
    rough, profiles = measurements()
    repeated = dict(rough, sweeps=[rough["sweeps"][0]] * 6 + [profiles["sweeps"][0]])
    with pytest.raises(RecoverableFitError):
        fit_closures(repeated, ANCHORS)


def test_rejected_upper_excursion_brackets_other_lower_line_choices(tmp_path):
    rough, _ = measurements()
    full_grid = _joint_grid(rough)
    failure = dict(fixed_anchors=[3, 0], fixed_lengths=[-300., 490.])
    rough["acquisition_rejections"] = [failure]
    assert _joint_grid(rough) == full_grid  # already measured beyond this height
    failure["fixed_lengths"][0] = -880.
    deltas, bounds = _joint_grid(rough)
    assert bounds[3][0] == -680. and -680. in deltas  # halfway from -480
    planned = design_profile(rough, ANCHORS, tmp_path / "profile.json", 3)
    assert planned.fixed_deltas_mm[planned.fixed_anchors.index(3)] >= -680.
    rough["acquisition_rejections"].append(dict(fixed_anchors=[1, 3], fixed_lengths=[490., -680.]))
    assert _joint_grid(rough)[1][3][0] == -580.


def test_joint_acquisition_recovers_when_one_path_carries_a_direction(tmp_path, monkeypatch):
    rough, _ = measurements()
    # Omit the fourth rough path and only nine distinct poses remain for
    # ten geometry and home-offset coordinates, even after three repeats.
    rough["sweeps"] = rough["sweeps"][:4]
    for sweep in rough["sweeps"][:3]:
        sweep["data_points"] = sweep["data_points"][::3]
    seed, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    path = tmp_path / "sweeps.json"
    cli._write_json(path.with_suffix(".rough_bootstrap.json"), rough)
    repeats = dataset_sweep_configs(rough)[:3]
    events = []

    def design(dataset, anchors, profile, count, excluded):
        if len(excluded) < len(repeats):
            return repeats[len(excluded)]
        assert excluded == repeats and len(dataset["sweeps"]) == 7
        return design_profile(dataset, anchors, profile, count, excluded)

    def collect(cfg, tag, **kwargs):
        if cfg in repeats:
            sweep = dict(rough["sweeps"][repeats.index(cfg)], metadata={"sensor_force_profile": True})
        else:
            sweep = ideal_sweep(cfg, 7, profiled=True, count=6, min_share=.18)
        return dict(rough, sweeps=[sweep])

    monkeypatch.setattr("autocal.design.design_profile", design)
    plan, checks = collect_joint_paths(
        rough, seed["anchors"], path, collect=collect, count=3, max_steps=4, precision_mm=1.,
        use_noise_mean=True, stop_file=tmp_path / "stop", log=events.append, announce=lambda _: None,
    )
    assert [event["event"] for event in events] == ["joint_fit_deferred", "joint_fit"]
    assert events[0]["attempt"] == 3 and "single measurement path" in events[0]["reason"]
    assert checks["accepted"] and checks["profiled_paths"] == 4 and checks["points"] == 32
    np.testing.assert_allclose(plan["anchors"], ANCHORS, atol=1e-4)
    assert bootstrap_state_error(path) is None


@pytest.mark.parametrize(("fault", "error", "attempts"), [
    ("nonconvergence", "budget exhausted", 4),
    ("force", "force scale", 3),
    ("history", "without spool_trace", 3),
])
def test_joint_fit_retries_only_estimation_failures(tmp_path, monkeypatch, fault, error, attempts):
    rough, profiles = measurements()
    if fault == "nonconvergence":
        for sweep in profiles["sweeps"][2:]:
            bias_sensor(sweep, sweep["data_points"])
    elif fault == "force":
        profiles["config"]["force_tuning"].pop("force_mid_n")
    elif fault == "history":
        profiles["config"]["m666_before_data_collection"]["V"] = 1

    path = tmp_path / "sweeps.json"
    events, calls = [], []
    configs = iter(dataset_sweep_configs(profiles))
    monkeypatch.setattr("autocal.design.design_profile", lambda *args: next(configs))

    def collect(cfg, tag, **kwargs):
        sweep = profiles["sweeps"][len(calls)]
        calls.append(cfg)
        return dict(profiles, sweeps=[sweep])

    with pytest.raises(ValueError, match=error):
        collect_joint_paths(rough, ANCHORS * 1.01, path, collect=collect, count=3, max_steps=4, precision_mm=1.,
                            use_noise_mean=True, stop_file=tmp_path / "stop", log=events.append, announce=lambda _: None)
    assert len(calls) == attempts
    assert "Incomplete" in bootstrap_state_error(path)
    if fault == "nonconvergence":
        assert [event["attempt"] for event in events] == [3, 4]
        assert all("did not converge" in event["reason"] for event in events)
    else:
        assert not events


def test_completed_joint_replay_is_paired_and_cannot_append(tmp_path, capsys):
    rough, profiles = measurements()
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    args = ["--machine-type", "hangprinter_3", "--dataset", str(path), "--research-replay"]
    assert cli.main(args) == 0
    assert "Effective extension scale" in capsys.readouterr().out
    profiles["sweeps"].append(dict(profiles["sweeps"][0], id="extra"))
    cli._write_json(path, profiles)
    assert "measurement history" in bootstrap_state_error(path)
    with pytest.raises(SystemExit):
        cli.main(args)


def test_joint_budget_and_stop_do_not_mark_a_recording_complete(tmp_path, monkeypatch):
    rough, profiles = measurements()
    path = tmp_path / "sweeps.json"
    stop = tmp_path / "stop"
    calls = []

    def collect(*args, **kwargs):
        calls.append(kwargs)
        return dict(profiles, sweeps=profiles["sweeps"][:1])

    monkeypatch.setattr("autocal.design.design_profile", lambda *args: object())
    def run():
        collect_joint_paths(rough, ANCHORS, path, collect=collect, count=3, max_steps=1, precision_mm=1.,
                            use_noise_mean=True, stop_file=stop, log=lambda _: None, announce=lambda _: None)

    with pytest.raises(ValueError, match="budget"):
        run()
    assert len(calls) == 1
    assert "Incomplete" in bootstrap_state_error(path)
    path.with_suffix(".bootstrap_state.json").unlink()
    assert "Missing joint calibration state" in bootstrap_state_error(path)
    stop.touch()
    with pytest.raises(ValueError, match="interrupted"):
        run()
    assert len(calls) == 1


@pytest.mark.parametrize("invalid", [["--no-equal-strain"], ["--matched-pairs"], ["--sweep-points", "2"],
                                      ["--base-radii", "29"], ["--buildup-factor", "0.01"],
                                      ["--collector-args", "--forceBaseRadii=29"],
                                      ["--collector-args", "--force-buildup-factor", "0.01"],
                                      ["--stable-step-mm", "0"], ["--collector-args", "--sweepPoints", "3"]])
def test_joint_mode_rejects_incompatible_acquisition(invalid, tmp_path, monkeypatch):
    monkeypatch.setattr(cli, "_run_full_auto", lambda *args: pytest.fail("unexpected collection"))
    with pytest.raises(SystemExit):
        cli.main(["--joint-sweeps", "--machine-type", "hangprinter_3", "--dataset", str(tmp_path / "a.json"), *invalid])

@pytest.mark.parametrize(("extra", "budget", "points"), [
    ([], 20, None), (["--joint-sweeps"], 8, 3),
    (["--joint-sweeps", "--max-steps", "12", "--sweep-points", "5"], 12, 5),
])
def test_budget_and_density_are_strategy_specific(tmp_path, monkeypatch, extra, budget, points):
    monkeypatch.setattr(cli, "_run_full_auto", lambda args, *_: (args.max_steps, args.sweep_points))
    args = ["--machine-type", "hangprinter_3", "--dataset", str(tmp_path / "new.json"), *extra]
    assert cli.main(args) == (budget, points)


def test_missing_force_scale_prevents_validation():
    rough, profiles = measurements()
    profiles["config"].pop("force_tuning")
    with pytest.raises(ValueError, match="force scale"):
        solve(rough, profiles)


def test_joint_constant_scale_required_in_bootstrap_and_replay():
    rough, profiles = measurements()
    rough["config"]["m666_before_data_collection"]["Q"] = .01
    with pytest.raises(ValueError, match="zero spool buildup"):
        assess_rough_geometry(rough, joint=True)
    with pytest.raises(ValueError, match="zero spool buildup"):
        solve(rough, profiles)
