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
    plan, checks = solve(rough, profiles)
    if damaged == "late_bias":
        # Previously cycled between removing and restoring part of a path.
        assert not checks["accepted"] and "path prediction" in checks["failed_checks"]
        assert checks["rejected_points"] == []
        assert len(checks["point_errors_mm"]) == 72
    if damaged == "single_point":
        assert np.max(np.abs(plan["anchors"] - ANCHORS)) < .25
        assert checks["rejected_points"] == [64]
        assert checks["points"] == len(checks["point_errors_mm"]) == 72
    else:
        assert not checks["accepted"]


def test_repeated_paths_cannot_hide_a_lost_direction():
    rough, profiles = measurements()
    repeated = dict(rough, sweeps=[rough["sweeps"][0]] * 6 + [profiles["sweeps"][0]])
    with pytest.raises(RecoverableFitError):
        fit_closures(repeated, ANCHORS)


@pytest.mark.parametrize("buildup", [0., .08])
def test_profile_limits_upper_travel_in_physical_range_units(tmp_path, monkeypatch, buildup):
    from autocal.joint_travel import JointTravel
    from autocal import design

    rough, _ = measurements()
    rough["config"]["max_travel_mm"] = 700.
    rough["config"]["m666_before_data_collection"].update(Q=buildup, O=[1] * 4)
    travel = JointTravel.from_dataset(rough)
    considered = []
    predict = design.predict_sweep_positions

    def observe(anchors, cfg, *args):
        considered.append(cfg.fixed_deltas_mm[cfg.fixed_anchors.index(3)])
        return predict(anchors, cfg, *args)

    monkeypatch.setattr(design, "predict_sweep_positions", observe)
    planned = design_profile(rough, ANCHORS, tmp_path / "profile.json", 4)
    assert min(considered) == pytest.approx(-.50 * np.linalg.norm(ANCHORS[3]))
    assert travel.place(planned).fixed_deltas_mm[planned.fixed_anchors.index(3)] >= min(considered)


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


@pytest.mark.parametrize("targets", [(-500., -400.), (-450., 0.)])
def test_failed_coupling_prefers_room_for_sensor_rewind_without_banning_short_arcs(tmp_path, monkeypatch, targets):
    rough, _ = measurements()
    short = SweepConfig((0, 3), targets, 1, 2)
    wide = SweepConfig((0, 3), (360., 0.), 1, 2)
    candidates = [short, wide]
    monkeypatch.setattr("autocal.design.generate_candidate_sweeps", lambda **kwargs: candidates)
    profile = tmp_path / "forces.json"
    # The first arc has only 84 mm of travel. The second appears to have
    # 609 mm, but its middle half has only 300 mm for four 94 mm reserves.
    assert design_profile(rough, ANCHORS, profile, 4) == short
    rough["acquisition_rejections"] = [dict(
        fixed_anchors=[2, 3], fixed_lengths=[200., 0.], drive_anchor=0, sensor_anchor=1,
        evidence={"coupling_probes": [{"accepted": False, "reason": "hysteretic sensor return"}]},
    )]
    assert design_profile(rough, ANCHORS, profile, 4) == wide
    candidates.remove(wide)
    assert design_profile(rough, ANCHORS, profile, 4) == short


def test_planner_targets_worst_coordinate_when_only_precision_fails(tmp_path, monkeypatch):
    from autocal.stage_artifacts import read_stage_artifact

    rough, profiles = measurements()
    initial = dataset_sweep_configs(profiles)[:3]
    cli._write_json(tmp_path / "sweeps.rough_bootstrap.json", rough)
    events = []

    def design(dataset, anchors, profile, count, excluded, **options):
        if len(excluded) < len(initial):
            return initial[len(excluded)]
        return design_profile(dataset, anchors, profile, count, excluded, **options)

    def collect(cfg, tag, **kwargs):
        if cfg in initial:
            sweep = profiles["sweeps"][initial.index(cfg)]
        else:
            sweep = ideal_sweep(cfg, 8, profiled=True, min_share=.18)
        return dict(profiles, sweeps=[sweep])

    # The first three paths leave 0.344 mm uncertainty. Ranking only by
    # determinant gives 0.298 mm after four paths, above the requested limit.
    monkeypatch.setattr("autocal.design.design_profile", design)
    _, checks = collect_joint_paths(
        rough, ANCHORS, tmp_path / "sweeps.json", collect=collect, count=4, max_steps=4, precision_mm=.29,
        use_noise_mean=True, stop_file=tmp_path / "stop", log=events.append, announce=lambda _: None,
        stage_artifacts=tmp_path,
    )
    assert events[0]["checks"]["failed_checks"] == ["geometry uncertainty"]
    assert checks["accepted"] and checks["max_std_mm"] <= .29
    saved = read_stage_artifact(tmp_path / "joint_004.plan.json", expected_kind="joint_plan")
    assert saved["payload"]["planning_options"]["target_precision"] is True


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
        def fail(*args, **kwargs):
            raise RecoverableFitError("Joint anchor fit did not converge")
        monkeypatch.setattr("autocal.design.fit_closures", fail)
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
    from autocal.tools.autocal_benchmark import scoring_recording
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
    with pytest.raises(ValueError, match="Missing joint calibration state"):
        scoring_recording(path)
    stop.touch()
    with pytest.raises(ValueError, match="interrupted"):
        run()
    assert len(calls) == 1


@pytest.mark.parametrize("invalid", [["--no-equal-strain"], ["--matched-pairs"], ["--sweep-points", "2"],
                                      ["--max-steps", "2"], ["--delta-min", "15", "--delta-max", "10"],
                                      ["--base-radii", "29"], ["--buildup-factor", "0.01"],
                                      ["--collector-args", "--forceBaseRadii=29"],
                                      ["--collector-args", "--force-buildup-factor", "0.01"],
                                      ["--precision", "0"], ["--sweep-points", "4", "--collector-args", "--sweepPoints", "3"]])
def test_joint_mode_rejects_incompatible_acquisition(invalid, tmp_path, monkeypatch):
    monkeypatch.setattr(cli, "_run_full_auto", lambda *args: pytest.fail("unexpected collection"))
    with pytest.raises(SystemExit):
        cli.main(["--joint-sweeps", "--machine-type", "hangprinter_3", "--dataset", str(tmp_path / "a.json"), *invalid])

@pytest.mark.parametrize(("extra", "budget", "points"), [
    ([], 8, 4), (["--dense-sweeps"], 8, 10), (["--joint-sweeps", "--dense-sweeps"], 8, 10), (["--joint-sweeps"], 8, 4),
    (["--sweep-points", "3"], 8, 3),
    (["--collector-args", "--sweepPoints", "9"], 8, 9),
    (["--collector-args", "--sweep-points=7"], 8, 7),
    (["--joint-sweeps", "--max-steps", "12", "--sweep-points", "5"], 12, 5),
])
def test_density_does_not_change_joint_budget(tmp_path, monkeypatch, extra, budget, points):
    monkeypatch.setattr(cli, "_run_full_auto", lambda args, *_: (args.max_steps, args.sweep_points))
    args = ["--machine-type", "hangprinter_3", "--dataset", str(tmp_path / "new.json"), *extra]
    assert cli.main(args) == (budget, points)


@pytest.mark.parametrize("extra, points", [
    ([], "4"),
    (["--known-rope-ea"], "4"),
    (["--joint-sweeps"], "4"),
    (["--dense-sweeps"], "10"),
    (["--sweep-points", "7"], "7"),
])
def test_collection_always_runs_joint_strategy_with_requested_density(tmp_path, monkeypatch, extra, points):
    path = tmp_path / "new.json"
    server = "http://127.0.0.1:12345"

    def collect(self, command):
        assert "--joint-sweeps" in command
        assert cli._arg_value(command, "--sweepPoints") == points
        raise cli.subprocess.CalledProcessError(1, command)

    monkeypatch.setattr(cli.BrowserCollector, "collect", collect)
    assert cli.main(["--sim", "--machine-type", "hp3", "--dataset", str(path),
                     *extra, "--collector-args", "--server", server]) == 2
    assert path.with_suffix(".bootstrap_state.json").exists()
    assert "Sweep strategy: joint" in path.with_suffix(".full_auto.log").read_text()


def test_missing_force_scale_prevents_validation():
    rough, profiles = measurements()
    profiles["config"].pop("force_tuning")
    with pytest.raises(ValueError, match="force scale"):
        solve(rough, profiles)


def test_joint_buildup_needs_recorded_line_counts():
    rough, profiles = measurements()
    rough["config"]["m666_before_data_collection"]["Q"] = .01
    with pytest.raises(ValueError, match="positive R, U and O"):
        assess_rough_geometry(rough, joint=True)
    with pytest.raises(ValueError, match="positive R, U and O"):
        solve(rough, profiles)


def test_known_buildup_uses_firmware_curve_for_both_estimation_and_planning(tmp_path, monkeypatch, capsys):
    import json
    from autocal.joint_travel import JointTravel
    from autocal.spool_model import WinchSpoolModel
    from autocal.equal_strain import sensor_force_profiles, force_planning_parameters

    rough, profiles = measurements()
    config = rough["config"]
    config["m666_before_data_collection"].update(Q=.35, O=[1]*4)
    spool = WinchSpoolModel.from_firmware(base_radius=30., buildup_factor=.35,
                                         spool_to_motor_gearing_factor=1., mechanical_advantage=1., lines_per_spool=1.)
    scale = config["mm_per_degree"][0]
    for sweep in rough["sweeps"] + profiles["sweeps"]:
        sweep["fixed_lengths"] = [spool.linepos_mm_to_theta_deg(d) * scale for d in sweep["fixed_lengths"]]
        for point in sweep["data_points"]:
            angles = [spool.linepos_mm_to_theta_deg(a * scale) for a in point["raw_angles_deg"]]
            point.update(raw_angles_deg=angles, l_drive=angles[sweep["drive_anchor"]] * scale,
                         l_sensor=angles[sweep["sensor_anchor"]] * scale)
    fit, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    np.testing.assert_allclose(fit["anchors"], ANCHORS, atol=1e-4)
    plan, checks = solve(rough, profiles)
    assert checks["accepted"] and cli._m666_from_plan(plan) is None
    np.testing.assert_allclose(plan["anchors"], ANCHORS, atol=1e-4)
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    live_anchors = "M669 A9:2:3 B6:1:0 C0:5:0 D0:0:8"
    commands = []

    def send(self, server, command):
        nonlocal live_anchors
        commands.append(command)
        if command.startswith("M669 "):
            live_anchors = command
        return live_anchors if command == "M669" else ""

    monkeypatch.setattr(cli.RRFFirmwareProvider, "send_gcode", send)
    args = ["--machine-type", "hangprinter_3", "--dataset", str(path), "--collector-args",
            "--server", "http://127.0.0.1:12345"]
    assert cli.main(["--no-collect", *args]) == 0
    assert commands == ["M669", cli._m669_from_plan(plan), "M669", "M500"]
    assert "configured spool buildup" in capsys.readouterr().out

    # Older remeasurement files can also be replayed without applying.
    commands.clear()
    write_bootstrap_state(path, "complete", checked_rough_path=initial)
    assert cli.main(["--research-replay", *args]) == 0
    assert not commands
    assert "research replay is report-only" in capsys.readouterr().out

    profile = tmp_path / "forces.json"
    cfg = design_profile(rough, ANCHORS, profile, 3)
    params = force_planning_parameters(rough)
    params.pop("target_recorded")
    params.pop("extra_sensor_force_n")
    physical = sensor_force_profiles(ANCHORS, JointTravel.from_dataset(rough).place(cfg), **params)
    for row, expected in zip(json.loads(profile.read_text()), physical, strict=True):
        assert tuple(row["fixed_lengths"]) == cfg.fixed_deltas_mm
        np.testing.assert_allclose([spool.theta_deg_to_linepos_mm(x / scale) for x in row["drive_mm"]],
                                   expected["drive_mm"], atol=1e-8)
        np.testing.assert_allclose(row["force_n"], expected["force_n"])


@pytest.mark.parametrize("machine", ["slideprinter", "hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced"])
def test_all_supported_machines_use_joint_and_reject_retired_flags(tmp_path, monkeypatch, machine):
    monkeypatch.setattr(cli, "_run_full_auto", lambda args, *_: args.joint_sweeps)
    args = ["--machine-type", machine, "--dataset", str(tmp_path / "new.json")]
    assert cli.main(args) is True
    assert cli.main(args + ["--force-contrast", "--compliance-probe"]) is True
    assert cli.main(args + ["--write-sweep-config", str(tmp_path / "next.cfg")]) is True
    if machine == "hangprinter_5_pulley_reduced":
        assert cli.main(args + ["--matched-pairs"]) is True
    for extra in (["--solve-optimizer", "trf"], ["--no-pointwise-filtering"],
                  ["--find-radii", "global"], ["--find-buildup-factor"], ["--precision", "0"]):
        with pytest.raises(SystemExit):
            cli.main(args + extra)
    monkeypatch.setattr(cli, "_run_full_auto", lambda args, *_: args.sweep_points)
    assert cli.main(args) == 4
    assert cli.main(args + ["--sweep-points", "6"]) == 6


def test_replay_stage_and_benchmark_cover_both_files(tmp_path, monkeypatch):
    import json
    from autocal.tools import autocal_benchmark as benchmark, replay_stage
    from autocal.stage_artifacts import read_stage_artifact

    rough, profiles = measurements()
    for i, sweep in enumerate(rough["sweeps"] + profiles["sweeps"]):
        for j, point in enumerate(sweep["data_points"]):
            point.update(step_index=j, clock_time_ms=i * 1000 + j)
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    args = ["--machine-type", "hangprinter_3", "--dataset", str(path)]
    assert cli.main(args + ["--dense-sweeps", "--research-replay"]) == 0
    assert cli.main(args + ["--research-replay", "--stage-artifacts", str(tmp_path/"stages"),
                            "--report", "--residuals-csv", str(tmp_path/"residuals.csv")]) == 0
    assert len((tmp_path/"residuals.csv").read_text().splitlines()) == 73
    assert (tmp_path/"sweeps_report.png").is_file()
    data, options = benchmark.scoring_recording(path)
    assert len(data["sweeps"]) == 9
    assert benchmark.split_fit_difference_mm(data, ANCHORS, joint_options=options) < .001
    rows = [json.loads(row) for row in path.with_suffix(".full_auto_log.jsonl").read_text().splitlines()]
    assert benchmark._convergence_sim_s(data, rows, ANCHORS) == pytest.approx(8.007)
    rows[0]["checks"]["accepted"] = False
    assert benchmark._convergence_sim_s(data, rows, ANCHORS) is None

    path.unlink()
    initial.unlink()
    result = tmp_path / "result.json"
    assert replay_stage.main(["fit", str(tmp_path/"stages/joint_004.fit.json"), "--output", str(result)]) == 0
    replayed = read_stage_artifact(result, expected_kind="joint_result")["payload"]
    assert replayed["checks"]["accepted"]
    np.testing.assert_allclose(replayed["anchors"], ANCHORS, atol=1e-4)


def test_repeated_rejections_move_inside_measured_range_and_respect_planning_limits(tmp_path):
    rough, _ = measurements()
    rough["acquisition_rejections"] = [
        dict(fixed_anchors=[1, 3], fixed_lengths=[490., upper], drive_anchor=0, sensor_anchor=2)
        for upper in [-880., -680., -580.]
    ]
    assert _joint_grid(rough)[1][3][0] == -360.
    cfg = design_profile(rough, ANCHORS, tmp_path / "profile.json", 3, candidate_count=9,
                         delta_min=-310., delta_max=455., min_fixed_delta_spacing_mm=12.)
    assert all(-310. <= value <= 455. for value in cfg.fixed_deltas_mm)
    for axis, delta in zip(cfg.fixed_anchors, cfg.fixed_deltas_mm):
        for observed in dataset_sweep_configs(rough):
            if axis in observed.fixed_anchors:
                assert abs(delta - observed.fixed_deltas_mm[observed.fixed_anchors.index(axis)]) >= 12.


@pytest.mark.parametrize("kind", ["effective", "intrinsic", "known"])
def test_probe_refit_and_writes_agree_on_material_model(monkeypatch, kind):
    from autocal import design

    rough, profiles = measurements()
    profiles["sweeps"][0]["metadata"]["compliance_probes"] = [{"levels": [{}, {}]}]
    material = dict(source="compliance_probe", spring_k_multiplier=.95,
                    structural_compliance_mm_per_n=[0.] * 4, intrinsic_rope_stiffness_n=1.e13,
                    stiffness_provenance="joint_identified" if kind == "intrinsic" else "effective_unseparated",
                    export_m666_s=kind == "intrinsic", export_m666_1_c=kind != "effective")
    monkeypatch.setattr(design, "resolve_measured_stiffness", lambda *args, **kwargs: material)
    models = []

    def record(*args, **kwargs):
        models.append(kwargs["physical_model"])
        return fit_closures(*args, **kwargs)

    monkeypatch.setattr(design, "fit_closures", record)
    plan, checks = solve(rough, profiles)
    assert checks["accepted"] and len(models) == 2 and models[-1] is plan["physical_model"]
    assert models[0].winding_anchors == models[1].winding_anchors
    assert models[-1].spring_k_multiplier == (.95 if kind == "effective" else 1.)
    assert models[-1].rope_stiffness_n == (1.e13 if kind == "intrinsic" else None)
    assert bool(cli._m666_from_plan(plan)) == (kind == "intrinsic")
    assert bool(cli._m666_1_from_plan(plan)) == (kind != "effective")


def test_failed_joint_probe_refit_cannot_apply_geometry_material_or_friction(tmp_path, monkeypatch, capsys):
    from autocal import design

    rough, profiles = measurements()
    sweep = profiles["sweeps"][0]
    sweep["metadata"]["compliance_probes"] = [{"levels": [{}, {}]}]
    point = sweep["data_points"][0]
    point["approach_angles_deg"] = point["raw_angles_deg"][:]
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    monkeypatch.setattr(design, "resolve_measured_stiffness", lambda *args, **kwargs: dict(
        source="compliance_probe", intrinsic_rope_stiffness_n=50000.,
        structural_compliance_mm_per_n=[.08] * 4, stiffness_provenance="joint_identified",
        export_m666_s=True, export_m666_1_c=True,
    ))
    monkeypatch.setattr(design, "fit_sheave_friction_from_pairs", lambda *args, **kwargs: {"sheave_friction_n": .4})
    models = []

    def fail_correction(*args, **kwargs):
        model = kwargs["physical_model"]
        models.append(model)
        if model.stiffness_estimated:
            raise RecoverableFitError("failed corrective fit")
        return fit_closures(*args, **kwargs)

    monkeypatch.setattr(design, "fit_closures", fail_correction)
    monkeypatch.setattr(cli.RRFFirmwareProvider, "send_gcode", lambda *args: pytest.fail("unexpected write"))
    assert cli.main(["--machine-type", "hangprinter_3", "--dataset", str(path), "--no-collect",
                     "--collector-args", "--server", "http://127.0.0.1:12345"]) == 2
    assert "failed corrective fit" in capsys.readouterr().out
    baseline, correction = models
    assert correction.winding_anchors == baseline.winding_anchors
    assert correction.rope_stiffness_n == 50000.
    assert correction.structural_compliance_mm_per_n == (.08,) * 4
    assert correction.sheave_friction_n == .4


def test_one_encoder_epoch_and_bound_replay_options(tmp_path, monkeypatch):
    import json
    from autocal.tools.autocal_benchmark import scoring_recording

    rough, profiles = measurements()
    with pytest.raises(ValueError, match="initial spool history"):
        solve(dict(rough, spool_trace=[{"session_id": "original"}]), profiles)
    with pytest.raises(ValueError, match="changed mm_per_degree"):
        solve(rough, dict(profiles, config=dict(profiles["config"], mm_per_degree=[9.] * 4)))
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    options = dict(precision_mm=.6, use_noise_mean=False, compliance_estimator="continued", stiffness_provenance=None)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS, joint_options=options)
    monkeypatch.setattr(cli, "_run_full_auto", lambda args, *_: args)
    args = ["--machine-type", "hangprinter_3", "--dataset", str(path), "--research-replay"]
    saved = cli.main(args)
    assert saved.stable_step_mm == .6 and not saved.use_noise_mean and saved.compliance_estimator == "continued"
    override = cli.main(args + ["--precision", ".5", "--use-noise-mean"])
    assert override.stable_step_mm == .5 and override.use_noise_mean
    marker = path.with_suffix(".bootstrap_state.json")
    state = json.loads(marker.read_text())
    state["joint_options"]["stiffness_provenance"] = "intrinsic_known"
    marker.write_text(json.dumps(state))
    with pytest.raises(ValueError, match="no longer matches"):
        scoring_recording(path)
    with pytest.raises(SystemExit):
        cli.main(args)


def test_joint_planning_snapshot_replays_order_and_profile(tmp_path):
    import json
    from autocal.stage_artifacts import read_stage_artifact
    from autocal.tools.replay_stage import main

    rough, _ = measurements()
    path = tmp_path / "sweeps.json"
    calls = []

    def collect(cfg, tag, **kwargs):
        calls.append(cfg)
        assert kwargs["probe_anchors"] is ANCHORS
        return dict(rough, sweeps=[ideal_sweep(cfg, 6, profiled=True, count=6, min_share=.18)])

    with pytest.raises(ValueError, match="budget"):
        collect_joint_paths(rough, ANCHORS, path, collect=collect, count=3, max_steps=1, precision_mm=1.,
                            use_noise_mean=True, stop_file=tmp_path / "stop", log=lambda _: None, announce=lambda _: None,
                            stage_artifacts=tmp_path, probe_decision=lambda data, index: index == 1,
                            planning_options={"candidate_count": 5})
    result = tmp_path / "plan.json"
    assert main(["plan", str(tmp_path / "joint_001.plan.json"), "--output", str(result)]) == 0
    payload = read_stage_artifact(result, expected_kind="joint_plan_result")["payload"]
    assert payload["plan"] == calls[0]
    assert payload["force_profile"] == json.loads(path.with_suffix(".joint_force_1.json").read_text())

@pytest.mark.parametrize("paired", [True, False])
def test_pre_joint_profile_replay_uses_each_bound_path_once(tmp_path, paired):
    import json

    rough, profiles = measurements()
    path = tmp_path / "sweeps.json"
    if not paired:
        profiles["sweeps"] = rough["sweeps"] + profiles["sweeps"]
        for sweep in profiles["sweeps"]:
            sweep["metadata"]["sensor_force_profile"] = True
    cli._write_json(path, profiles)
    if paired:
        initial = path.with_suffix(".rough_bootstrap.json")
        cli._write_json(initial, rough)
        write_bootstrap_state(path, "complete", checked_rough_path=initial)
    original = path.read_bytes()
    assert cli.main(["--machine-type", "hangprinter_3", "--dataset", str(path), "--research-replay"]) == 0
    events = [json.loads(row) for row in path.with_suffix(".full_auto_log.jsonl").read_text().splitlines()]
    checks = next(event["checks"] for event in events if "checks" in event)
    assert checks["accepted"] and checks["points"] == 72
    assert path.read_bytes() == original


def test_remeasurement_replay_does_not_fall_back_after_failed_validation(tmp_path, monkeypatch, capsys):
    rough, profiles = measurements()
    sweep = profiles["sweeps"][-1]
    bias_sensor(sweep, sweep["data_points"])
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial)

    def unexpected(*args, **kwargs):
        pytest.fail("A failed joint validation must stop before any fallback or firmware write")

    monkeypatch.setattr(cli.RRFFirmwareProvider, "send_gcode", unexpected)
    assert cli.main(["--machine-type", "hangprinter_3", "--dataset", str(path),
                     "--no-collect", "--dense-sweeps", "--collector-args", "--server", "http://localhost:12345"]) == 2
    assert "No settings applied" in capsys.readouterr().out


SLIDEPRINTER_ANCHORS = np.array([[0., -1900.], [1645.45, 950.], [-1645.45, 950.]])


def _slideprinter_measurements():
    scale = np.pi / 6
    sweeps = []
    for delta in (250., -200., 450.):
        for fixed in range(3):
            drive, sensor = [i for i in range(3) if i != fixed]
            cfg = SweepConfig((fixed,), (delta,), drive, sensor)
            curve = predict_sweep_positions(SLIDEPRINTER_ANCHORS, cfg, 8, .2)
            assert len(curve) == 8
            rows = np.linalg.norm(SLIDEPRINTER_ANCHORS - curve[:, None], axis=2) - np.linalg.norm(SLIDEPRINTER_ANCHORS, axis=1)
            points = [dict(l_drive=row[drive], l_sensor=row[sensor], sensor_force_n=2.0,
                           raw_angles_deg=(row / scale).tolist()) for row in rows]
            sweeps.append(dict(
                id=f"sweep_{len(sweeps)}", fixed_anchors=[fixed], fixed_lengths=[delta],
                drive_anchor=drive, sensor_anchor=sensor, data_points=points,
                metadata={"sensor_force_profile": len(sweeps) >= 4},
            ))
    header = dict(version="2.0", machine_type="slideprinter", num_anchors=3, dimensions=2, config={
        "mm_per_degree": [scale] * 3, "max_travel_mm": 400.,
        "force_tuning": {"force_low_n": .01, "force_mid_n": .4, "force_max_n": 5.},
        "m666_before_data_collection": {"S": 1.e14, "U": [1] * 3, "Y": [0] * 3, "R": [30] * 3,
                                          "N": [1, 1, 1], "W": .006},
    })
    return dict(header, sweeps=sweeps[:4]), dict(header, sweeps=sweeps[4:])


def test_slideprinter_joint_closure_fit_plan_and_cli_replay(tmp_path, capsys):
    rough, profiles = _slideprinter_measurements()
    seed, report = assess_rough_geometry(rough, joint=True)
    assert report["ready"]
    np.testing.assert_allclose(seed["anchors"], SLIDEPRINTER_ANCHORS, atol=1e-4)

    # Plan next 2D equal-strain profile through design_profile / _joint_grid (no carrying anchors).
    planned = design_profile(rough, seed["anchors"], tmp_path / "slide_profile.json", 4)
    assert len(planned.fixed_anchors) == 1
    assert (tmp_path / "slide_profile.json").is_file()

    # Joint fit recovers exact 2D anchors and emits M669 A/B/C with z=0.00.
    plan, checks = joint_fit(rough, profiles, seed["anchors"], precision_mm=1., use_noise_mean=True,
                             log=lambda _: None, dataset_path="slideprinter_fixture")
    assert checks["accepted"] and checks["points"] == 72
    np.testing.assert_allclose(plan["anchors"], SLIDEPRINTER_ANCHORS, atol=1e-4)
    assert plan["physical_model"].stretch_inputs(rough, require_pose_evidence=False)["weight"] == 0.0
    m669 = cli._m669_from_plan(plan)
    assert m669.startswith("M669 A0.00:-1900.00:0.00 B1645.45:950.00:0.00 C-1645.45:950.00:0.00")

    # Exercise the default estimator through the replay CLI.
    path = tmp_path / "slideprinter.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    rc = cli.main(["--sim", "--machine-type", "slideprinter", "--dataset", str(path), "--no-collect"])
    assert rc == 0
    assert "M669 A0.00:-1900.00:0.00" in capsys.readouterr().out


@pytest.fixture
def hp3_replay(tmp_path):
    rough, profiles = measurements()
    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    cli._write_json(path, profiles)
    cli._write_json(initial, rough)
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    return path


def test_replay_machine_mismatch(hp3_replay, monkeypatch, capsys):
    monkeypatch.setattr(cli.RRFFirmwareProvider, "send_gcode", lambda *args: pytest.fail("unexpected firmware access"))
    args = ["--machine-type", "hp5", "--dataset", str(hp3_replay)]
    assert cli.main(["--no-collect", *args]) == 2
    output = capsys.readouterr().out
    assert "hangprinter_3" in output and "hangprinter_5" in output and "does not match" in output
    assert cli.main(["--research-replay", *args]) == 0
    assert "Using 'hangprinter_3'" in capsys.readouterr().out


@pytest.mark.parametrize("machine,warning,headless", [
    (["--machine-type", "hp3"], True, False),
    ([], False, False),
    (["--machine-type", "v3"], True, True),
])
def test_replay_save_notice(hp3_replay, monkeypatch, capsys, machine, warning, headless):
    import json

    anchors = "M669 A9:2:3 B6:1:0 C0:5:0 D0:0:8"

    def send(self, server, command):
        nonlocal anchors
        if command.startswith("M669 "):
            anchors = command
        if command == "M500" and warning:
            return "M500: No M501 command was executed in config.g\nok"
        return anchors if command == "M669" else ""

    monkeypatch.setattr(cli.RRFFirmwareProvider, "send_gcode", send)
    args = ["--headless-sim"] if headless else []
    assert cli.main([*args, *machine, "--no-collect", "--dataset", str(hp3_replay),
                     "--collector-args", "--server", "http://localhost:12345"]) == 0
    output = capsys.readouterr().out
    assert ("M501" in output) == (warning and not headless)
    if warning and not headless:
        assert "config-override.g" in output and anchors in output.split("M501")[-1]
    events = [json.loads(row) for row in hp3_replay.with_suffix(".full_auto_log.jsonl").read_text().splitlines()]
    saved = next(event for event in events if event["event"] == "firmware_save")
    assert saved["saved_parameters_permanent"] and saved["m501_missing"] is warning


def test_seed_uses_recorded_scale_and_joint_buildup_even_with_conflicting_metadata():
    from autocal.anchor_seed import build_anchor_initial_guess
    from autocal.joint_travel import JointTravel

    data, _ = measurements()
    config = data["config"]
    config.update(mm_per_degree=[.25, -.5, .15, .2], m666_adjusted_by_data_collector={"R": 80.},
                  m666={"R": 100.}, m666_after={"R": 1.}, m666_before={"R": 10.})
    config["m666_before_data_collection"].update(Q=.35, O=1.)
    data["sweeps"] = [dict(data_points=[dict(raw_angles_deg=[-100., 500., 0., 1.])])]
    seed = build_anchor_initial_guess(data)
    expected = JointTravel.from_dataset(data).payout(-250., 1)
    np.testing.assert_allclose(np.linalg.norm(seed, axis=1), -expected)
    del config["mm_per_degree"]
    assert build_anchor_initial_guess(data) is None
