"""End-to-end checks with ideal cables and deliberately inconsistent sensor readings."""
import numpy as np
import pytest

from autocal import autocal as cli
from autocal.active_learning import SweepConfig
from autocal.closure_fit import fit_closures
from autocal.design import collect_joint_paths, joint_fit
from autocal.pose_planning import predict_sweep_positions
from autocal.rough_bootstrap import JOINT_SWEEPS, assess_rough_geometry, bootstrap_state_error, write_bootstrap_state


ANCHORS = np.array([[0., -1940., -290.], [1690., 870., -260.],
                    [-1590., 1040., -310.], [0., 0., 2020.]])


def measurements():
    """Exact arc intersections on an asymmetric machine in the rigid limit."""
    sweeps = []
    scale = np.pi / 6
    for target, z in [(415., 0.), (490., -480.), (565., -875.)]:
        for low in range(3):
            drive, sensor = [i for i in range(3) if i != low]
            cfg = SweepConfig((low, 3), (target, z), drive, sensor)
            curve = predict_sweep_positions(ANCHORS, cfg, 8, .2)
            assert len(curve) == 8
            rows = np.linalg.norm(ANCHORS - curve[:, None], axis=2) - np.linalg.norm(ANCHORS, axis=1)
            points = [dict(l_drive=row[drive], l_sensor=row[sensor], sensor_force_n=2.0,
                           raw_angles_deg=(row / scale).tolist()) for row in rows]
            sweeps.append(dict(id=f"sweep_{len(sweeps)}", fixed_anchors=[low, 3], fixed_lengths=[target, z],
                               drive_anchor=drive, sensor_anchor=sensor, data_points=points,
                               metadata={"sensor_force_profile": len(sweeps) >= 5}))
    header = dict(version="2.0", machine_type="hangprinter_3", num_anchors=4, dimensions=3, config={
        "mm_per_degree": [scale] * 4, "max_travel_mm": 420.,
        "force_tuning": {"force_low_n": .01, "force_mid_n": .4, "force_max_n": 5.},
        "m666_before_data_collection": {"S": 1.e14, "U": [1] * 4, "Y": [0] * 4, "R": [30] * 4,
                                          "N": [2, 2, 2, 3], "W": .08},
    })
    return dict(header, sweeps=sweeps[:5]), dict(header, sweeps=sweeps[5:])


def solve(rough, profiles):
    return joint_fit(rough, profiles, ANCHORS * 1.01, precision_mm=1., use_noise_mean=True, log=lambda _: None, dataset_path="fixture")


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
        for point in (points[:1] if damaged == "single_point" else points):
            point["l_sensor"] += 1.5
            point["raw_angles_deg"][sweep["sensor_anchor"]] += 1.5 / (np.pi / 6)
    if damaged == "late_bias":
        with pytest.raises(ValueError, match="did not converge"):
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
    with pytest.raises((ValueError, np.linalg.LinAlgError)):
        fit_closures(repeated, ANCHORS)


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
