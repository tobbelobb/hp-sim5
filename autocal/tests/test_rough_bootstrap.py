import numpy as np
import pytest
import json
import hashlib
import subprocess

import autocal.rough_bootstrap as bootstrap
import autocal.autocal as ac
from autocal.active_learning import SweepConfig
from autocal.pose_planning import predict_sweep_positions, SWEEP_PRETENSION_SHARE

ANCHORS = np.array([[0., -1900., -280.], [1645.4, 950., -280.],
                    [-1645.4, 950., -280.], [0., 0., 1900.]])


def _sweep(cfg):
    positions = predict_sweep_positions(ANCHORS, cfg, 20, SWEEP_PRETENSION_SHARE)
    lengths = np.linalg.norm(ANCHORS[None] - positions[:, None], axis=2) - np.linalg.norm(ANCHORS, axis=1)
    return {"fixed_anchors": list(cfg.fixed_anchors), "fixed_lengths": list(cfg.fixed_deltas_mm),
            "drive_anchor": cfg.drive_anchor, "sensor_anchor": cfg.sensor_anchor,
            "data_points": [{"l_drive": row[cfg.drive_anchor], "l_sensor": row[cfg.sensor_anchor]} for row in lengths]}


def _dataset():
    return {"machine_type": "hangprinter_4", "num_anchors": 4, "dimensions": 3,
            "config": {"max_travel_mm": 390.0},
            "sweeps": [_sweep(SweepConfig((low, 3), (390., 0.), *[a for a in range(3) if a != low]))
                       for low in range(3)]}


def test_weak_bootstrap_is_rejected_despite_exact_residuals_and_improves_with_height(monkeypatch):
    monkeypatch.setattr(bootstrap, "build_anchor_initial_guess", lambda *a, **kw: ANCHORS * 1.05)
    dataset = _dataset()
    fit, check = bootstrap.assess_rough_geometry(dataset)
    assert check["rms_mm"] < 1e-6
    assert not check["ready"]
    assert check["max_anchor_std_mm"] > bootstrap.MAX_ROUGH_ANCHOR_STD_MM
    cfg = bootstrap.next_rough_sweep(dataset, fit)
    assert cfg.fixed_deltas_mm[cfg.fixed_anchors.index(3)] < 0.0
    dataset["sweeps"].append(_sweep(cfg))
    _, check = bootstrap.assess_rough_geometry(dataset)
    assert check["ready"]


@pytest.mark.parametrize("rival_rms_mm, ready", [(140.0, True), (0.01, False)])
def test_only_equally_good_restarts_count_as_rival_geometries(monkeypatch, rival_rms_mm, ready):
    # On some BLAS kernels one HP5 start ended at 143 mm RMS, 1331 mm from the 0.03 mm fit.
    monkeypatch.setattr(bootstrap, "build_anchor_initial_guess", lambda *a, **kw: ANCHORS * 1.05)
    dataset = _dataset()
    dataset["sweeps"].append(_sweep(SweepConfig((0, 3), (390., -390.), 1, 2)))
    fit = bootstrap.fit_pose_least_squares

    def second_start_lands_elsewhere(data, start, **options):
        result = fit(data, start, **options)
        if np.allclose(start, ANCHORS * 1.05 * 1.15):
            return {**result, "anchors": result["anchors"] * 1.5, "rms_mm": rival_rms_mm}
        return result

    monkeypatch.setattr(bootstrap, "fit_pose_least_squares", second_start_lands_elsewhere)
    assert bootstrap.assess_rough_geometry(dataset)[1]["ready"] is ready


def test_no_encoder_travel_cannot_silently_produce_a_force_profile():
    with pytest.raises(ValueError, match="raw encoder travel"):
        bootstrap.assess_rough_geometry(_dataset())


def test_repeating_one_sweep_does_not_hide_unobservable_geometry(monkeypatch):
    monkeypatch.setattr(bootstrap, "build_anchor_initial_guess", lambda *a, **kw: ANCHORS)
    dataset = _dataset()
    dataset["sweeps"] = [dataset["sweeps"][0]] * 6
    _, check = bootstrap.assess_rough_geometry(dataset)
    assert not check["ready"]


@pytest.mark.parametrize("failure", ["initial_collection", "refinement_collection", "rejected_geometry"])
def test_interrupted_or_rejected_bootstrap_cannot_bypass_checks_on_restart(tmp_path, monkeypatch, failure):
    path = tmp_path / "sweeps.json"
    dataset = _dataset()
    dataset["version"] = "2.0"
    for index, sweep in enumerate(dataset["sweeps"]):
        sweep["id"] = f"sweep_{index}"
    dataset["config"].update(m666_before_data_collection={"W": .081, "N": [2, 2, 2, 3], "Y": [500]*4},
                             force_tuning={"force_low_n": .02, "force_mid_n": .4, "force_max_n": 2.0})
    calls = []
    def collect(self, command):
        calls.append(command)
        if failure == "initial_collection" or len(calls) > 1:
            raise subprocess.CalledProcessError(1, command)
        ac._write_json(command[command.index("--output-file") + 1], dataset)
    monkeypatch.setattr(ac.BrowserCollector, "collect", collect)
    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", lambda *a: "M666 Q0 S20000")
    monkeypatch.setattr(ac, "assess_rough_geometry", lambda *a, **kw: ({"anchors": ANCHORS}, {"ready": failure != "rejected_geometry"}))
    monkeypatch.setattr(ac, "MAX_EXTRA_ROUGH_SWEEPS", 0)
    argv = ["--sim", "--machine-type", "hangprinter_4", "--dataset", str(path),
            "--collector-args", "--server", "http://127.0.0.1:12345"]
    assert ac.main(argv) == 2
    state = json.loads(path.with_suffix(".bootstrap_state.json").read_text())
    assert state["stage"] == "failed"
    count = len(calls)
    with pytest.raises(SystemExit) as error:
        ac.main(argv)
    assert error.value.code == 2
    assert len(calls) == count


@pytest.mark.parametrize("stage", ["collecting_rough", "checking_rough", "remeasuring", "failed"])
def test_pending_stage_is_refused_even_without_a_dataset(tmp_path, stage):
    path = tmp_path / "sweeps.json"
    bootstrap.write_bootstrap_state(path, stage)
    assert "Incomplete bootstrap" in bootstrap.bootstrap_state_error(path)


def test_complete_marker_requires_the_saved_dataset(tmp_path):
    path = tmp_path / "sweeps.json"
    path.with_suffix(".bootstrap_state.json").write_text('{"stage":"complete"}')
    assert "missing" in bootstrap.bootstrap_state_error(path)
    dataset = _dataset()
    dataset["version"] = "2.0"
    for index, sweep in enumerate(dataset["sweeps"]):
        sweep.update(id=f"sweep_{index}", metadata={"sensor_force_profile": True})
    path.write_text(json.dumps(dataset))
    bootstrap.write_bootstrap_state(path, "complete")
    assert bootstrap.bootstrap_state_error(path) is None
    # Additional adaptive sweeps preserve the authenticated bootstrap prefix.
    dataset["sweeps"].append({**dataset["sweeps"][0], "id": "extra"})
    path.write_text(json.dumps(dataset))
    assert bootstrap.bootstrap_state_error(path) is None
    dataset["sweeps"][0]["data_points"][0]["l_sensor"] += 1.
    path.write_text(json.dumps(dataset))
    assert "no longer matches" in bootstrap.bootstrap_state_error(path)


@pytest.mark.parametrize("changed", [None, "rough", "prefix"])
def test_legacy_marker_authenticates_both_original_recordings_before_migration(tmp_path, changed):
    path = tmp_path / "sweeps.json"
    rough = path.with_suffix(".rough_bootstrap.json")
    marker = path.with_suffix(".bootstrap_state.json")
    dataset = _dataset()
    dataset["version"] = "2.0"
    for index, sweep in enumerate(dataset["sweeps"]):
        sweep.update(id=f"sweep_{index}", metadata={"sensor_force_profile": True})
        sweep["data_points"][0]["force_observation"] = {"source": "simulator", "motors": []}
    path.write_text(json.dumps(dataset))
    rough.write_text(json.dumps(dataset))
    state = {
        "stage": "complete",
        "bootstrap_sweeps": len(dataset["sweeps"]),
        "prefix_sha256": bootstrap._prefix_hash(dataset["sweeps"]),
        "rough_sha256": hashlib.sha256(rough.read_bytes()).hexdigest(),
    }
    marker.write_text(json.dumps(state))
    if changed:
        dataset["sweeps"][0]["data_points"][0]["l_sensor"] += 1
        (rough if changed == "rough" else path).write_text(json.dumps(dataset))
        assert "no longer matches" in bootstrap.bootstrap_state_error(path, migrate_legacy=True)
        assert json.loads(marker.read_text()) == state
        assert bootstrap.bootstrap_state_error(path, research_replay=True) is None
        assert json.loads(marker.read_text()) == state
        if changed == "rough":
            with pytest.raises(ValueError, match="no longer matches"):
                bootstrap.recorded_validation_paths(path)
        return

    original = path.read_bytes(), rough.read_bytes()
    assert bootstrap.bootstrap_state_error(path, migrate_legacy=True) is None
    assert "prefix_observations_sha256" in json.loads(marker.read_text())
    assert "rough_observations_sha256" in json.loads(marker.read_text())
    assert "prefix_sha256" not in marker.read_text()
    assert "rough_sha256" not in marker.read_text()
    assert (path.read_bytes(), rough.read_bytes()) == original
    del dataset["sweeps"][0]["data_points"][0]["force_observation"]
    path.write_text(json.dumps(dataset))
    rough.write_text(json.dumps(dataset))
    assert bootstrap.bootstrap_state_error(path) is None


def test_corrupt_complete_dataset_is_rejected_before_headless_context_entry(tmp_path, monkeypatch):
    from autocal.headless_sim import HeadlessSimulation
    path = tmp_path / "sweeps.json"
    path.write_text("{")
    path.with_suffix(".bootstrap_state.json").write_text('{"stage":"complete"}')
    def forbidden(*args):
        raise AssertionError("Headless context must not start")
    monkeypatch.setattr(HeadlessSimulation, "__enter__", forbidden)
    with pytest.raises(SystemExit) as error:
        ac.main(["--headless-sim", "--machine-type", "hangprinter_3", "--dataset", str(path)])
    assert error.value.code == 2


@pytest.mark.parametrize('mixed', [False, True])
def test_legacy_profile_policy_is_refused_before_headless_context_entry(tmp_path, monkeypatch, mixed):
    from autocal.headless_sim import HeadlessSimulation
    path = tmp_path / "legacy.json"
    data = _dataset()
    data['version'] = '2.0'
    data['config']['m666_before_data_collection'] = {'U': [2,2,2,4]}
    for i, sweep in enumerate(data['sweeps']):
        sweep['id'] = f'sweep_{i:03d}'
        sweep['metadata'] = {'sensor_force_profile': True}
    if mixed:
        data['sweeps'][0]['metadata']['sensor_force_profile'] = False
    path.write_text(json.dumps(data))
    def forbidden(*args):
        raise AssertionError('Headless context must not start')
    monkeypatch.setattr(HeadlessSimulation, '__enter__', forbidden)
    with pytest.raises(SystemExit) as error:
        ac.main(['--headless-sim', '--machine-type', 'hangprinter_4', '--dataset', str(path)])
    assert error.value.code == 2


def test_legacy_force_aware_bootstrap_can_resume_but_new_bootstraps_require_profiles(tmp_path):
    path=tmp_path/'sweeps.json'
    dataset={'version':'2.0','machine_type':'hangprinter_5','num_anchors':5,'dimensions':3,
        'config':{'m666_before_data_collection':{'S':20000.,'N':[2,2,2,2,4],'U':[1]*5,'Y':[400]*5,'W':.081}},
        'sweeps':[{'id':'first','fixed_anchors':[0,4],'fixed_lengths':[0.,0.],'drive_anchor':1,'sensor_anchor':3,
        'metadata':{'sensor_force_profile':False},'data_points':[{'l_drive':0.,'l_sensor':0.,'sensor_force_n':2.,
        'extra_sensor_ranges':[{'anchor':2,'length_mm':0.,'force_n':2.,'accepted':True}]} for _ in range(5)]}]}
    path.write_text(json.dumps(dataset))
    with pytest.raises(ValueError, match="requires equal-strain"):
        bootstrap.write_bootstrap_state(path, 'complete')
    path.with_suffix('.bootstrap_state.json').write_text(json.dumps({
        'stage': 'complete', 'bootstrap_sweeps': 1,
        'prefix_sha256': bootstrap._prefix_hash(dataset['sweeps']),
    }))
    assert bootstrap.bootstrap_state_error(path) is None
    for point in dataset['sweeps'][0]['data_points']:point.pop('extra_sensor_ranges')
    path.write_text(json.dumps(dataset))
    assert bootstrap.bootstrap_state_error(path)


@pytest.mark.parametrize("reject", [None, "rough_extra_1", "equal_strain_4"])
def test_bootstrap_requires_each_planned_measurement(tmp_path, monkeypatch, reject):
    path = tmp_path / "sweeps.json"
    rough = _dataset()
    rough["version"] = "2.0"
    counts = []

    def collect(self, command):
        output = command[command.index("--output-file") + 1]
        measured = rough.copy()
        if "--sensor-force-profile" in command:
            counts.append(("profiled", int(command[command.index("--completed-sweeps") + 1])))
            measured["sweeps"] = [{**rough["sweeps"][0], "metadata": {"sensor_force_profile": True}}]
        elif "--fixed-targets" in command:
            counts.append(("rough", int(command[command.index("--completed-sweeps") + 1])))
            measured["sweeps"] = [rough["sweeps"][0].copy()]
        if reject and output.endswith(f".{reject}.json"):
            measured.update(sweeps=[], acquisition_rejections=[{"reason": "no coupled interval"}])
        for index, sweep in enumerate(measured["sweeps"]):
            sweep["id"] = str(index)
        ac._write_json(output, measured)

    def assess(dataset, **kwargs):
        return {"anchors": ANCHORS}, {"ready": len(dataset["sweeps"]) == 4}

    class BootstrapComplete(Exception):
        pass

    def write_state(dataset_path, stage, **details):
        bootstrap.write_bootstrap_state(dataset_path, stage, **details)
        if stage == "complete":
            raise BootstrapComplete

    monkeypatch.setattr(ac.BrowserCollector, "collect", collect)
    monkeypatch.setattr(ac, "assess_rough_geometry", assess)
    monkeypatch.setattr(ac, "next_rough_sweep", lambda *args, **kwargs: ac.dataset_sweep_configs(rough)[0])
    monkeypatch.setattr(ac, "write_sensor_force_profile", lambda *args: True)
    monkeypatch.setattr(ac, "write_bootstrap_state", write_state)
    argv = ["--sim", "--no-stretch-varpro", "--machine-type", rough["machine_type"], "--dataset", str(path)]
    if reject:
        assert ac.main(argv) == 2
        state = json.loads(path.with_suffix(".bootstrap_state.json").read_text())
        assert state["stage"] == "failed" and reject in state["reason"]
        assert bootstrap.bootstrap_state_error(path)
        return
    with pytest.raises(BootstrapComplete):
        ac.main(argv)
    assert counts == [("rough", 3), *(("profiled", i) for i in range(4))]
    assert len(json.loads(path.read_text())["sweeps"]) == 4


def test_only_bound_rough_paths_participate_in_replay(tmp_path):
    path = tmp_path / "sweeps.json"
    rough = path.with_suffix(".rough_bootstrap.json")
    rough_data = _dataset()
    rough_data["version"] = "2.0"
    for index, sweep in enumerate(rough_data["sweeps"]):
        sweep["id"] = str(index)
    rough.write_text(json.dumps(rough_data))
    assert bootstrap.recorded_validation_paths(path) == (None, 3)
    refined = _dataset()
    refined["version"] = "2.0"
    for index, sweep in enumerate(refined["sweeps"]):
        sweep.update(id=str(index), metadata={"sensor_force_profile": True})
    path.write_text(json.dumps(refined))
    bootstrap.write_bootstrap_state(path, "complete")
    assert bootstrap.recorded_validation_paths(path) == (None, 3)
    bootstrap.write_bootstrap_state(path, "complete", checked_rough_path=rough)
    assert bootstrap.recorded_validation_paths(path) == (json.loads(rough.read_text()), len(refined["sweeps"]))
    rough_data["sweeps"][0]["data_points"][0]["l_sensor"] += 1
    rough.write_text(json.dumps(rough_data))
    with pytest.raises(ValueError, match="no longer matches"):
        bootstrap.recorded_validation_paths(path)
