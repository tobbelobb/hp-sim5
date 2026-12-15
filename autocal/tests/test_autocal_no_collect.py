"""No-collect, bootstrap interrupt, stop-file, and sweep-config invariants for joint autocal."""
import json

import numpy as np
import pytest

import autocal.autocal as ac
from autocal import headless_sim
from autocal.rough_bootstrap import JOINT_SWEEPS, write_bootstrap_state
from autocal.sweep_types import DataPoint, MachineConfig, MachineType, Sweep


def _valid_sweep(idx: int) -> dict:
    return {
        "id": f"sweep_{idx:03d}",
        "fixed_anchors": [0],
        "fixed_lengths": [10.0],
        "drive_anchor": 1,
        "sensor_anchor": 2,
        "metadata": {"sensor_force_profile": True},
        "data_points": [{"l_drive": 1.0, "l_sensor": 2.0}],
    }


def _write_dataset(path, *, sweeps: int) -> None:
    payload = {
        "version": "1.0",
        "machine_type": "slideprinter",
        "num_anchors": 3,
        "dimensions": 2,
        "sweeps": [_valid_sweep(i) for i in range(1, sweeps + 1)],
        "spool_trace": [],
    }
    ac._write_json(path, payload)


def _write_joint_dataset(path, *, sweeps: int) -> None:
    _write_dataset(path, sweeps=sweeps)
    rough = path.with_suffix(".rough_bootstrap.json")
    _write_dataset(rough, sweeps=sweeps)
    write_bootstrap_state(path, "complete", checked_rough_path=rough, strategy=JOINT_SWEEPS)


def test_build_semi_auto_parser_accepts_no_collect():
    parser = ac.build_semi_auto_parser()
    args = parser.parse_args(["--machine-type", "slideprinter", "--no-collect"])
    assert args.no_collect is True


def test_no_collect_sim_without_explicit_server_skips_firmware_writes(tmp_path, monkeypatch):
    dataset = tmp_path / "sweeps.json"
    _write_joint_dataset(dataset, sweeps=3)
    sent = []

    monkeypatch.setattr(ac, "assess_rough_geometry", lambda *_a, **_kw: ({"anchors": np.zeros((3, 2))}, {"ready": True}))
    monkeypatch.setattr(ac, "joint_fit", lambda rough, profiles, seed, **_kw: (
        {"anchors": np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]), "machine_type": "slideprinter", "dataset": profiles},
        {"accepted": True, "failed_checks": [], "max_shift_mm": 0.1,
         "effective_extension_scale": 1.0, "one_percent_scale_mm": 10.0},
    ))
    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", lambda self, srv, cmd: sent.append(cmd) or "")

    rc = ac.full_auto_loop(work_dataset=dataset, machine_type="slideprinter", sim=True, no_collect=True)
    assert rc == 0
    assert sent == []


def test_joint_replay_and_refused_append_preserve_original_recordings(tmp_path, monkeypatch, capsys):
    from autocal.equal_strain import PROFILE_STRAIN_MODEL
    from autocal.tests.test_joint_sweeps import measurements

    path = tmp_path / "sweeps.json"
    initial = path.with_suffix(".rough_bootstrap.json")
    rough, profiles = measurements()
    for sweep in profiles["sweeps"]:
        sweep["metadata"]["sensor_force_profile_model"] = PROFILE_STRAIN_MODEL
    originals = {}
    for file, recording in ((path, profiles), (initial, rough)):
        recording["spool_trace"] = []
        recording["sweeps"][0]["data_points"][0]["force_observation"] = {"source": "simulator"}
        originals[file] = json.dumps(recording, indent=4).encode()
        file.write_bytes(originals[file])
    write_bootstrap_state(path, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
    marker = path.with_suffix(".bootstrap_state.json")
    originals[marker] = marker.read_bytes()

    joint_fit = ac.joint_fit

    def check_replay(rough, profiles, seed, **kwargs):
        for recording in (rough, profiles):
            assert "force_observation" not in recording["sweeps"][0]["data_points"][0]
        return joint_fit(rough, profiles, seed, **kwargs)

    def unexpected(*args, **kwargs):
        pytest.fail("unexpected collection or firmware write")

    monkeypatch.setattr(ac, "joint_fit", check_replay)
    monkeypatch.setattr(ac.BrowserCollector, "collect", unexpected)
    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", unexpected)
    monkeypatch.setattr(headless_sim, "HeadlessSimulation", unexpected)
    args = ["--machine-type", "hangprinter_3", "--dataset", str(path)]
    assert ac.main(["--research-replay", *args]) == 0
    with pytest.raises(SystemExit) as error:
        ac.main(["--headless-sim", *args])
    assert error.value.code == 2
    output = capsys.readouterr()
    assert "research replay is report-only" in output.out
    assert "needs a fresh dataset path" in output.err
    for file, original in originals.items():
        assert file.read_bytes() == original


def test_stop_file_aborts_without_applying_firmware(tmp_path, monkeypatch, capsys):
    dataset = tmp_path / "sweeps.json"
    _write_joint_dataset(dataset, sweeps=3)
    sent = []

    def fake_joint_fit(rough, profiles, seed, **_kw):
        ac._full_auto_stop_path(dataset).touch()
        return (
            {"anchors": np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]]), "machine_type": "slideprinter", "dataset": profiles},
            {"accepted": True, "failed_checks": [], "max_shift_mm": 0.1,
             "effective_extension_scale": 1.0, "one_percent_scale_mm": 10.0},
        )

    monkeypatch.setattr(ac, "assess_rough_geometry", lambda *_a, **_kw: ({"anchors": np.zeros((3, 2))}, {"ready": True}))
    monkeypatch.setattr(ac, "joint_fit", fake_joint_fit)
    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", lambda self, srv, cmd: sent.append(cmd) or "")

    code = ac.main([
        "--sim", "--no-collect", "--machine-type", "slideprinter", "--dataset", str(dataset),
        "--collector-args", "--server", "http://127.0.0.1:12345",
    ])
    assert code == 2
    assert sent == []
    assert "No settings applied" in capsys.readouterr().out


def test_full_auto_loop_closes_collection_and_firmware_on_bootstrap_interrupt(tmp_path, monkeypatch):
    dataset = tmp_path / "missing_dataset.json"
    fake_proc = object()
    stopped = []

    def interrupting_run(*_args, **_kwargs):
        raise KeyboardInterrupt

    def close_collector(self, *, force=False):
        if "collector" not in stopped:
            stopped.append("collector")

    monkeypatch.setattr(ac.RRFFirmwareProvider, "start_simulator", lambda *args, **kwargs: fake_proc)
    monkeypatch.setattr(ac.RRFFirmwareProvider, "wait_for_ready", lambda *args, **kwargs: None)
    monkeypatch.setattr(ac.BrowserCollector, "collect", interrupting_run)
    monkeypatch.setattr(ac.BrowserCollector, "close", close_collector)
    monkeypatch.setattr(ac, "_stop_process", lambda proc: stopped.append(proc))

    result = ac.full_auto_loop(work_dataset=dataset, machine_type="slideprinter", sim=True, no_collect=False)
    assert result == 130
    assert stopped == ["collector", fake_proc]


def test_write_bootstrap_sweep_config_uses_machine_specific_constraints(tmp_path):
    cfg_path = tmp_path / "hangprinter_4.bootstrap_cfg.txt"
    written = ac._write_bootstrap_sweep_config(cfg_path, machine_type="hangprinter_4")
    config = MachineConfig.from_type(MachineType.HANGPRINTER_4)
    lines = [line for line in cfg_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    assert written == 3 and len(lines) == 3
    for idx, line in enumerate(lines, start=1):
        fixed_token, drive_token, sensor_token = line.split()
        fixed_anchors = [int(value) for value in fixed_token.strip("[]").split(",") if value]
        assert 3 in fixed_anchors
        assert int(drive_token) != 3 and int(sensor_token) != 3
        sweep = Sweep(
            id=f"sweep_{idx:03d}", fixed_anchors=fixed_anchors, fixed_lengths=[10.0] * len(fixed_anchors),
            drive_anchor=int(drive_token), sensor_anchor=int(sensor_token),
            data_points=[DataPoint(0.0, 0.0) for _ in range(5)],
        )
        assert sweep.validate(config) == []


def test_no_collect_does_not_bootstrap_if_the_dataset_disappears_after_the_early_check(tmp_path, monkeypatch):
    dataset = tmp_path / "vanishing_dataset.json"
    _write_dataset(dataset, sweeps=5)

    def move_dataset_away(_path, **_kwargs):
        dataset.unlink()
        return None

    def collection_started(*_args, **_kwargs):
        raise AssertionError("bootstrap collection started with --no-collect")

    monkeypatch.setattr(ac, "bootstrap_state_error", move_dataset_away)
    monkeypatch.setattr(ac.subprocess, "Popen", collection_started)
    monkeypatch.setattr(ac.subprocess, "run", collection_started)

    rc = ac.full_auto_loop(work_dataset=dataset, machine_type="slideprinter", sim=False, no_collect=True)
    assert rc == 2
    assert not dataset.exists()
