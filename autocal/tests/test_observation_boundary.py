"""The production CLI sees hardware observations, even when replaying an instrumented archive."""
import ast
import copy
import json
import lzma
from pathlib import Path

import numpy as np

import autocal.autocal as ac
from autocal.observations import hardware_observations
from autocal.rough_bootstrap import bootstrap_state_error, recorded_validation_paths, write_bootstrap_state
from autocal.tools.benchmark_history import python_imports


ROOT = Path(__file__).resolve().parents[2]
ARCHIVE = (ROOT /
           "research/output/session-2026-12-11-autocal-path-validation/evidence/hp3-2f337256.json.xz")


def _archive():
    with lzma.open(ARCHIVE, "rt") as source:
        return json.load(source)


def _instrument(recording):
    axes = recording["num_anchors"]
    for segment in recording["spool_trace"]:
        segment["force_readings"] = [{
            "quantity": "proximal_strand_tension",
            "source": "simulator",
            "instrument": "archived run regression fixture",
            "generation": 1,
            "clock": segment["clock"],
            "alignment_tolerance_ms": 0.0,
            "locations": [{"axis": axis} for axis in range(axes)],
            "values_n": [[50.0] * len(segment["read"])] * axes,
            "sample_time_ms": [segment["time_ms"]] * axes,
            "sample_ids": [segment["read"]] * axes,
        }]
    for sweep in recording["sweeps"]:
        for point in sweep["data_points"]:
            point["force_observation"] = {"source": "simulator", "motors": []}
    return recording


def _inject(recording):
    recording["true_pose"] = [900, 0, 0]
    recording["config"]["true_anchors"] = [[0, 0, 0]] * 4
    recording["config"]["m669"].update(A=[0, -3500, -800], B=[2600, 1200, -1250],
                                       C=[-3500, 1700, 550], D=[430, -560, 3600])
    for segment in recording["spool_trace"]:
        for stream in segment.get("force_readings", []):
            stream["source"] = "sensor"
            stream["values_n"] = [[1e9]]
        segment["measured_forces_n"] = {"untyped": "corrupt"}
        segment["realized_torque_nm"] = [[1e6]]
    for sweep in recording["sweeps"]:
        for point in sweep["data_points"]:
            point.update(force_observation={"motors": "corrupt"}, true_payout_mm=[0] * 4)
        for probe in sweep["metadata"].get("compliance_probes", []):
            for level in probe["levels"]:
                level.update(force_observation=True, true_pose=[0, 0, 0])
    return recording


def test_legacy_recording_cannot_change_fit_plan_stop_or_applied_firmware(tmp_path, monkeypatch):
    legacy = _instrument(_archive()["data"])
    legacy["sweeps"] = legacy["sweeps"][:4]
    clean = hardware_observations(legacy)
    dirty = _inject(copy.deepcopy(legacy))
    assert any(segment.get("force_readings") for segment in legacy["spool_trace"])
    sent = []
    fit_parameters = []
    plans = []
    decisions = []
    commands = {}

    def send(self, server, gcode):
        sent.append(gcode)
        verb, _, args = gcode.partition(" ")
        if args:
            commands[verb] = gcode
        return commands.get(gcode, "")

    real_fit = ac.fit_for_planning
    real_plan = ac.plan_ellipse_sweep
    real_stop = ac.StoppingPolicy.update

    def fit(*args, **kwargs):
        result = real_fit(*args, **kwargs)
        observations = result["dataset"]
        assert "true_pose" not in observations
        assert {"A", "B", "C", "D"}.isdisjoint(observations["config"].get("m669", {}))
        assert all("force_readings" not in trace for trace in observations["spool_trace"])
        assert all("force_observation" not in point for sweep in observations["sweeps"]
                   for point in sweep["data_points"])
        fit_parameters.append((np.asarray(result["anchors"]).tolist(), result.get("cost"),
                               ac._m666_from_plan(result), ac._m666_1_from_plan(result)))
        return result

    def plan(*args, **kwargs):
        result = real_plan(*args, **kwargs)
        plans.append(result["best_cfg"])
        return result

    def stop(self, *args, **kwargs):
        result = real_stop(self, *args, **kwargs)
        decisions.append(result)
        return result

    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", send)
    monkeypatch.setattr(ac, "fit_for_planning", fit)
    monkeypatch.setattr(ac, "plan_ellipse_sweep", plan)
    monkeypatch.setattr(ac.StoppingPolicy, "update", stop)
    results = []
    for name, recording in (("clean", clean), ("legacy", legacy), ("corrupt", dirty)):
        case = tmp_path / name
        case.mkdir()
        dataset = case / "sweeps.json"
        dataset.write_text(json.dumps(recording))
        before = dataset.read_bytes()
        sent.clear()
        commands.clear()
        commands["M669"] = "M669 A9:2:3 B6:1:0 C0:5:0 D0:0:8"
        fit_parameters.clear()
        plans.clear()
        decisions.clear()
        assert ac.main(["--no-collect", "--machine-type", "hangprinter_3", "--dataset", str(dataset),
                        "--max-steps", "2", "--candidate-count", "5", "--no-stretch-varpro", "--no-fit-home-offsets",
                        "--write-sweep-config", str(case / "next.cfg"),
                        "--collector-args", "--server", "http://127.0.0.1:12345"]) == 0
        assert dataset.read_bytes() == before
        assert any(cfg is not None for cfg in plans)
        assert decisions and fit_parameters
        assert sent[0] == "M669" and sent[1].startswith("M669 ") and sent[-1] == "M500"
        log = dataset.with_suffix(".full_auto_log.jsonl")
        [summary] = [row for line in log.read_text().splitlines()
                     if (row := json.loads(line)).get("event") == "summary"]
        results.append((list(fit_parameters), list(plans), list(decisions), list(sent),
                        summary["m669"], summary.get("selected_iteration")))
    assert results[0] == results[1] == results[2]


def test_bootstrap_binding_hashes_observations_not_instrumentation(tmp_path):
    archive = _archive()
    refined, rough = archive["refined"], archive["rough"]
    data_path = tmp_path / "sweeps.json"
    rough_path = data_path.with_suffix(".rough_bootstrap.json")
    data_path.write_text(json.dumps(refined))
    rough_path.write_text(json.dumps(rough))
    write_bootstrap_state(data_path, "complete", checked_rough_path=rough_path)
    assert bootstrap_state_error(data_path) is None
    expected = recorded_validation_paths(data_path)
    data_path.write_text(json.dumps(_inject(refined)))
    rough_path.write_text(json.dumps(_inject(rough)))
    assert bootstrap_state_error(data_path) is None
    assert recorded_validation_paths(data_path) == expected
    refined["sweeps"][0]["data_points"][0]["l_sensor"] += 1
    data_path.write_text(json.dumps(refined))
    assert "no longer matches" in bootstrap_state_error(data_path)


def test_production_autocal_cannot_import_research_instrumentation():
    research_modules = {
        "autocal/contact_observation.py",
        "autocal/merge_sweep_datasets.py",
        "autocal/spool_trace_readings.py",
    }
    research_dirs = {
        "auto-calibration-simulation-for-hangprinter",
        "tests",
        "tools",
    }
    violations = []
    for path in sorted((ROOT / "autocal").rglob("*.py")):
        relative = path.relative_to(ROOT)
        name = relative.as_posix()
        if relative.parts[1] in research_dirs or name in research_modules:
            continue
        dependencies = python_imports(name, path.read_text(), lambda dep: (ROOT / dep).is_file())
        for dependency in sorted(set(dependencies)):
            if dependency in research_modules or dependency.startswith(("autocal/tools/", "research/")):
                violations.append(f"{name} imports {dependency}")
    assert not violations, "\n".join(violations)


def test_production_autocal_cannot_access_simulator_or_ground_truth_fields():
    """Static AST guard: production Autocal must not read simulator/ground-truth keys or sidecars."""
    research_modules = {
        "autocal/contact_observation.py",
        "autocal/merge_sweep_datasets.py",
        "autocal/spool_trace_readings.py",
        "autocal/slideprinter_2d/ellipse_visualization.py",
    }
    research_dirs = {
        "auto-calibration-simulation-for-hangprinter",
        "tests",
        "tools",
    }
    forbidden_keys = frozenset({
        "force_observation",
        "force_readings",
        "true_pose",
        "true_anchors",
        "drum_stored_rest_m",
        "realized_motor_torque_nm",
        "measured_forces_n",
        ".simulator-forces.json",
    })
    violations = []
    for path in sorted((ROOT / "autocal").rglob("*.py")):
        relative = path.relative_to(ROOT)
        name = relative.as_posix()
        if relative.parts[1] in research_dirs or name in research_modules:
            continue
        tree = ast.parse(path.read_text(), filename=name)
        for node in ast.walk(tree):
            # Subscript: obj["force_observation"]
            if isinstance(node, ast.Subscript):
                sl = node.slice
                if isinstance(sl, ast.Constant) and isinstance(sl.value, str) and sl.value in forbidden_keys:
                    violations.append(f"{name}:{node.lineno} subscripts forbidden key {sl.value!r}")
            # Dict access or path construction: obj.get("force_readings"), Path("...simulator-forces.json")
            elif isinstance(node, ast.Call):
                func_name = node.func.attr if isinstance(node.func, ast.Attribute) else (
                    node.func.id if isinstance(node.func, ast.Name) else ""
                )
                if func_name in {"get", "pop", "setdefault", "open", "Path", "with_suffix", "with_name"}:
                    for arg in node.args:
                        if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
                            for key in forbidden_keys:
                                if arg.value == key or key in arg.value and key.startswith("."):
                                    violations.append(f"{name}:{node.lineno} calls {func_name}({arg.value!r})")
            # Membership check: "force_readings" in segment
            elif isinstance(node, ast.Compare):
                if any(isinstance(op, (ast.In, ast.NotIn)) for op in node.ops):
                    for operand in (node.left, *node.comparators):
                        if isinstance(operand, ast.Constant) and isinstance(operand.value, str) and operand.value in forbidden_keys:
                            violations.append(f"{name}:{node.lineno} checks membership of forbidden key {operand.value!r}")
    assert not violations, "\n".join(violations)


def test_research_replay_accepts_a_legacy_marker_without_applying_firmware(tmp_path, monkeypatch):
    recording = _inject(_archive()["data"])
    recording["sweeps"] = recording["sweeps"][:3]
    dataset = tmp_path / "sweeps.json"
    dataset.write_text(json.dumps(recording))
    marker = dataset.with_suffix(".bootstrap_state.json")
    marker.write_text(json.dumps({
        "stage": "complete", "bootstrap_sweeps": 3, "prefix_sha256": "stale legacy digest",
    }))
    originals = dataset.read_bytes(), marker.read_bytes()

    def forbid_gcode(*args, **kwargs):
        raise AssertionError("Research replay must never send G-code")

    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", forbid_gcode)
    assert ac.main(["--research-replay", "--machine-type", "hangprinter_3", "--dataset", str(dataset),
                    "--max-steps", "1", "--no-stretch-varpro", "--no-fit-home-offsets",
                    "--collector-args", "--server", "http://127.0.0.1:12345"]) == 0
    assert (dataset.read_bytes(), marker.read_bytes()) == originals
