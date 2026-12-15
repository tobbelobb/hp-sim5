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
    from autocal.tests.test_joint_sweeps import measurements
    from autocal.rough_bootstrap import JOINT_SWEEPS, write_bootstrap_state

    rough, profiles = measurements()
    for ds in (rough, profiles):
        ds.setdefault("config", {}).setdefault("m669", {})
        ds["spool_trace"] = [{
            "session_id": "s1", "read_count": 2, "read": [0, 1], "clock": [0, 1], "time_ms": [0.0, 1.0],
            "mm_per_degree": ds["config"]["mm_per_degree"],
            "angles_deg": [[0.0, 0.0] for _ in range(4)],
        }]
    rough_inst = _instrument(rough)
    profiles_inst = _instrument(profiles)
    clean_rough, clean_profiles = hardware_observations(rough_inst), hardware_observations(profiles_inst)
    dirty_rough, dirty_profiles = _inject(copy.deepcopy(rough_inst)), _inject(copy.deepcopy(profiles_inst))
    assert any(segment.get("force_readings") for segment in profiles_inst["spool_trace"])
    sent = []
    fit_parameters = []
    commands = {}

    def send(self, server, gcode):
        sent.append(gcode)
        verb, _, args = gcode.partition(" ")
        if args:
            commands[verb] = gcode
        return commands.get(gcode, "")

    real_joint_fit = ac.joint_fit

    def wrapped_joint_fit(rough_obs, profiles_obs, seed, **kwargs):
        for observations in (rough_obs, profiles_obs):
            if observations is None:
                continue
            assert "true_pose" not in observations
            assert {"A", "B", "C", "D"}.isdisjoint(observations["config"].get("m669", {}))
            assert all("force_readings" not in trace for trace in observations.get("spool_trace", []))
            assert all("force_observation" not in point for sweep in observations["sweeps"]
                       for point in sweep["data_points"])
        plan, checks = real_joint_fit(rough_obs, profiles_obs, seed, **kwargs)
        fit_parameters.append((
            np.asarray(plan["anchors"]).tolist(),
            checks["accepted"],
            ac._m666_from_plan(plan),
            ac._m666_1_from_plan(plan),
        ))
        return plan, checks

    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", send)
    monkeypatch.setattr(ac, "joint_fit", wrapped_joint_fit)
    results = []
    for name, pair in (("clean", (clean_rough, clean_profiles)), ("legacy", (rough_inst, profiles_inst)),
                       ("corrupt", (dirty_rough, dirty_profiles))):
        case = tmp_path / name
        case.mkdir()
        dataset = case / "sweeps.json"
        initial = dataset.with_suffix(".rough_bootstrap.json")
        dataset.write_text(json.dumps(pair[1]))
        initial.write_text(json.dumps(pair[0]))
        write_bootstrap_state(dataset, "complete", checked_rough_path=initial, strategy=JOINT_SWEEPS)
        before = dataset.read_bytes()
        sent.clear()
        commands.clear()
        commands["M669"] = "M669 A9:2:3 B6:1:0 C0:5:0 D0:0:8"
        fit_parameters.clear()
        assert ac.main(["--no-collect", "--machine-type", "hangprinter_3", "--dataset", str(dataset),
                        "--collector-args", "--server", "http://127.0.0.1:12345"]) == 0
        assert dataset.read_bytes() == before
        assert fit_parameters
        assert sent[0] == "M669" and sent[1].startswith("M669 ") and sent[-1] == "M500"
        log = dataset.with_suffix(".full_auto_log.jsonl")
        [summary] = [row for line in log.read_text().splitlines()
                     if (row := json.loads(line)).get("event") == "summary"]
        results.append((list(fit_parameters), list(sent), summary["m669"]))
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


FORBIDDEN_SIMULATOR_FIELDS = frozenset({
    "force_observation",
    "force_readings",
    "force_observation_sidecar",
    "commanded_torque_nm",
    "realized_motor_torque_nm",
    "realized_torque_nm",
    "drum_stored_rest_m",
    "measured_forces_n",
    "true_pose",
    "true_anchors",
    "true_payout_mm",
    "true_rest_mm",
    ".simulator-forces.json",
})


def _find_forbidden_field_references(source: str, filename: str) -> list[str]:
    """Scan Python AST for references to forbidden simulator/ground-truth quantities.

    `autocal/observations.py` (`hardware_observations` / `load_observations`) is the primary
    runtime boundary. This lightweight static check catches common access patterns in production
    code: direct subscripts, `.get()` / keyword args, `in` checks, attribute access, `getattr` /
    `itemgetter`, key variables, f-string fragments, and sidecar path literals.
    """
    tree = ast.parse(source, filename=filename)
    docstring_ids: set[int] = set()
    raise_const_ids: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            if (
                node.body
                and isinstance(node.body[0], ast.Expr)
                and isinstance(node.body[0].value, ast.Constant)
                and isinstance(node.body[0].value.value, str)
            ):
                docstring_ids.add(id(node.body[0].value))
        elif isinstance(node, ast.Raise):
            for sub in ast.walk(node):
                if isinstance(sub, ast.Constant) and isinstance(sub.value, str):
                    raise_const_ids.add(id(sub))

    hits: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute) and node.attr in FORBIDDEN_SIMULATOR_FIELDS:
            hits.append(f"{filename}:{node.lineno} accesses attribute .{node.attr}")
        elif isinstance(node, ast.Constant) and isinstance(node.value, str):
            if id(node) in docstring_ids or id(node) in raise_const_ids:
                continue
            val = node.value
            for key in FORBIDDEN_SIMULATOR_FIELDS:
                if val == key or key in val:
                    hits.append(f"{filename}:{node.lineno} references forbidden field {key!r} in {val!r}")
                    break
    return hits


def test_production_autocal_cannot_access_simulator_or_ground_truth_fields():
    """Defense-in-depth AST guard behind the primary hardware_observations allowlist."""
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
    violations = []
    for path in sorted((ROOT / "autocal").rglob("*.py")):
        relative = path.relative_to(ROOT)
        name = relative.as_posix()
        if relative.parts[1] in research_dirs or name in research_modules:
            continue
        violations.extend(_find_forbidden_field_references(path.read_text(), name))
    assert not violations, "\n".join(violations)

    # Self-check common bypass patterns so the lightweight guard cannot silently regress.
    for snippet in (
        'x = row["force_observation"]',
        'x = row.get(key="force_readings")',
        'k = "drum_stored_rest_m"; x = row[k]',
        'x = getattr(snap, "realized_motor_torque_nm")',
        'x = snap.commanded_torque_nm',
        'p = f"{base}.simulator-forces.json"',
    ):
        assert _find_forbidden_field_references(snippet, "<snippet>"), f"missed bypass: {snippet}"


def test_research_replay_accepts_a_legacy_marker_without_applying_firmware(tmp_path, monkeypatch):
    from autocal.tests.test_joint_sweeps import measurements

    rough, profiles = measurements()
    profiles["sweeps"] = [
        {**s, "metadata": {**(s.get("metadata") or {}), "sensor_force_profile": True}}
        for s in rough["sweeps"] + profiles["sweeps"]
    ]
    profiles.setdefault("config", {}).setdefault("m669", {})
    profiles["spool_trace"] = [{
        "session_id": "s1", "read_count": 2, "read": [0, 1], "clock": [0, 1], "time_ms": [0.0, 1.0],
        "mm_per_degree": profiles["config"]["mm_per_degree"],
        "angles_deg": [[0.0, 0.0] for _ in range(4)],
    }]
    recording = _inject(profiles)
    dataset = tmp_path / "sweeps.json"
    dataset.write_text(json.dumps(recording))
    marker = dataset.with_suffix(".bootstrap_state.json")
    marker.write_text(json.dumps({
        "stage": "complete", "bootstrap_sweeps": len(recording["sweeps"]), "prefix_sha256": "stale legacy digest",
    }))
    originals = dataset.read_bytes(), marker.read_bytes()

    def forbid_gcode(*args, **kwargs):
        raise AssertionError("Research replay must never send G-code")

    monkeypatch.setattr(ac.RRFFirmwareProvider, "send_gcode", forbid_gcode)
    assert ac.main(["--research-replay", "--machine-type", "hangprinter_3", "--dataset", str(dataset),
                    "--collector-args", "--server", "http://127.0.0.1:12345"]) == 0
    assert (dataset.read_bytes(), marker.read_bytes()) == originals
