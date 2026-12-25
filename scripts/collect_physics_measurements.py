"""Record CI physics measurements, including threshold and execution failures.

    collect_physics_measurements.py KIND RESULT.json HISTORY.json --exit-code N [--attempt ID]

KIND selects the producer of RESULT.json:

  sag         cargo test copacabana_blind_payload_sag_quantifies_prediction_error (PHYSICS_SAG_RESULT)
  iso9283     node scripts/reference_data/measure_iso9283.mjs
  robustness  python autocal/tools/robustness_benchmark.py

Every expected series receives a row on every attempt. A missing or invalid value becomes an
"error" row with a reason, so crashes interrupt the plotted line instead of disappearing.
Rows are appended to HISTORY.json, the measurements.json on the physics-benchmark-history branch.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]

SAG_SOURCE = "src/wasm/cable_solver/tests/darus4614_copacabana.rs"
SAG_TEST = "copacabana_blind_payload_sag_quantifies_prediction_error"
SAG_INPUTS = (
    SAG_SOURCE,
    "src/wasm/cable_solver/tests/common/mod.rs",
    "tests/fixtures/reference_data/darus4614_planeA.csv",
    "tests/fixtures/reference_data/darus5171_fdp_fc_map.csv",
)
ISO_SOURCE = "scripts/reference_data/measure_iso9283.mjs"
ISO_INPUTS = (
    ISO_SOURCE,
    "scripts/reference_data/circpath_contract.mjs",
    "scripts/reference_data/replay_4614_circpath.mjs",
    "scripts/reference_data/validate_4614_replay.mjs",
    "tests/fixtures/reference_data/circpath/contract.json",
    "tests/fixtures/reference_data/circpath/cases.json",
    "tests/fixtures/reference_data/darus4614_planeA_cycle.csv",
)
CALIBRATED_ISO_INPUTS = (
    ISO_SOURCE,
    "scripts/reference_data/calibrate_4614_copacabana.mjs",
    "scripts/reference_data/circpath_contract.mjs",
    "scripts/reference_data/replay_4614_circpath.mjs",
    "tests/fixtures/reference_data/darus4614_planeA.csv",
    "tests/fixtures/reference_data/circpath/contract.json",
    "tests/fixtures/reference_data/circpath/cases.json",
)
CALIBRATED_TRAIN_CASE = "20_Std_Load13900"
CALIBRATED_PLANEA_HELD_OUT_CASES = (
    "40_Apc_Load13900_V25",
    "41_Apc_Load13900_V50",
    "42_Apc_Load13900_V75",
    "10_Std_Load29100",
    "30_Apc_Load29100_V25",
    "31_Apc_Load29100_V50",
    "32_Apc_Load29100_V75",
)
ROBUSTNESS_SOURCE = "autocal/tools/robustness_benchmark.py"
ROBUSTNESS_INPUTS = (ROBUSTNESS_SOURCE, "autocal/tools/robustness_cases.py", "autocal/tools/disturb_dataset.py")
PLANE_A_REPLAYS = {"planeAEncoders": "encoder-driven", "planeATargets": "firmware-commanded"}
POSES = ("P1", "P2", "P3", "P4", "P5")
# Kept for the existing sag history rows and their fingerprints.
INPUTS = SAG_INPUTS


def fingerprint(protocol):
    canonical = json.dumps(protocol, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(canonical.encode()).hexdigest()


def experiment_fingerprint(commit, protocol):
    return fingerprint({"tested_revision": commit, "protocol": protocol})


def digests(root, names):
    return {name: hashlib.sha256((root / name).read_bytes()).hexdigest() if (root / name).is_file() else None
            for name in names}


def sag_series(measurement_pose):
    return f"COPacabana PlaneA P1 prediction vs {measurement_pose} measurement, blind EA v1"


def sag_protocol(root, measurement_pose):
    return {"test": SAG_TEST, "simulation_pose": "P1", "measurement_pose": measurement_pose,
            "inputs_sha256": digests(root, SAG_INPUTS)}


def _number(value):
    return value if type(value) in (int, float) and math.isfinite(value) else None


def sag_observations(values, root):
    for pose in ("P0", "P1"):
        observation = values.get(pose) if isinstance(values, dict) else None
        observation = observation if isinstance(observation, dict) else {}
        accepted = observation.get("accepted")
        yield dict(metric="payload-sag", series=sag_series(pose), source=SAG_SOURCE,
                   value=_number(observation.get("value")) if type(accepted) is bool else None,
                   accepted=accepted, protocol=sag_protocol(root, pose))


def iso_observations(values, root):
    values = values if isinstance(values, dict) else {}
    cases = json.loads((root / "tests/fixtures/reference_data/circpath/cases.json").read_text())["cases"]
    common = {"wasm_source": values.get("wasm_source", "unspecified"), "inputs_sha256": digests(root, ISO_INPUTS)}
    cal_common = {
        "wasm_source": values.get("wasm_source", "unspecified"),
        "train_case": CALIBRATED_TRAIN_CASE,
        "inputs_sha256": digests(root, CALIBRATED_ISO_INPUTS),
    }
    context = {"artifact_sha256": values.get("wasm_sha256")}
    calibrated = values.get("calibrated")
    calibrated = calibrated if isinstance(calibrated, dict) else {}
    cal_error = calibrated.get("error")
    cal_context = {
        **context,
        "train_case": calibrated.get("train_case"),
        "train_reflector_rms_mm": _number((calibrated.get("train") or {}).get("reflector_rms_mm"))
        if isinstance(calibrated.get("train"), dict) else None,
        "params": calibrated.get("params") if isinstance(calibrated.get("params"), dict) else None,
    }
    cal_plane = calibrated.get("planeA_held_out")
    cal_plane = cal_plane if isinstance(cal_plane, dict) else {}
    cal_circ = calibrated.get("circpath_held_out")
    cal_circ = cal_circ if isinstance(cal_circ, dict) else {}
    yield dict(metric="iso9283-calibrated-holdout", series="Held-out PlaneA (7 runs)", source=ISO_SOURCE,
               value=_number(cal_plane.get("rms_mm")), accepted=cal_plane.get("accepted"),
               detail=cal_error, context=cal_context,
               protocol={**cal_common, "observable": "calibrated held-out reflector RMS vs FARO",
                         "holdout": "7 PlaneA runs"})
    yield dict(metric="iso9283-calibrated-holdout", series="Held-out CircPath (8 runs)", source=ISO_SOURCE,
               value=_number(cal_circ.get("mean_rms_mm")), accepted=cal_circ.get("accepted"),
               detail=cal_error, context=cal_context,
               protocol={**cal_common, "observable": "calibrated held-out reflector mean RMS vs FARO",
                         "holdout": "8 CircPath runs"})
    cal_plane_cases = cal_plane.get("cases") if isinstance(cal_plane.get("cases"), dict) else {}
    for case_id in CALIBRATED_PLANEA_HELD_OUT_CASES:
        entry = cal_plane_cases.get(case_id)
        entry = entry if isinstance(entry, dict) else {}
        yield dict(metric="iso9283-calibrated-planea", series=case_id, source=ISO_SOURCE,
                   value=_number(entry.get("reflector_rms_mm")), accepted=entry.get("accepted"),
                   detail=cal_error, context=context,
                   protocol={**cal_common, "observable": "calibrated held-out PlaneA reflector RMS vs FARO",
                             "case": case_id})
    cal_circ_cases = cal_circ.get("cases") if isinstance(cal_circ.get("cases"), dict) else {}
    for spec in cases:
        entry = cal_circ_cases.get(spec["id"])
        entry = entry if isinstance(entry, dict) else {}
        yield dict(metric="iso9283-calibrated-circpath", series=spec["id"], source=ISO_SOURCE,
                   value=_number(entry.get("reflector_rms_mm")), accepted=entry.get("accepted"),
                   detail=cal_error, context=context,
                   protocol={**cal_common, "observable": "calibrated held-out CircPath reflector RMS vs FARO",
                             "case": spec["id"]})
    circpath = values.get("circpath", {})
    for spec in cases:
        case = circpath.get(spec["id"], {})
        yield dict(metric="iso9283-circpath", series=spec["id"], source=ISO_SOURCE,
                   value=_number(case.get("reflector_rms_mm")), accepted=case.get("accepted"),
                   detail=case.get("error"), context=context,
                   protocol={**common, "observable": "reflector RMS vs FARO", "case": spec["id"]})
    measured = [circpath.get(spec["id"], {}) for spec in cases]
    for key, name in (("reflector_rms_mm", "CircPath simulator, mean of 8 cases"),
                      ("controller_pose_rms_mm", "CircPath rigid controller pose, mean of 8 cases")):
        found = [_number(case.get(key)) for case in measured]
        yield dict(metric="iso9283-trajectory", series=name, source=ISO_SOURCE,
                   value=sum(found) / len(found) if found and None not in found else None,
                   accepted=None, context=context, detail=None if None not in found else "A CircPath case is missing",
                   protocol={**common, "observable": key, "aggregate": "mean of cases"})
    plane = values.get("planeA", {})
    for replay, label in PLANE_A_REPLAYS.items():
        run = plane.get(replay, {})
        yield dict(metric="iso9283-trajectory", series=f"PlaneA {label} replay", source=ISO_SOURCE,
                   value=_number(run.get("reflector_rms_mm")), accepted=run.get("accepted"),
                   detail=run.get("error"), context=context,
                   protocol={**common, "observable": "reflector RMS vs FARO", "replay": replay})
        if replay != "planeAEncoders":
            continue
        # Measured encoder motion isolates the plant from our firmware and motor model.
        settled = run.get("settled") if isinstance(run.get("settled"), dict) else {}
        for pose in POSES:
            yield dict(metric="iso9283-planea-pose", series=pose, source=ISO_SOURCE,
                       value=_number(settled.get(pose)), accepted=None, detail=run.get("error"), context=context,
                       protocol={**common, "observable": "settled reflector RMS vs FARO", "replay": replay,
                                 "pose": pose})
    encoders = plane.get("planeAEncoders", {})
    yield dict(metric="iso9283-trajectory", series="PlaneA rigid controller pose", source=ISO_SOURCE,
               value=_number(encoders.get("nominal_rms_mm")), accepted=None, detail=encoders.get("error"),
               context=context, protocol={**common, "observable": "nominal_rms_mm", "replay": "planeAEncoders"})


def robustness_observations(values, root):
    import sys
    sys.path.insert(0, str(root))
    from autocal.tools.robustness_cases import (
        ACCEPTANCE, LIMIT_MM, RECORDING, ROBUSTNESS_MACHINES, TRUTH, VARIANTS, dataset_path,
    )
    values = values if isinstance(values, dict) else {}
    for variant in VARIANTS:
        for machine in ROBUSTNESS_MACHINES:
            # The exact sweeps, truth and acceptance rule define the experiment.
            inputs = digests(root, (*ROBUSTNESS_INPUTS, dataset_path(variant, machine)))
            result = values.get(machine, {}).get(variant, {})
            result = result if isinstance(result, dict) else {}
            names = ("rejected_points", "disturbed_points", "wrongly_rejected", "missed")
            yield dict(metric=f"robustness-{variant}", series=machine, source=ROBUSTNESS_SOURCE,
                       value=_number(result.get("max_anchor_error_mm")), accepted=result.get("accepted"),
                       detail=result.get("error") or result.get("note"), context={k: result[k] for k in names if k in result},
                       protocol={"recording": RECORDING, "variant": variant, "machine": machine,
                                 "observable": "max anchor distance error of the point fit",
                                 "truth_mm": TRUTH[machine], "limit_mm": LIMIT_MM[machine],
                                 "acceptance": ACCEPTANCE.get(variant), "inputs_sha256": inputs})


PRODUCERS = {"sag": sag_observations, "iso9283": iso_observations, "robustness": robustness_observations}


def commit_date(commit, root=ROOT):
    try:
        return subprocess.check_output(["git", "show", "-s", "--format=%cI", commit], cwd=root, text=True,
                                       stderr=subprocess.DEVNULL).strip() or None
    except (subprocess.CalledProcessError, OSError):
        return None


def record(kind, result, history, *, exit_code, commit, attempt, root=ROOT, date=None):
    """Append one attempt's rows. Returns False when any thresholded row failed or errored."""
    rows = json.loads(history.read_text()) if history.exists() else []
    detail = None
    try:
        values = json.loads(result.read_text())
        if not isinstance(values, dict):
            raise ValueError("expected a JSON object")
    except (OSError, ValueError) as error:
        values, detail = {}, f"Missing or invalid {kind} output ({type(error).__name__})"
    accepted = exit_code == 0
    date = date or commit_date(commit, root)
    # Attempt precedence on the dashboard: a measured value beats an error, then the latest record.
    recorded_at = datetime.now(timezone.utc).isoformat(timespec="seconds")
    for observation in PRODUCERS[kind](values, root):
        value, verdict = observation["value"], observation.pop("accepted")
        status = "error" if value is None else ("reported" if verdict is None else
                                                ("passed" if verdict is True else "failed"))
        if verdict is not None or value is None:
            accepted &= status == "passed"
        reason = observation.pop("detail", None)
        context = observation.pop("context", None)
        protocol = observation["protocol"]
        row = dict(observation, commit=commit, value=value, status=status, exit_code=exit_code, attempt=attempt,
                   recorded_at=recorded_at,
                   fingerprint=fingerprint(protocol), experiment_fingerprint=experiment_fingerprint(commit, protocol))
        if date:
            row["date"] = date
        if context and any(v is not None for v in context.values()):
            row["context"] = context
        if value is None:
            row["detail"] = reason or detail or f"Missing or invalid {row['series']} observation"
        elif reason:
            row["detail"] = reason
        for previous in rows:
            if all(previous.get(k) == row[k] for k in ("metric", "series", "commit", "fingerprint", "attempt")):
                if {**previous, "recorded_at": None} != {**row, "recorded_at": None}:
                    raise ValueError(f"Different measurement already recorded for {row['series']} on {commit} ({attempt})")
                break
        else:
            rows.append(row)
    data = json.dumps(rows, indent=2, allow_nan=False) + "\n"
    with NamedTemporaryFile(mode="w", dir=history.parent, delete=False) as stream:
        tmp = Path(stream.name)
        stream.write(data)
    tmp.replace(history)
    return accepted


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("kind", choices=sorted(PRODUCERS))
    parser.add_argument("result", type=Path)
    parser.add_argument("history", type=Path)
    parser.add_argument("--exit-code", type=int, required=True, help="Exit code of the measuring process")
    parser.add_argument("--attempt", default="local", help="Stable trial identifier, e.g. Actions RUN_ID.ATTEMPT")
    parser.add_argument("--commit", help="Tested commit (defaults to HEAD)")
    args = parser.parse_args()
    revision = args.commit or subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    accepted = record(args.kind, args.result, args.history, exit_code=args.exit_code,
                      commit=revision, attempt=args.attempt)
    if os.environ.get("GITHUB_OUTPUT"):
        with open(os.environ["GITHUB_OUTPUT"], "a") as stream:
            print(f"accepted={str(accepted).lower()}", file=stream)
    print(f"Recorded {args.kind} {args.attempt} on {revision}; accepted={accepted}")


if __name__ == "__main__":
    main()
