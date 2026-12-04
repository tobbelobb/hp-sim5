"""Record a blind COPacabana sag trial, including threshold and execution failures."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = "src/wasm/cable_solver/tests/darus4614_copacabana.rs"
TEST = "copacabana_blind_payload_sag_quantifies_prediction_error"
INPUTS = (
    SOURCE,
    "src/wasm/cable_solver/tests/common/mod.rs",
    "tests/fixtures/reference_data/darus4614_planeA.csv",
    "tests/fixtures/reference_data/darus5171_fdp_fc_map.csv",
)


def fingerprint(protocol):
    canonical = json.dumps(protocol, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(canonical.encode()).hexdigest()


def experiment_fingerprint(commit, protocol):
    return fingerprint({"tested_revision": commit, "protocol": protocol})


def sag_series(measurement_pose):
    return f"COPacabana PlaneA P1 prediction vs {measurement_pose} measurement, blind EA v1"


def sag_protocol(root, measurement_pose):
    digests = {name: hashlib.sha256((root / name).read_bytes()).hexdigest() if (root / name).is_file() else None
               for name in INPUTS}
    return {"test": TEST, "simulation_pose": "P1", "measurement_pose": measurement_pose, "inputs_sha256": digests}


def record(result, history, *, exit_code, commit, attempt, root=ROOT):
    rows = json.loads(history.read_text()) if history.exists() else []
    values = {}
    detail = None
    try:
        values = json.loads(result.read_text())
        if not isinstance(values, dict):
            raise ValueError("expected P0 and P1 measurements")
    except (OSError, ValueError) as error:
        detail = f"Missing or invalid sag output ({type(error).__name__})"
    accepted = exit_code == 0
    for pose in ("P0", "P1"):
        observation = values.get(pose) if isinstance(values, dict) else None
        value = observation.get("value") if isinstance(observation, dict) else None
        passed = observation.get("accepted") if isinstance(observation, dict) else None
        measured = type(value) in (float, int) and math.isfinite(value) and type(passed) is bool
        status = ("passed" if passed else "failed") if measured else "error"
        accepted &= status == "passed"
        protocol = sag_protocol(root, pose)
        row = dict(metric="payload-sag", series=sag_series(pose),
                   commit=commit, source=SOURCE, value=value if measured else None,
                   status=status, exit_code=exit_code, attempt=attempt,
                   protocol=protocol, fingerprint=fingerprint(protocol),
                   experiment_fingerprint=experiment_fingerprint(commit, protocol))
        if not measured:
            row["detail"] = detail or f"Missing or invalid {pose} observation"
        for previous in rows:
            if all(previous.get(k) == row[k] for k in ("metric", "series", "commit", "fingerprint", "attempt")):
                if previous != row:
                    raise ValueError(f"Different measurement already recorded for {pose} on {commit} ({attempt})")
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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path)
    parser.add_argument("history", type=Path)
    parser.add_argument("--exit-code", type=int, required=True, help="Cargo test process exit code")
    parser.add_argument("--attempt", default="local", help="Stable trial identifier, e.g. Actions RUN_ID.ATTEMPT")
    args = parser.parse_args()
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    accepted = record(args.result, args.history, exit_code=args.exit_code, commit=revision, attempt=args.attempt)
    if os.environ.get("GITHUB_OUTPUT"):
        with open(os.environ["GITHUB_OUTPUT"], "a") as stream:
            print(f"accepted={str(accepted).lower()}", file=stream)
    print(f"Recorded {args.attempt} on {revision}; accepted={accepted}")


if __name__ == "__main__":
    main()
