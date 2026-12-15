#!/usr/bin/env python3
"""Compare fresh or archived measurements with a pinned physics history revision."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import collect_physics_measurements as metrics  # noqa: E402

SUITES = {"recorded": ("robustness",), "physics": ("sag", "iso9283"),
          "all": ("robustness", "sag", "iso9283")}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def revision(ref):
    return git("rev-parse", "--verify", "--end-of-options", ref + "^{commit}")


def measure(kind, directory, commit):
    result = directory / f"{kind}.json"
    commands = {
        "robustness": [[sys.executable, metrics.ROBUSTNESS_SOURCE, result]],
        "sag": [["cargo", "test", "--locked", "--jobs", "2", "--manifest-path",
                 "src/wasm/cable_solver/Cargo.toml", "--test", "darus4614_copacabana",
                 metrics.SAG_TEST, "--", "--exact"]],
        "iso9283": [["npm", "run", "build:wasm"],
                    ["node", metrics.ISO_SOURCE, result, "--wasm-source", "rebuilt"]],
    }
    env = dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", CARGO_BUILD_JOBS="2")
    if kind == "sag":
        env["PHYSICS_SAG_RESULT"] = str(result)
    if kind == "iso9283":
        result.write_text('{"wasm_source":"rebuilt"}')
    start = time.monotonic()
    with (directory / f"{kind}.log").open("w") as log:
        for command in commands[kind]:
            try:
                code = subprocess.run(command, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT).returncode
            except OSError as error:
                print(error, file=log)
                code = 127
            if code:
                break
    metrics.record(kind, result, directory / "measurements.json", exit_code=code,
                   commit=commit, attempt=directory.name)
    return time.monotonic() - start


def latest(rows, commit, source):
    """Use one attempt per producer. Never fill gaps from an earlier success."""
    matches = [r for r in rows if r["commit"] == commit and r["source"] == source]
    if not matches:
        return {}
    # The archive appends attempts. Use that order when timestamps are missing or tied.
    latest_row = matches[-1]
    if all(row.get("recorded_at") for row in matches):
        latest_row = max(reversed(matches), key=lambda row: row["recorded_at"])
    attempt = latest_row["attempt"]
    selected = {}
    for row in matches:
        if row["attempt"] == attempt:
            key = row["metric"], row["series"]
            if key in selected:
                raise ValueError(f"Duplicate measurement for {key} in {attempt}")
            selected[key] = row
    return selected


def usable(row):
    return (row is not None and row["exit_code"] == 0 and row["status"] in ("passed", "reported", "failed")
            and type(row["value"]) in (int, float) and math.isfinite(row["value"])
            and metrics.fingerprint(row["protocol"]) == row["fingerprint"])


def compare(kinds, baseline, candidate, base_rows, candidate_rows):
    differences = []
    for kind in kinds:
        expected_rows = list(metrics.PRODUCERS[kind]({}, ROOT))
        source = expected_rows[0]["source"]
        previous = latest(base_rows, baseline, source)
        current = latest(candidate_rows, candidate, source)
        for expected in expected_rows:
            key = expected["metric"], expected["series"]
            old, new = previous.get(key), current.get(key)
            delta = None
            if not usable(new):
                status = "candidate-error"
            elif not usable(old):
                status = "missing-baseline"
            elif (old["fingerprint"] != new["fingerprint"]
                  or (old["status"] == "reported") != (new["status"] == "reported")):
                status = "protocol-mismatch"
            else:
                delta = new["value"] - old["value"]
                status = "comparable"
            differences.append(dict(metric=key[0], series=key[1], comparison=status, delta=delta,
                                    baseline=old, candidate=new))
    failed = any(d["comparison"] == "candidate-error" or (d["candidate"] or {}).get("status") == "failed"
                 for d in differences)
    complete = bool(differences) and all(d["comparison"] == "comparable" for d in differences)
    return dict(baseline=baseline, candidate=candidate, complete=complete, failed=failed, rows=differences)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=SUITES, default="recorded")
    parser.add_argument("--base", default="origin/main")
    parser.add_argument("--history", default="origin/physics-benchmark-history")
    parser.add_argument("--archived", metavar="REV", help="compare saved candidate evidence without running tests")
    parser.add_argument("--output", type=Path, default=ROOT / "output/verification")
    args = parser.parse_args()
    kinds = SUITES[args.suite]
    baseline, history = revision(args.base), revision(args.history)
    candidate = revision(args.archived or "HEAD")
    rows = json.loads(git("show", f"{history}:measurements.json"))
    directory = args.output.resolve() / uuid4().hex
    directory.mkdir(parents=True)
    print(f"Evidence in {directory}", flush=True)
    elapsed = {}
    changes = None
    if args.archived:
        current = rows
    else:
        changes = git("status", "--porcelain", "--untracked-files=normal")
        for kind in kinds:
            elapsed[kind] = measure(kind, directory, candidate)
        current = json.loads((directory / "measurements.json").read_text())
    report = compare(kinds, baseline, candidate, rows, current)
    report.update(history=history, archived=bool(args.archived), working_tree_changes=changes, seconds=elapsed)
    (directory / "comparison.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for item in report["rows"]:
        row = item["candidate"] or {}
        delta = item["delta"]
        change = f"{delta:+.6g}" if delta is not None else item["comparison"]
        print(item["metric"], item["series"], row.get("status", "missing"), change)
    print(f"Complete comparison: {report['complete']}   Candidate failed: {report['failed']}")
    return 1 if report["failed"] else 0 if report["complete"] else 2


if __name__ == "__main__":
    sys.exit(main())
