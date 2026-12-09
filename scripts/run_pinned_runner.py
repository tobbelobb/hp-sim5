"""Run a historical evidence runner against the implementation it was written for.

Runners listed in research/pinned_runners.json call Autocal APIs that changed after they ran.
This builds a detached worktree at the pinned revision, adds pinned submodule worktrees from the
local submodule clones, copies the runner's session directory into it, links node_modules and
the listed experiments, optionally builds native physics, runs the runner (or one function of
it) from the worktree root, and compares the result with the archived evidence.

usage: run_pinned_runner.py --list
       run_pinned_runner.py ID [--workdir DIR] [-- RUNNER_ARGS...]
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "research/pinned_runners.json"
PYTHON = ROOT / ".venv/bin/python"

CALL = """import json, runpy, sys
module = runpy.run_path(sys.argv[1], run_name="pinned_runner")
print(json.dumps(module[sys.argv[2]]()))
"""


def _git(*args, cwd=ROOT):
    subprocess.run(["git", *args], cwd=cwd, check=True)


def prepare(entry: dict, workdir: Path) -> Path:
    tree = workdir / entry["id"]
    if not tree.exists():
        _git("worktree", "add", "--detach", str(tree), entry["revision"])
        for path, commit in (entry.get("submodules") or {}).items():
            target = tree / path
            if target.exists() and not any(target.iterdir()):
                target.rmdir()
            _git("worktree", "add", "--detach", str(target), commit, cwd=ROOT / path)
        (tree / "node_modules").symlink_to(ROOT / "node_modules")
    session = Path(entry["runner"]).parent
    if session.name == "scripts":
        session = session.parent
    (tree / session).mkdir(parents=True, exist_ok=True)
    subprocess.run(["cp", "-r", f"{ROOT / session}/.", str(tree / session)], check=True)
    for experiment in entry.get("experiments", []):
        source = ROOT / "output/experiments" / experiment
        if not source.exists():
            sys.exit(f"{experiment} is missing; fetch it with scripts/hp_sim5_run.py artifacts "
                     f"--store gdrive://hp-sim5-artifacts get {experiment} output/experiments/{experiment} --file ...")
        link = tree / "output/experiments" / experiment
        link.parent.mkdir(parents=True, exist_ok=True)
        if not link.exists():
            link.symlink_to(source)
    if entry.get("native_physics") and not (tree / "src/wasm/cable_solver/target/native/physics.node").exists():
        subprocess.run(["npm", "run", "-s", "build:native"], cwd=tree, check=True)
    return tree


def _compare(got, ref, path, rel, abs_, out):
    if isinstance(ref, dict):
        if not isinstance(got, dict) or set(got) != set(ref):
            out.append((path, "keys differ"))
            return
        for key in ref:
            _compare(got[key], ref[key], f"{path}.{key}", rel, abs_, out)
    elif isinstance(ref, list):
        if not isinstance(got, list) or len(got) != len(ref):
            out.append((path, "length differs"))
            return
        for index, (a, b) in enumerate(zip(got, ref)):
            _compare(a, b, f"{path}[{index}]", rel, abs_, out)
    elif isinstance(ref, float) or isinstance(got, float):
        if not math.isclose(float(got), float(ref), rel_tol=rel, abs_tol=abs_):
            out.append((path, f"{got!r} != {ref!r}"))
    elif got != ref:
        out.append((path, f"{got!r} != {ref!r}"))


def run(entry: dict, tree: Path, args) -> int:
    runner = tree / entry["runner"]
    env_cmd = ["env", f"PYTHONPATH={tree}"]
    if entry.get("call"):
        cmd = [*env_cmd, str(PYTHON), "-c", CALL, str(runner), entry["call"]]
    else:
        cmd = [*env_cmd, str(PYTHON), str(runner), *(args or entry.get("args", []))]
    result = subprocess.run(cmd, cwd=tree, capture_output=True, text=True)
    sys.stderr.write(result.stderr)
    if result.returncode:
        sys.stdout.write(result.stdout)
        return result.returncode
    check = entry.get("check") or {}
    if check.get("kind") == "stdout":
        same = result.stdout == (ROOT / check["path"]).read_text()
        print("stdout identical to archive" if same else "stdout differs from archive")
        return 0 if same else 1
    if check.get("kind") == "json":
        reference = json.loads((ROOT / check["path"]).read_text())
        key = check.get("key")
        if key is not None:
            reference = reference[key]
        try:
            produced = json.loads(result.stdout)
        except json.JSONDecodeError:
            produced = json.loads(result.stdout.splitlines()[-1])
        mismatches = []
        _compare(produced, reference, key or "output", check.get("rel_tol", 0.0), check.get("abs_tol", 0.0), mismatches)
        for mismatch in mismatches:
            print("mismatch", *mismatch)
        print(f"{len(mismatches)} values outside rel {check.get('rel_tol')} / abs {check.get('abs_tol')}")
        return 1 if mismatches else 0
    sys.stdout.write(result.stdout)
    if check:
        print(f"Compare with {check['path']} ({check.get('section', '')}).")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("id", nargs="?")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--workdir", type=Path, default=Path("/tmp/hp-sim5-pinned-runners"))
    parser.add_argument("args", nargs=argparse.REMAINDER)
    options = parser.parse_args()
    entries = {entry["id"]: entry for entry in json.loads(MANIFEST.read_text())["runners"]}
    if options.list or not options.id:
        for entry in entries.values():
            print(f"{entry['id']:22} {entry['revision'][:10]}  {entry['verified']['result']}")
        return 0
    entry = entries[options.id]
    tree = prepare(entry, options.workdir)
    return run(entry, tree, [arg for arg in options.args if arg != "--"])


if __name__ == "__main__":
    sys.exit(main())
