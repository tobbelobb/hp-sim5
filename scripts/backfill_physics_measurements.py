#!/usr/bin/env python3
"""Measure earlier main commits for the ISO 9283 and robustness progress tracks.

CI records these tracks from the commit that introduced them onward. This script fills
the history before that by checking out each first-parent main commit in a temporary
worktree and running today's harness against that commit's simulator and autocal:

  iso9283     current measure_iso9283.mjs, scorer and DaRUS fixtures, with the commit's
              JavaScript world and its cable solver rebuilt to WebAssembly (or the
              commit's committed public/wasm/cable_solver.wasm with --committed-wasm)
  robustness  current robustness_benchmark.py and stored sweeps, with the commit's
              autocal point fit

Rows carry the same protocol fingerprints as CI (the copied harness files are hashed),
so the plotted lines continue across the backfill boundary; --committed-wasm is a
separate protocol and plots as its own segment. A commit whose code cannot run today's
harness records error rows with the reason, which is itself informative.

Long-running: roughly 2-3 minutes per commit for the WebAssembly build and 3-5 minutes
for the robustness fits. Commits that change none of the measured code are skipped. Results accumulate in output/physics-backfill/measurements.json
and the script resumes where it stopped: a commit is measured again until every expected
observation of the chosen protocol has a value, and each attempt keeps its own rows.

    .venv/bin/python scripts/backfill_physics_measurements.py --since 2026-11-18 --dry-run
    .venv/bin/python scripts/backfill_physics_measurements.py --since 2026-11-18
    .venv/bin/python scripts/backfill_physics_measurements.py --publish

Run it from a checkout of the commit that added the progress tracks (or later), with
the Python virtual environment, Node modules and the wasm32-unknown-unknown Rust target
installed.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT))

from collect_physics_measurements import (  # noqa: E402
    CALIBRATED_ISO_INPUTS,
    ISO_INPUTS,
    PRODUCERS,
    ROBUSTNESS_INPUTS,
    fingerprint,
    record,
)
from autocal.tools.robustness_cases import RECORDING  # noqa: E402

WORK = ROOT / "output" / "physics-backfill"
HISTORY = WORK / "measurements.json"
BRANCH = "physics-benchmark-history"
# Harness files copied into each worktree in addition to the hashed protocol inputs.
# The rewritten historical trees no longer contain the PlaneA recordings.
ISO_EXTRA = (
    "tests/fixtures/reference_data/circpath",
    "public/RRF_CAN_commands/copacabana_planeA_encoders.can",
    "public/RRF_CAN_commands/copacabana_planeA_targets.can",
)
# These modules define the harness's machine list and truth. Keep the fit itself
# on the historical revision, even if it predates the benchmark catalogue.
ROBUSTNESS_EXTRA = ("autocal/tools/benchmark_history.py",)
# Code a measurement depends on. A commit that changes none of it reproduces its parent's
# value, so it is skipped unless --all-commits is given.
RUNTIME = {
    "iso9283": ("src/", "hp-sim-3d/", "machines/", "integrations/", "scripts/build_cable_wasm.mjs",
                "public/usd_scenes/copacabana.usda", "public/RRF_CAN_commands/copacabana_planeA",
                "public/wasm/", "RRF/run/vsd/sys/config_copacabana.g", "package-lock.json"),
    "robustness": ("autocal/", "requirements.txt"),
}


def git(*args, cwd=ROOT):
    return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


def copy_into(worktree, paths):
    for name in paths:
        source, target = ROOT / name, worktree / name
        target.parent.mkdir(parents=True, exist_ok=True)
        if source.is_dir():
            shutil.copytree(source, target, dirs_exist_ok=True)
        else:
            shutil.copy2(source, target)


def expected(kind, wasm_source):
    """(metric, series, protocol fingerprint) of every observation one attempt should yield."""
    values = {"wasm_source": wasm_source} if kind == "iso9283" else {}
    return {(o["metric"], o["series"], fingerprint(o["protocol"])) for o in PRODUCERS[kind](values, ROOT)}


def missing(rows, commit, kind, wasm_source):
    """Expected observations of this commit and protocol without a measured value yet."""
    done = {(r["metric"], r["series"], r["fingerprint"]) for r in rows
            if r["commit"] == commit and r["status"] != "error"}
    return expected(kind, wasm_source) - done


def run(command, cwd, log):
    with log.open("a") as stream:
        stream.write(f"$ {' '.join(map(str, command))}\n")
        stream.flush()
        return subprocess.run(command, cwd=cwd, stdout=stream, stderr=subprocess.STDOUT).returncode


def measure_commit(commit, kinds, committed_wasm, attempt):
    wasm_source = "committed" if committed_wasm else "rebuilt"
    log = WORK / "logs" / f"{commit[:12]}.log"
    log.parent.mkdir(parents=True, exist_ok=True)
    accepted = True
    with tempfile.TemporaryDirectory(prefix="physics-backfill-") as scratch:
        worktree = Path(scratch) / "tree"
        git("worktree", "add", "--detach", str(worktree), commit)
        try:
            (worktree / "node_modules").symlink_to(ROOT / "node_modules")
            for kind in kinds:
                result = Path(scratch) / f"{kind}.json"
                if kind == "iso9283":
                    copy_into(worktree, dict.fromkeys((*ISO_INPUTS, *CALIBRATED_ISO_INPUTS, *ISO_EXTRA)))
                    # A failed build still records its rows under the intended protocol.
                    result.write_text(json.dumps({"wasm_source": wasm_source}))
                    code = 0
                    if not committed_wasm:
                        code = run(["node", "scripts/build_cable_wasm.mjs"], worktree, log)
                    if code == 0:
                        code = run(["node", "scripts/reference_data/measure_iso9283.mjs", result,
                                    "--wasm-source", wasm_source], worktree, log)
                else:
                    copy_into(worktree, (*ROBUSTNESS_INPUTS, *ROBUSTNESS_EXTRA))
                    references = sorted((ROOT / "autocal/data/references").glob(f"*_{RECORDING}_*.json"))
                    copy_into(worktree, [str(p.relative_to(ROOT)) for p in references])
                    code = run([sys.executable, "autocal/tools/robustness_benchmark.py", result], worktree, log)
                # Hash the copied harness in the worktree: the same protocol inputs as CI.
                accepted &= record(kind, result, HISTORY, exit_code=code, commit=commit, attempt=attempt,
                                   root=worktree)
        finally:
            git("worktree", "remove", "--force", str(worktree))
    return accepted


def publish():
    rows = json.loads(HISTORY.read_text())
    git("fetch", "origin", BRANCH)
    with tempfile.TemporaryDirectory(prefix="physics-publish-") as scratch:
        tree = Path(scratch) / "history"
        git("worktree", "add", "--detach", str(tree), "FETCH_HEAD")
        try:
            target = tree / "measurements.json"
            existing = json.loads(target.read_text())
            keys = {(r["metric"], r["series"], r["commit"], r["fingerprint"], r.get("attempt")) for r in existing}
            new = [r for r in rows if (r["metric"], r["series"], r["commit"], r["fingerprint"], r.get("attempt")) not in keys]
            if not new:
                print("Nothing new to publish")
                return
            # Order carries no meaning: the dashboard picks attempts by value and record time.
            target.write_text(json.dumps(existing + new, indent=2, allow_nan=False) + "\n")
            git("add", "measurements.json", cwd=tree)
            git("-c", "user.name=physics-backfill", "-c", "user.email=physics-backfill@users.noreply.github.com",
                "commit", "-m", f"Backfill {len(new)} physics measurements", cwd=tree)
            git("push", "origin", f"HEAD:{BRANCH}", cwd=tree)
            print(f"Published {len(new)} rows to {BRANCH}; the next Physics Completion run renders them.")
        finally:
            git("worktree", "remove", "--force", str(tree))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--since", default="2026-11-18", help="first commit date to measure (git --since)")
    parser.add_argument("--until", help="last commit date to measure (git --until)")
    parser.add_argument("--ref", default="origin/main")
    parser.add_argument("--existing-history", help="Git ref with existing measurements.json to skip")
    parser.add_argument("--kind", action="append", choices=("iso9283", "robustness"))
    parser.add_argument("--committed-wasm", action="store_true",
                        help="use each commit's committed cable_solver.wasm instead of rebuilding it")
    parser.add_argument("--limit", type=int, help="measure at most this many commits")
    parser.add_argument("--shard", type=int, default=0, help="zero-based shard index")
    parser.add_argument("--shards", type=int, default=1, help="number of independent shards")
    parser.add_argument("--all-commits", action="store_true",
                        help="also measure commits that did not change the measured code")
    parser.add_argument("--dry-run", action="store_true", help="list the commits that would be measured")
    parser.add_argument("--publish", action="store_true", help="append the collected rows to physics-benchmark-history")
    args = parser.parse_args()
    if not 0 <= args.shard < args.shards:
        parser.error("--shard must be between zero and --shards minus one")
    if args.publish:
        publish()
        return
    WORK.mkdir(parents=True, exist_ok=True)
    rows = json.loads(HISTORY.read_text()) if HISTORY.exists() else []
    if args.existing_history:
        rows.extend(json.loads(git("show", f"{args.existing_history}:measurements.json")))
    kinds = args.kind or ["iso9283", "robustness"]
    since = args.since + "T00:00:00Z" if len(args.since) == 10 else args.since
    log = ["log", "--first-parent", "--reverse", "--format=%H", f"--since={since}", args.ref]
    if args.until:
        log.insert(-1, f"--until={args.until}")
    commits = git(*log).split()

    def relevant(index, kind):
        if args.all_commits or index == 0:
            return True
        changed = git("diff", "--name-only", commits[index - 1], commits[index]).splitlines()
        return any(path.startswith(RUNTIME[kind]) for path in changed)
    wasm_source = "committed" if args.committed_wasm else "rebuilt"
    protocols = {k: expected(k, wasm_source) for k in kinds}
    todo = [(c, [k for k in kinds if relevant(i, k)]) for i, c in enumerate(commits)]
    todo = [(c, k) for c, k in todo if k]
    # Assign shards before checking existing rows so a restart never reshuffles commits.
    todo = todo[args.shard::args.shards]
    done = {}
    for row in rows:
        if row["status"] != "error":
            done.setdefault(row["commit"], set()).add((row["metric"], row["series"], row["fingerprint"]))
    todo = [(c, [k for k in ks if protocols[k] - done.get(c, set())]) for c, ks in todo]
    todo = [(c, ks) for c, ks in todo if ks]
    print(f"{len(todo)} of {len(commits)} commits need measurements (shard {args.shard + 1}/{args.shards})", flush=True)
    todo = todo[:args.limit]
    for index, (commit, kinds_needed) in enumerate(todo, 1):
        subject = git("show", "-s", "--format=%cs %s", commit)
        print(f"[{index}/{len(todo)}] {commit[:10]} {subject[:70]} -> {', '.join(kinds_needed)}", flush=True)
        if args.dry_run:
            continue
        # Every attempt keeps its own rows; a retry fills what an earlier attempt could not.
        attempt = f"backfill.{commit[:12]}.{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}"
        accepted = measure_commit(commit, kinds_needed, args.committed_wasm, attempt=attempt)
        print(f"    accepted={accepted}; log in {WORK / 'logs' / (commit[:12] + '.log')}", flush=True)


if __name__ == "__main__":
    main()
