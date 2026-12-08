#!/usr/bin/env python3
"""Add per-parameter accuracy to earlier autocal benchmark results.

Before this scorer, results.jsonl on the benchmark-history branch kept only the
largest anchor coordinate error (accuracy_mm). The CI artifacts of each run keep
the headless manifest with the initial and final firmware, so the per-anchor and
line-stiffness errors can be recomputed without rerunning autocal:

    .venv/bin/python scripts/backfill_autocal_parameters.py            # dry run
    .venv/bin/python scripts/backfill_autocal_parameters.py --publish  # push to benchmark-history

Successful rows can be filled from unexpired GitHub Actions artifacts (90 days)
or the original local benchmark runs. Truth must be the one the run saw: the manifest records the SHA-256 of the
scene autocal ran against, and a reconstructed scene (today's code first, then the
code of the measured revision) is used only when it reproduces that hash. Without a
matching scene, impaired-scenario rows are skipped and ordinary rows get anchor
errors only (their anchor truth is the initial firmware in the manifest), leaving the
stiffness score unknown. A row is enriched only when the recomputed anchor errors
also reproduce its recorded accuracy_mm within 0.01 mm. Each
download is about 1-2 MB; the full backfill fetches a few hundred artifacts.
Progress and skipped rows are written to output/autocal-parameter-backfill/.
"""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'scripts'))

from autocal._autocal_common import catalogued_machine  # noqa: E402
from autocal.tools.autocal_benchmark import applied_stiffness_n, parameter_errors, scene_stiffness_n  # noqa: E402
from autocal.tools.benchmark_history import (  # noqa: E402
    BACKFILL_DIR, BENCHMARK_SCENARIOS, ENRICHMENT_KEYS, git, measurement_identity, merge_results,
    prepare_benchmark_scene,
)
import autocal_benchmark_ci as ci  # noqa: E402

WORK = ROOT / 'output' / 'autocal-parameter-backfill'
TOLERANCE_MM = 0.01


def _sha(text):
    return hashlib.sha256(text.encode() if isinstance(text, str) else text).hexdigest()


HISTORICAL_TRUTH = """
import hashlib, json, sys
from pathlib import Path
from autocal.tools.benchmark_history import prepare_benchmark_scene
_, scene, truth = prepare_benchmark_scene(sys.argv[1], Path(sys.argv[2]), Path.cwd())
print(json.dumps({"truth": truth, "scene": str(scene)}))
"""


class Revisions:
    """Worktrees of measured revisions, created once per commit."""

    def __init__(self, scratch):
        self.scratch, self.trees = scratch, {}

    def tree(self, commit):
        if commit not in self.trees:
            path = self.scratch / 'revisions' / commit[:12]
            if not path.exists():
                git('worktree', 'add', '--detach', str(path), commit)
            self.trees[commit] = path
        return self.trees[commit]

    def close(self):
        for path in self.trees.values():
            subprocess.run(['git', 'worktree', 'remove', '--force', str(path)], cwd=ROOT, capture_output=True)


def scenario_truth(row, expected_sha, scratch, revisions):
    """(truth anchors, scene text) whose scene hash matches the run, or None."""
    machine = row['machine']
    _, scene, truth = prepare_benchmark_scene(machine, scratch / 'current' / machine, ROOT)
    if _sha(scene.read_bytes()) == expected_sha:
        return truth, scene.read_text()
    tree = revisions.tree(row['commit'])
    output = scratch / 'historical' / row['commit'][:12] / machine
    result = subprocess.run([sys.executable, '-c', HISTORICAL_TRUTH, machine, str(output)], cwd=tree,
                            capture_output=True, text=True, env={**os.environ, 'PYTHONPATH': str(tree)})
    if result.returncode:
        return None
    reconstructed = json.loads(result.stdout.strip().splitlines()[-1])
    text = Path(reconstructed['scene']).read_text()
    return (reconstructed['truth'], text) if _sha(text) == expected_sha else None


def ordinary_scene(row, expected_sha):
    """Scene text of an unimpaired machine whose hash matches the run, or None."""
    scene = catalogued_machine(row['machine'])['scene']
    for read in (lambda: git('show', f"{row['commit']}:{scene}") + '\n', lambda: (ROOT / scene).read_text()):
        try:
            text = read()
        except (subprocess.CalledProcessError, OSError):
            continue
        # git strips the final newline; compare both spellings.
        for candidate in (text, text.rstrip('\n'), text.rstrip('\n') + '\n'):
            if _sha(candidate) == expected_sha:
                return candidate
    return None


def legacy_anchors(row, target):
    """Recover nominal anchors from a pre-diagnostics CI archive and its revision."""
    machine = row['machine']
    if machine in BENCHMARK_SCENARIOS:
        return None
    identity = row['measurement_id'].replace(':', '-')
    log = target / f'{machine}-{identity}.log'
    if not log.is_file():
        return None
    fits = re.findall(r'^Anchors \(M669\): (M669 [^\n]+)$', log.read_text(errors='replace'), re.M)
    if len(fits) != 1:
        return None
    config = catalogued_machine(machine)['rrf_config']
    try:
        commands = git('show', f"{row['commit']}:{config}")
    except subprocess.CalledProcessError:
        return None
    initial = next((line.split(';', 1)[0].strip() for line in commands.splitlines()
                    if re.match(r'^M669\s+A', line)), None)
    return (initial, fits[0]) if initial else None


def ci_archive(row, scratch):
    run, attempt, machine = row['github_run_id'], row.get('github_run_attempt') or '1', row['machine']
    target = scratch / 'artifacts' / f'{run}-{attempt}-{machine}'
    if not target.exists():
        download = subprocess.run(['gh', 'run', 'download', run, '-n', f'benchmark-{machine}-{attempt}', '-D', str(target)],
                                  cwd=ROOT, capture_output=True, text=True)
        if download.returncode:
            raise OSError(f'artifact unavailable: {download.stderr.strip()[:200]}')
    return target


def enrich(row, scratch, revisions, local_runs=BACKFILL_DIR):
    if row.get('github_run_id'):
        try:
            target = ci_archive(row, scratch)
        except OSError as exc:
            return None, str(exc)
        manifests = sorted(target.glob('diagnostics/*/manifest.json'))
    else:
        local_runs = local_runs.resolve()
        manifest_path = (local_runs / row['run_dir'] / 'sweeps.headless' / 'manifest.json').resolve()
        if not manifest_path.is_relative_to(local_runs) or not manifest_path.is_file():
            return None, 'original local run manifest unavailable'
        manifests = [manifest_path]
    if len(manifests) > 1:
        return None, f'expected one manifest, found {len(manifests)}'
    if manifests:
        manifest = json.loads(manifests[0].read_text())
        final = manifest.get('firmware_final', {}).get('M669')
        initial = manifest.get('firmware_initial', {}).get('M669')
    else:
        anchors = legacy_anchors(row, target)
        if anchors is None:
            return None, 'archive has neither a manifest nor a recoverable legacy anchor summary'
        initial, final = anchors
        manifest = {}
    if not (initial and final):
        return None, 'manifest lacks firmware_initial/firmware_final M669'
    expected = manifest.get('scene_sha256')
    truth, scene = None, None
    if row['machine'] in BENCHMARK_SCENARIOS:
        verified = scenario_truth(row, expected, scratch, revisions) if expected else None
        if verified is None:
            return None, 'scenario truth cannot be reconstructed to the scene hash in the manifest'
        truth, scene = verified
    elif expected:
        scene = ordinary_scene(row, expected)
    stiffness = scene_stiffness_n(scene) if scene is not None else None
    try:
        result = parameter_errors(initial, final, truth_mm=truth, applied=manifest.get('applied_parameters'),
                                  truth_stiffness_n=stiffness)
    except ValueError as exc:
        return None, f'invalid archived anchors: {exc}'
    if scene is None and applied_stiffness_n(manifest.get('applied_parameters')) is not None:
        result['line_stiffness'] = dict(fitted_n=applied_stiffness_n(manifest['applied_parameters']), truth_n=None,
                                        error_pct=None, note='scene of the run not reconstructable')
    worst = max(abs(v) for coordinates in result['anchor_errors_mm'].values() for v in coordinates)
    if abs(worst - row['accuracy_mm']) > TOLERANCE_MM:
        return None, f'recomputed {worst:.3f} mm does not reproduce accuracy_mm {row["accuracy_mm"]:.3f}'
    return result, None


def publish(added):
    for _ in range(5):
        parent, rows = ci.remote_history()
        updates = [dict(row, **added[identity]) for row in rows
                   if (identity := measurement_identity(row)) in added]
        enriched = merge_results(rows, updates)
        if enriched == rows:
            print('Nothing new to publish')
            return
        commit = ci.history_commit(parent, enriched)
        push = subprocess.run(['git', 'push', 'origin', f'{commit}:{ci.HISTORY_REF}'], cwd=ROOT)
        if push.returncode == 0:
            print(f'Published {commit} to {ci.HISTORY_REF}')
            return
        if ci.remote_history()[0] == parent:
            push.check_returncode()
    push.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--publish', action='store_true', help='push the enriched results to benchmark-history')
    parser.add_argument('--limit', type=int, help='enrich at most this many rows (for a trial)')
    parser.add_argument('--keep-downloads', type=Path, help='reuse and keep artifacts in this directory')
    parser.add_argument('--local-runs', type=Path, default=BACKFILL_DIR,
                        help='root of the original local benchmark backfill')
    args = parser.parse_args()
    _, rows = ci.remote_history()
    candidates = [row for row in rows if (row.get('github_run_id') or row.get('run_dir')) and row['status'] == 'ok'
                  and not any(key in row for key in ENRICHMENT_KEYS)]
    print(f'{len(candidates)} of {len(rows)} results lack per-parameter scores', flush=True)
    if args.limit:
        candidates = candidates[-args.limit:]
    WORK.mkdir(parents=True, exist_ok=True)
    scratch_context = tempfile.TemporaryDirectory() if args.keep_downloads is None else None
    scratch = Path(scratch_context.name) if scratch_context else args.keep_downloads
    added, skipped = {}, {}
    revisions = Revisions(scratch)
    try:
        for index, row in enumerate(candidates, 1):
            result, reason = enrich(row, scratch, revisions, args.local_runs)
            identity = measurement_identity(row)
            if result is None:
                skipped[identity] = reason
            else:
                added[identity] = result
            print(f"[{index}/{len(candidates)}] {row['machine']} {row['commit'][:10]} "
                  f"{'ok' if result else 'skipped: ' + reason}", flush=True)
    finally:
        revisions.close()
        if scratch_context:
            scratch_context.cleanup()
    (WORK / 'parameter-enrichment.json').write_text(json.dumps({'added': added, 'skipped': skipped}, indent=1) + '\n')
    print(f'Enriched {len(added)}, skipped {len(skipped)}; details in {WORK / "parameter-enrichment.json"}')
    if args.publish and added:
        publish(added)


if __name__ == '__main__':
    main()
