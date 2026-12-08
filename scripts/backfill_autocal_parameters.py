#!/usr/bin/env python3
"""Add per-parameter accuracy to earlier CI autocal benchmark results.

Before this scorer, results.jsonl on the benchmark-history branch kept only the
largest anchor coordinate error (accuracy_mm). The CI artifacts of each run keep
the headless manifest with the initial and final firmware, so the per-anchor and
line-stiffness errors can be recomputed without rerunning autocal:

    .venv/bin/python scripts/backfill_autocal_parameters.py            # dry run
    .venv/bin/python scripts/backfill_autocal_parameters.py --publish  # push to benchmark-history

Only GitHub Actions rows with status ok and unexpired artifacts (90 days) can be
filled. A row is enriched only when the recomputed errors reproduce its recorded
accuracy_mm within 0.01 mm, which also checks that the scenario truth drawn by the
current imperfect_machine.py matches the one the run was scored against. Each
download is about 1-2 MB; the full backfill fetches a few hundred artifacts.
Progress and skipped rows are written to output/autocal-parameter-backfill/.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'scripts'))

from autocal._autocal_common import catalogued_machine  # noqa: E402
from autocal.tools.autocal_benchmark import parameter_errors, scene_stiffness_n  # noqa: E402
from autocal.tools.benchmark_history import (  # noqa: E402
    BENCHMARK_SCENARIOS, ENRICHMENT_KEYS, git, prepare_benchmark_scene,
)
import autocal_benchmark_ci as ci  # noqa: E402

WORK = ROOT / 'output' / 'autocal-parameter-backfill'
TOLERANCE_MM = 0.01


def truth_for(row, scratch):
    """Truth anchors (None: initial firmware is truth) and elastic EA of the scored scene."""
    machine = row['machine']
    if machine in BENCHMARK_SCENARIOS:
        _, scene, truth = prepare_benchmark_scene(machine, scratch / machine, ROOT)
        return truth, scene_stiffness_n(scene.read_text())
    scene = catalogued_machine(machine)['scene']
    try:
        text = git('show', f"{row['commit']}:{scene}")
    except subprocess.CalledProcessError:
        return None, None
    return None, scene_stiffness_n(text)


def enrich(row, scratch):
    run, attempt, machine = row['github_run_id'], row.get('github_run_attempt') or '1', row['machine']
    target = scratch / 'artifacts' / f'{run}-{attempt}-{machine}'
    if not target.exists():
        download = subprocess.run(['gh', 'run', 'download', run, '-n', f'benchmark-{machine}-{attempt}', '-D', str(target)],
                                  cwd=ROOT, capture_output=True, text=True)
        if download.returncode:
            return None, f'artifact unavailable: {download.stderr.strip()[:200]}'
    manifests = sorted(target.glob('diagnostics/*/manifest.json'))
    if len(manifests) != 1:
        return None, f'expected one manifest, found {len(manifests)}'
    manifest = json.loads(manifests[0].read_text())
    final = manifest.get('firmware_final', {}).get('M669')
    initial = manifest.get('firmware_initial', {}).get('M669')
    if not (initial and final):
        return None, 'manifest lacks firmware_initial/firmware_final M669'
    truth, stiffness = truth_for(row, scratch)
    result = parameter_errors(initial, final, truth_mm=truth, applied=manifest.get('applied_parameters'),
                              truth_stiffness_n=stiffness)
    worst = max(abs(v) for coordinates in result['anchor_errors_mm'].values() for v in coordinates)
    if abs(worst - row['accuracy_mm']) > TOLERANCE_MM:
        return None, f'recomputed {worst:.3f} mm does not reproduce accuracy_mm {row["accuracy_mm"]:.3f}'
    return result, None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--publish', action='store_true', help='push the enriched results to benchmark-history')
    parser.add_argument('--limit', type=int, help='enrich at most this many rows (for a trial)')
    parser.add_argument('--keep-downloads', type=Path, help='reuse and keep artifacts in this directory')
    args = parser.parse_args()
    parent, rows = ci.remote_history()
    candidates = [row for row in rows if row.get('github_run_id') and row['status'] == 'ok'
                  and not any(key in row for key in ENRICHMENT_KEYS)]
    print(f'{len(candidates)} of {len(rows)} results lack per-parameter scores', flush=True)
    if args.limit:
        candidates = candidates[-args.limit:]
    WORK.mkdir(parents=True, exist_ok=True)
    scratch_context = tempfile.TemporaryDirectory() if args.keep_downloads is None else None
    scratch = Path(scratch_context.name) if scratch_context else args.keep_downloads
    added, skipped = {}, {}
    try:
        for index, row in enumerate(candidates, 1):
            result, reason = enrich(row, scratch)
            if result is None:
                skipped[row['measurement_id']] = reason
            else:
                added[row['measurement_id']] = result
            print(f"[{index}/{len(candidates)}] {row['machine']} {row['commit'][:10]} "
                  f"{'ok' if result else 'skipped: ' + reason}", flush=True)
    finally:
        if scratch_context:
            scratch_context.cleanup()
    (WORK / 'parameter-enrichment.json').write_text(json.dumps({'added': added, 'skipped': skipped}, indent=1) + '\n')
    print(f'Enriched {len(added)}, skipped {len(skipped)}; details in {WORK / "parameter-enrichment.json"}')
    if not args.publish or not added:
        return
    enriched = [dict(row, **added[row['measurement_id']]) if row.get('measurement_id') in added else row
                for row in rows]
    commit = ci.history_commit(parent, enriched)
    subprocess.run(['git', 'push', 'origin', f'{commit}:{ci.HISTORY_REF}'], cwd=ROOT, check=True)
    print(f'Published {commit} to {ci.HISTORY_REF}')


if __name__ == '__main__':
    main()
