#!/usr/bin/env python3
"""Plan benchmark jobs and publish their measurements using only the stdlib."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from autocal.tools.benchmark_history import (  # noqa: E402
    BACKFILL_DIR, HISTORY_REF, MACHINES, METRICS, ROOT, execution_fingerprint, fingerprint, git,
    markdown_summary, measurement,
    merge_results, metric_medians, protocol, read_results, regressions, results_text, verified_rejection, verified_results,
)


def remote_history():
    ref = subprocess.run(['git', 'ls-remote', '--exit-code', 'origin', HISTORY_REF],
                         cwd=ROOT, capture_output=True, text=True)
    if ref.returncode == 2:
        return None, []
    ref.check_returncode()
    git('fetch', '--no-tags', 'origin', HISTORY_REF)
    head = git('rev-parse', 'FETCH_HEAD')
    return head, [json.loads(line) for line in git('show', f'{head}:results.jsonl').splitlines()]


def completed(row):
    """A stress rejection is reusable only with its separate perfect-tracking result."""
    trial = row.get('first_print', {})
    if trial.get('status') == 'infrastructure-error':
        return False
    if row.get('status') == 'ok':
        return True
    return (verified_rejection(row) and trial.get('servo_tracking') == 'perfect'
            and trial.get('status') in ('rejected', 'passed', 'homing-failed', 'readback-failed',
                                        'probing-failed', 'incomplete', 'out-of-tolerance'))


def should_run(candidate, rows, parent):
    if (parent is None or fingerprint(parent, candidate['machine']) != candidate['fingerprint']
            or execution_fingerprint(parent) != candidate['execution_fingerprint']):
        return True
    # Installed dependencies are recorded after setup. The fingerprint includes the
    # dependency declarations so a change to those declarations still triggers a run.
    matching = [row for row in rows if row.get('github_run_id') and row['machine'] == candidate['machine']
                and row.get('fingerprint_version') == candidate['fingerprint_version']
                and row['fingerprint'] == candidate['fingerprint']
                and row.get('execution_fingerprint') == candidate['execution_fingerprint']
                and row.get('settings') == candidate['settings'] and row.get('scorer') == candidate['scorer']
                and row.get('runner_arch') == candidate.get('runner_arch')]
    last = max(matching, key=lambda row: row['recorded_at'], default={})
    return not completed(last)


def metrics_table(current, baseline=None):
    def value(row, key):
        reading = row.get(key)
        return f'{reading:.3f}' if reading is not None else 'Unavailable'

    lines = ['| Metric | Current | Baseline median |', '|---|---:|---:|']
    for key in METRICS:
        prior = value(baseline, key) if baseline is not None else '—'
        lines.append(f'| `{key}` | {value(current, key)} | {prior} |')
    return lines


def review_measurement(current, rows, *, smoke=None):
    machine, commit = current['machine'], current['commit']
    heading = [f'### Autocal {machine} at {commit[:12]}', '']
    if trial := current.get('first_print'):
        line = f"First print **{trial['status']}**."
        if trial.get('servo_tracking') == 'perfect':
            line += ' Separate calibration and print with perfect servo tracking.'
        if trial['status'] == 'rejected':
            line += f" Calibration stopped at {trial['stop_reason']}."
        if 'path_p95_mm' in trial:
            line += (f" Path p95 {trial['path_p95_mm']:.3f} mm."
                     f" Maximum dimension error {trial['dimension_max_mm']:.3f} mm."
                     f" Ready after {trial['time_to_ready_s']:.1f} simulated seconds.")
        heading += [line, '']
    if smoke in ('success', 'failure'):
        heading += [f'HP5r replay and smoke on this revision: **{smoke}**.', '']
    if verified_rejection(current):
        fit = current['rejected_fit_mm']
        return [*heading, '**Finite-servo calibration rejected** after eight attempts. '
                'Only geometry uncertainty failed. No calibration was applied or saved.', '',
                f"Unapplied fit uncertainty {fit['uncertainty']:.4f} mm (limit 1 mm), "
                f"path prediction error {fit['prediction']:.4f} mm, "
                f"maximum coordinate error against simulator truth {fit['coordinate_error']:.4f} mm."]
    if current['status'] != 'ok':
        return [*heading, f'Benchmark status: **{current["status"]}**. See the benchmark artifact.']
    candidates = [row for row in rows if row['machine'] == machine and row['status'] == 'ok']
    if not candidates:
        return [*heading, 'No successful historical measurements are available.', '', *metrics_table(current)]
    # The matrix jobs use a shallow checkout. Only the commit graph is needed here.
    if git('rev-parse', '--is-shallow-repository') == 'true':
        git('fetch', '--unshallow', '--filter=tree:0', '--no-recurse-submodules', '--no-tags', 'origin', commit)
    ancestors = git('rev-list', '--first-parent', commit).splitlines()[1:]
    by_commit = {}
    for row in candidates:
        by_commit.setdefault(row['commit'], []).append(row)
    current_protocol = protocol(current)
    compatible = next((row for ancestor in ancestors for row in by_commit.get(ancestor, [])
                       if protocol(row) == current_protocol), None)
    prior = compatible or next(
        (by_commit[ancestor][-1] for ancestor in ancestors if ancestor in by_commit), None)
    if prior is None:
        return [*heading, 'No successful first-parent baseline is available.', '', *metrics_table(current)]
    prior_protocol = protocol(prior)
    baseline = [row for row in by_commit[prior['commit']] if protocol(row) == prior_protocol]
    medians = metric_medians(baseline)
    findings = regressions(medians, current)
    reference = f'Baseline: {prior["commit"][:12]} ({len(baseline)} successful measurements).'
    caveat = '' if compatible else 'The benchmark protocols differ or are unknown. Treat this comparison as exploratory.'
    lines = [*heading, reference, caveat, '', *metrics_table(current, medians), '']
    if findings and smoke == 'success':
        lines += ['The fast checks passed while the full benchmark crossed a review threshold.', '']
    for finding in findings.values():
        print(f'::warning::{machine} {commit[:12]} vs {prior["commit"][:12]}: {finding}' +
              (' (mixed or unknown protocol)' if caveat else ''))
        lines.append(f'- {finding}')
    return lines if findings else lines + ['No review thresholds crossed.']


def history_commit(parent, rows):
    blobs = []
    for name, content in [('results.jsonl', results_text(rows)), ('summary.md', markdown_summary(rows)),
                          ('by-fingerprint.md', markdown_summary(rows, by_fingerprint=True))]:
        blob = subprocess.run(['git', 'hash-object', '-w', '--stdin'], cwd=ROOT, text=True,
                              input=content, capture_output=True, check=True).stdout.strip()
        blobs.append(f'100644 blob {blob}\t{name}\n')
    tree = subprocess.run(['git', 'mktree'], cwd=ROOT, input=''.join(blobs),
                          text=True, capture_output=True, check=True).stdout.strip()
    parents = ['-p', parent] if parent else []
    return git('commit-tree', tree, *parents, '-m', 'Update autocal benchmark history')


def collect(artifacts):
    # A single download goes into the destination directly. Multiple downloads use named subdirectories.
    result_paths = sorted([*artifacts.glob('*.jsonl'), *artifacts.glob('*/*.jsonl')])
    incoming = [row for path in result_paths for row in read_results(path)]
    contributed = read_results(BACKFILL_DIR / 'results.jsonl') + read_results(BACKFILL_DIR / 'retry.jsonl')
    if not incoming and not contributed:
        return
    parent, previous = remote_history()
    # Archived rows have full SHAs. Legacy backfill files can retain abbreviated SHAs.
    widths = {len(row['commit']) for row in contributed + incoming}
    archived = {json.dumps(dict(row, commit=row['commit'][:width]), sort_keys=True)
                for row in previous for width in widths}
    if all(json.dumps(row, sort_keys=True) in archived for row in contributed + incoming):
        return
    if git('rev-parse', '--is-shallow-repository') == 'true':
        git('fetch', '--unshallow', '--no-tags', 'origin', git('rev-parse', 'HEAD'))
    contributed = list(verified_results(
        (row for row in contributed if json.dumps(row, sort_keys=True) not in archived),
        defer_missing=True,
    ))
    incoming = list(verified_results(incoming))
    for attempt in range(5):
        rows = merge_results(previous, contributed, incoming)
        if rows == previous:
            break
        commit = history_commit(parent, rows)
        push = subprocess.run(['git', 'push', 'origin', f'{commit}:{HISTORY_REF}'], cwd=ROOT)
        if push.returncode == 0:
            break
        # Another collector may have published since our fetch. Retry from its tip.
        next_parent, previous = remote_history()
        if attempt == 4 or next_parent == parent:
            push.check_returncode()
        parent = next_parent


HP5R_STRESS = 'hangprinter_5_pulley_reduced_hyst_stickslip'


def plan(machines):
    """Select the same cases as independent lanes, sharing one history snapshot."""
    event = os.environ['GITHUB_EVENT_NAME']
    if event != 'push':
        machines = [m for m in machines if m == HP5R_STRESS]
    elif os.environ['GITHUB_REF_NAME'] != os.environ['DEFAULT_BRANCH']:
        machines = [m for m in machines if m != HP5R_STRESS]
    if not machines or event == 'workflow_dispatch' or os.environ.get('GITHUB_RUN_ATTEMPT', '1') != '1':
        return machines
    commit = git('rev-parse', 'HEAD')
    parent = git('rev-list', '--parents', '-n', '1', commit).split()[1:2]
    rows = remote_history()[1]
    selected = []
    for machine in machines:
        if should_run(measurement(commit, machine, ci=True), rows, parent[0] if parent else None):
            selected.append(machine)
        else:
            with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as output:
                print(f'{machine}: an earlier CI run measured the unchanged inputs.', file=output)
    return selected


def run_benchmark(machine, directory):
    """Run and review one machine using the shared simulator build."""
    output = directory / machine
    output.mkdir(parents=True, exist_ok=True)
    built = os.environ['BUILD_OUTCOME'] == 'success'
    failed = not built
    if built:
        result = subprocess.run(
            ['.venv/bin/python', '-m', 'pytest', '-s', '-m', 'heavy',
             f'autocal/tests/test_autocal_benchmark.py::test_benchmark_{machine}'],
            cwd=ROOT, env=dict(os.environ, AUTOCAL_BENCHMARK_OUTPUT=str(output),
                               AUTOCAL_BENCHMARK_PREBUILT='1'))
        failed = result.returncode != 0
    path = output / f'{machine}.jsonl'
    if not path.exists():
        row = measurement(git('rev-parse', 'HEAD'), machine, ci=True)
        row.update(status='setup-failed', reason='Benchmark job failed before recording a result')
        path.write_text(results_text([row]))
    current, = read_results(path)
    failed |= current['machine'] != machine or not completed(current)
    rows = remote_history()[1] if current['status'] == 'ok' else []
    smoke = os.environ.get('HP5R_SMOKE_OUTCOME') if machine == HP5R_STRESS else None
    summary = review_measurement(current, rows, smoke=smoke)
    with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as output_file:
        output_file.write('\n'.join(summary) + '\n')
    return int(failed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action', required=True)
    select = actions.add_parser('plan')
    select.add_argument('machines', nargs='+', choices=MACHINES)
    run = actions.add_parser('run')
    run.add_argument('output', type=Path)
    run.add_argument('machine', choices=MACHINES)
    merge = actions.add_parser('collect')
    merge.add_argument('artifacts', type=Path)
    args = parser.parse_args()
    if args.action == 'collect':
        collect(args.artifacts)
        return
    if args.action == 'run':
        return run_benchmark(args.machine, args.output)
    if len(args.machines) > 4:
        parser.error('Each CI group has four artifact upload slots')
    selected = plan(args.machines)
    with open(os.environ['GITHUB_OUTPUT'], 'a') as output:
        print(f'run={str(bool(selected)).lower()}', file=output)
        for slot, machine in enumerate(selected, 1):
            print(f'slot{slot}={machine}', file=output)


if __name__ == '__main__':
    sys.exit(main())
