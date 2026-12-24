"""Score the PR #284 servo-significance batch with the Autocal benchmark's own metric and pass/fail.

Usage: .venv/bin/python research/output/session-2026-12-24-autocal-servo-significance/analyze.py
Reads output/experiments/<id>/ (downloaded Colab artifacts) and writes runs.csv, runs.json, stats.json.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile

import numpy as np
from scipy import stats

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from autocal._autocal_common import catalogued_machine  # noqa: E402
from autocal.tools.autocal_benchmark import benchmark_metrics  # noqa: E402
from autocal.tools.benchmark_history import prepare_benchmark_scene  # noqa: E402
from autocal.tests.test_autocal_benchmark import verify_applied_calibration, verify_extra_sensor_dataset  # noqa: E402

HERE = Path(__file__).resolve().parent
EXPERIMENTS = ROOT / 'output/experiments'


def _strip(value):
    if isinstance(value, dict):
        return {k: _strip(v) for k, v in value.items() if k not in ('timestamp', 'session_id', 'spool_trace_session')}
    if isinstance(value, list):
        return [_strip(v) for v in value]
    return value


def score(spec):
    eid, machine = spec['experiment_id'], spec['machine']
    run = EXPERIMENTS / eid
    result = json.loads((run / 'result.json').read_text())
    dataset = run / 'sweeps.json'
    row = dict(run_id=eid, machine=machine, setting=spec['metadata']['setting'],
               servo_speedup_env=spec['env']['HP_SIM5_SERVO_SPEEDUP'], repeat=spec['metadata']['repeat'],
               imperfect_seed=spec['metadata'].get('imperfect_seed'), revision=result.get('git_revision'),
               git_dirty=result.get('git_dirty'), backend=result.get('backend'), runner_status=result.get('status'),
               wall_s=result.get('wall_s'), seed_knob='none (benchmark path has no seed/noise input)')
    manifest_path = dataset.with_suffix('.headless') / 'manifest.json'
    manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
    row.update(stop_reason=manifest.get('stop_reason'), simulated_s=manifest.get('simulated_s'),
               final_m669=(manifest.get('firmware_final') or {}).get('M669'))
    # Benchmark pass/fail: the same checks test_autocal_benchmark.py applies (the HP5 check
    # minus its process-liveness test, which cannot apply to processes on a Colab VM).
    try:
        verify_applied_calibration(dataset)
        if machine == 'hangprinter_5':
            verify_extra_sensor_dataset(json.loads(dataset.read_text()))
        row['passed'], row['fail_reason'] = True, None
    except Exception as error:  # noqa: BLE001
        row['passed'] = False
        row['fail_reason'] = (type(error).__name__ + ': ' + str(error).splitlines()[0][:200]) if str(error) else type(error).__name__
    if dataset.is_file():
        row['dataset_sha256'] = hashlib.sha256(dataset.read_bytes()).hexdigest()
        data = json.loads(dataset.read_text())
        row['points'] = sum(len(s['data_points']) for s in data['sweeps'])
        # Hash of the measurements alone: repeats differ only in wall-clock timestamps and trace session ids.
        row['measurement_sha256'] = hashlib.sha256(json.dumps(_strip(data), sort_keys=True).encode()).hexdigest()
    row.update({key: manifest.get(key) for key in ('rrf_sha256', 'physics_artifact')})
    try:
        truth, scene = None, ROOT / catalogued_machine(machine)['scene']
        if machine == 'slideprinter':
            with tempfile.TemporaryDirectory() as tmp:
                _, scene, truth = prepare_benchmark_scene('slideprinter', tmp, ROOT)
        elif spec['metadata'].get('imperfect_seed') is not None:
            truth = json.loads((ROOT / spec['metadata']['truth']).read_text())['truth_mm']
            scene = ROOT / spec['env']['HP_SIM5_AUTOCAL_SCENE']
        metrics = benchmark_metrics(dataset, ROOT, truth_mm=truth, scene=scene)
        row.update(accuracy_mm=metrics['accuracy_mm'], precision_mm=metrics['precision_mm'],
                   total_sim_s=metrics['total_sim_s'], sweeps=metrics['sweeps'])
    except Exception as error:  # noqa: BLE001
        row.update(accuracy_mm=None, metric_error=f'{type(error).__name__}: {str(error)[:200]}')
    return row


def describe(values):
    values = [v for v in values if v is not None]
    if not values:
        return dict(n=0, mean=None, sd=None, min=None, max=None)
    return dict(n=len(values), mean=float(np.mean(values)), sd=float(np.std(values, ddof=1)) if len(values) > 1 else None,
                min=float(min(values)), max=float(max(values)))


def compare(rows, machine):
    groups = {s: [r for r in rows if r['machine'] == machine and r['setting'] == s and r['imperfect_seed'] is None]
              for s in ('perfect', 'odrive')}
    out = dict(machine=machine)
    for s, g in groups.items():
        out[s] = dict(passed=sum(r['passed'] for r in g), runs=len(g),
                      accuracy_passing=describe([r['accuracy_mm'] for r in g if r['passed']]),
                      accuracy_all=describe([r['accuracy_mm'] for r in g]),
                      distinct_final_m669=len({r['final_m669'] for r in g}),
                      distinct_measurements=len({r.get('measurement_sha256') for r in g}))
    p, o = groups['perfect'], groups['odrive']
    table = [[sum(r['passed'] for r in p), len(p) - sum(r['passed'] for r in p)],
             [sum(r['passed'] for r in o), len(o) - sum(r['passed'] for r in o)]]
    out['fisher_exact_pass_p_two_sided'] = float(stats.fisher_exact(table)[1])
    a = [r['accuracy_mm'] for r in p if r['accuracy_mm'] is not None]
    b = [r['accuracy_mm'] for r in o if r['accuracy_mm'] is not None]
    if len(a) >= 2 and len(b) >= 2:
        sd = math.sqrt((np.var(a, ddof=1) + np.var(b, ddof=1)) / 2)
        out['accuracy_all_runs'] = dict(
            perfect_minus_odrive_mm=float(np.mean(a) - np.mean(b)), run_to_run_sd_pooled_mm=sd,
            effect_size_d=float((np.mean(a) - np.mean(b)) / sd) if sd > 0 else (math.inf if np.mean(a) != np.mean(b) else 0.0),
            welch_t_p=float(stats.ttest_ind(a, b, equal_var=False).pvalue) if sd > 0 else None,
            mann_whitney_p=float(stats.mannwhitneyu(a, b, alternative='two-sided').pvalue))
    return out


def main():
    specs = json.loads((HERE / 'manifest.json').read_text())['experiments']
    rows = [score(spec) for spec in specs]
    (HERE / 'runs.json').write_text(json.dumps(rows, indent=1) + '\n')
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with (HERE / 'runs.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, keys)
        writer.writeheader()
        writer.writerows(rows)
    summary = [compare(rows, m) for m in ('hangprinter_3', 'hangprinter_5', 'slideprinter')]
    (HERE / 'stats.json').write_text(json.dumps(summary, indent=1) + '\n')
    for r in rows:
        print(r['run_id'], r['runner_status'], r['passed'], r['accuracy_mm'], r['stop_reason'], r.get('points'), r['fail_reason'])
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
