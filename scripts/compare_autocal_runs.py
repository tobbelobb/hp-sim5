#!/usr/bin/env python
"""Closed-loop autocalibration, baseline physics addon versus candidate physics addon.

Runs the real `autocal/autocal.py --headless-sim` full-auto procedure (the same entry point,
settings and scorer as the autocal benchmark) once per (machine, variant) and writes one
JSON line per run: wall-clock, calibration stop reason, sweeps, measurement count,
accuracy against the scene truth, per-anchor and stiffness errors.

Only the physics addon differs between variants. Both addons must come from PR #196 or later:
older binaries read a cable solver iteration count that the current host no longer sends. To
compare against an older addon, run this script from that addon's revision.

    .venv/bin/python scripts/compare_autocal_runs.py --out output/experiments/nedo/autocal \
        --baseline output/native-baseline/physics.node --candidate output/native-candidate/physics.node \
        --machines hangprinter_3 hangprinter_4 --repeat 1
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from autocal._autocal_common import catalogued_machine  # noqa: E402
from autocal.tools.autocal_benchmark import benchmark_metrics  # noqa: E402
from autocal.tools.benchmark_history import (  # noqa: E402
    BENCHMARK_SCENARIOS, MAX_PHYSICS_STEPS, PATIENCE, prepare_benchmark_scene,
)


def run_one(machine, label, addon, out, repeat, timeout_s):
    directory = out / f'{machine}-{label}-r{repeat}'
    directory.mkdir(parents=True, exist_ok=True)
    dataset = directory / 'sweeps.json'
    base, scene, truth_mm = prepare_benchmark_scene(machine, directory, ROOT)
    env = {key: os.environ[key] for key in ('PATH', 'HOME', 'LANG', 'LD_LIBRARY_PATH', 'OPENBLAS_CORETYPE')
           if key in os.environ}
    env.update(HP_SIM5_RRF_BINARY=str(ROOT / 'RRF/build/rrf_simulator'),
               HP_SIM5_NATIVE_ENGINE=str(Path(addon).resolve()),
               OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1',
               XLA_FLAGS='--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1',
               HP_SIM5_AUTOCAL_JOB='1', HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS=str(MAX_PHYSICS_STEPS))
    if scene is not None:
        env['HP_SIM5_AUTOCAL_SCENE'] = str(scene)
    command = [sys.executable, 'autocal/autocal.py', '--headless-sim', '--machine-type', base,
               '--dataset', str(dataset), '--recording-mode', 'none', '--patience', str(PATIENCE)]
    row = dict(machine=machine, variant=label, addon=str(addon), repeat=repeat)
    log = directory / 'autocal.log'
    started = time.time()
    with log.open('w') as output, subprocess.Popen(command, cwd=ROOT, env=env, stdout=output,
                                                   stderr=subprocess.STDOUT, start_new_session=True) as process:
        try:
            code = process.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            code = 'timeout'
        finally:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    row.update(exit_code=code, driver_wall_s=round(time.time() - started, 1))
    try:
        if code != 0:
            raise RuntimeError(f'autocal exited with {code}')
        manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
        if not (manifest.get('normal_completion') and manifest['status'] == 'complete'
                and any(line.startswith('M669 ') for line in manifest['applied_parameters'])):
            raise RuntimeError('calibration did not complete and apply its parameters')
        row['physics_sha256'] = manifest['physics_artifact']['sha256']
        truth_scene = scene if scene is not None else ROOT / catalogued_machine(machine)['scene']
        row.update(benchmark_metrics(dataset, ROOT, truth_mm=truth_mm, scene=truth_scene))
        data = json.loads(dataset.read_text())
        row['measurement_points'] = sum(len(sweep['data_points']) for sweep in data['sweeps'])
        row['sweep_groups_in_file'] = len(data['sweeps'])
        row['status'] = 'ok'
    except Exception as error:  # noqa: BLE001 - recorded, not hidden
        row.update(status='failed', reason=f'{type(error).__name__}: {error}'[:400])
    (directory / 'result.json').write_text(json.dumps(row, indent=1, default=str))
    print(json.dumps({key: row.get(key) for key in (
        'machine', 'variant', 'repeat', 'status', 'wall_s', 'driver_wall_s', 'accuracy_mm',
        'stop_reason', 'sweeps', 'measurement_points')}), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--machines', nargs='+', required=True)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--parallel', type=int, default=4)
    parser.add_argument('--timeout-min', type=float, default=120)
    parser.add_argument('--only', choices=['baseline', 'candidate'])
    args = parser.parse_args()
    for machine in args.machines:
        assert machine in BENCHMARK_SCENARIOS or catalogued_machine(machine), machine
    args.out.mkdir(parents=True, exist_ok=True)
    variants = [('baseline', args.baseline), ('candidate', args.candidate)]
    jobs = [(machine, label, addon, args.out, repeat, args.timeout_min * 60)
            for repeat in range(1, args.repeat + 1) for machine in args.machines
            for label, addon in variants if args.only is None or label == args.only]
    with ThreadPoolExecutor(max_workers=args.parallel) as pool:
        rows = list(pool.map(lambda job: run_one(*job), jobs))
    (args.out / 'summary.json').write_text(json.dumps(rows, indent=1, default=str))
    if any(row['status'] != 'ok' for row in rows):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
