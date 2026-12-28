"""Full headless autocal benchmarks. Opt in with pytest -m heavy."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np
import pytest

from autocal._autocal_common import catalogued_machine
from autocal.pose_fit import dataset_line_lengths, dataset_stretch
from autocal.tools.autocal_benchmark import benchmark_metrics, scoring_recording
from autocal.tools.benchmark_history import (
    ROOT, dependency_environment, git, measurement, prepare_benchmark_scene, results_text, run_autocal,
)


def verify_extra_sensor_run(dataset):
    manifest = verify_applied_calibration(dataset)
    assert set(manifest['firmware_final']) == {'M669', 'M666'}
    data = json.loads(dataset.read_text())
    points, accepted = verify_extra_sensor_dataset(data)
    assert all(sweep['metadata']['sensor_force_profile'] for sweep in data['sweeps'])
    for service in manifest['owned_services']:
        with pytest.raises(ProcessLookupError):
            os.kill(service['pid'], 0)
    return dict(points=points, accepted=accepted,
                stop_reason=manifest['stop_reason'], simulated_s=manifest['simulated_s'])


def verify_extra_sensor_dataset(data):
    assert data['config']['extra_sensors_enabled']
    points = [point for sweep in data['sweeps'] for point in sweep['data_points']]
    extras = [extra for point in points for extra in point.get('extra_sensor_ranges', [])]
    assert len(extras) == len(points)
    assert any(extra['accepted'] for extra in extras)
    assert all(extra['force_n'] > data['config']['force_tuning']['force_low_n'] for extra in extras)
    assert all(np.isfinite(extra['length_mu_mm']) for extra in extras)
    lengths = dataset_line_lengths(data)['lengths_mm']
    assert np.isfinite(lengths).sum() == 4 * len(points) + sum(extra['accepted'] for extra in extras)
    assert dataset_stretch(data) is not None
    assert all(point.get('extra_sensor_ranges') for point in data['sweeps'][0]['data_points'])
    for sweep in data['sweeps']:
        for point in sweep['data_points']:
            for extra in point['extra_sensor_ranges']:
                assert extra['anchor'] not in [*sweep['fixed_anchors'], sweep['drive_anchor'], sweep['sensor_anchor']]
    return len(points), sum(extra['accepted'] for extra in extras)


def verify_applied_calibration(dataset):
    manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
    assert manifest['normal_completion'] and manifest['status'] == 'complete'
    assert manifest['stop_reason'] == 'joint-validation'
    combined, options = scoring_recording(dataset)
    assert options is not None
    assert len(combined['sweeps']) > len(json.loads(dataset.read_text())['sweeps'])
    assert any(command.startswith('M669 ') for command in manifest['applied_parameters'])
    assert manifest['saved_parameters_permanent']
    assert set(manifest['firmware_final']) >= {'M669', 'M666'}
    return manifest


def run_benchmark(tmp_path, machine, verify=verify_applied_calibration):
    dataset = tmp_path / machine / 'sweeps.json'
    output = Path(os.environ.get('AUTOCAL_BENCHMARK_OUTPUT', ROOT / 'output/autocal-benchmark'))
    output.mkdir(parents=True, exist_ok=True)
    row = measurement(git('rev-parse', 'HEAD'), machine, ci=True)
    log = output / f'{machine}-{row["measurement_id"].replace(":", "-")}.log'
    first_print = os.environ.get('AUTOCAL_FIRST_PRINT') == '1'
    try:
        row['environment'] = dependency_environment((ROOT / 'node_modules').resolve())
        base, scene, truth_mm = prepare_benchmark_scene(machine, dataset.parent, ROOT)
        default = catalogued_machine(base).get('autocal_scene')
        use_default_scene = default and scene == ROOT / default
        override = {'scene': scene} if scene is not None and not use_default_scene else {}
        if os.environ.get('AUTOCAL_BENCHMARK_PREBUILT') == '1':
            override['prebuilt'] = True
        result = run_autocal(base, dataset, ROOT, log, timeout_s=55 * 60, **override)
        assert result == 0, log.read_text(errors='replace')[-4000:]
        verify(dataset)
        manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
        row['artifacts'] = {key: manifest[key] for key in ('rrf_sha256', 'physics_artifact') if key in manifest}
        # The scene autocal ran against is the truth for the line stiffness it applies.
        truth_scene = scene if scene is not None else ROOT / catalogued_machine(machine)['scene']
        metrics = benchmark_metrics(dataset, ROOT, truth_mm=truth_mm, scene=truth_scene)
        row.update(metrics, status='ok')
    except Exception as error:
        status = 'timeout' if isinstance(error, subprocess.TimeoutExpired) else 'failed'
        details = log.read_text(errors='replace')[-4000:] if log.exists() else ''
        if 'physics step budget exhausted' in details.lower():
            status = 'step-cap'
        row.update(status=status, reason=str(error).splitlines()[0][:400] if str(error) else type(error).__name__)
        raise
    finally:
        if 'status' in row:
            name = f'{machine}.jsonl' if row['github_run_id'] else f'{row["measurement_id"]}.jsonl'
            (output / name).write_text(results_text([row]))
            print(machine, row['status'], {key: row[key] for key in ('accuracy_mm', 'total_sim_s') if key in row})
        diagnostics = output / 'diagnostics' / log.stem
        headless = dataset.with_suffix('.headless')
        # Preserve the final dataset, individual acquisitions, and points streamed
        # before a collector could write its dataset.
        sweep_files = dataset.parent.glob(f'{dataset.stem}.*')
        sweep_data = [path for path in sweep_files
                      if path.suffix == '.json' or path.name.endswith('.partial-points.jsonl')]
        for source in (headless / 'manifest.json', headless / 'physics.log', headless / 'rrf.log', headless / 'build.log',
                       dataset.with_suffix('.full_auto.log'), dataset.with_suffix('.full_auto_log.jsonl'),
                       *sweep_data):
            if source.is_file():
                diagnostics.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, diagnostics / source.name)
    if first_print:
        # A finite-servo checkpoint is not a valid starting state for the
        # perfect-tracking benchmark. Only share the built executables.
        row['first_print'] = dict(status='infrastructure-error')
        try:
            row['first_print'] = run_first_print(machine, output / 'first-print' / log.stem)
        finally:
            (output / name).write_text(results_text([row]))
        print(machine, 'first print', row['first_print'])
        assert row['first_print']['status'] != 'infrastructure-error', row['first_print']


def run_first_print(machine, folder):
    from autocal.tools.first_print import DEFAULT_LIMITS, SERVO_TRACKING, run_case, write

    folder.mkdir(parents=True, exist_ok=True)
    case = dict(machine=machine, seed=None, half_width_mm=75)
    result = run_case(folder, case, ['print'], ['calibrated'], DEFAULT_LIMITS,
                      prebuilt=os.environ.get('AUTOCAL_BENCHMARK_PREBUILT') == '1')
    write(folder / 'result.json', result)
    summary = dict(status=result['status'], servo_tracking=SERVO_TRACKING, stop_reason=result.get('stop_reason'))
    if not result['accepted'] or 'runs' not in result:
        return dict(summary, reason=result.get('reason'))
    report = json.loads((folder / 'first-print.json').read_text())
    trial = report['runs']['print/calibrated']
    summary.update(homing=report['homing'], align_bed=report['align_bed'], calibration_tracking=report['calibration_tracking'],
                   failures=trial.get('failures', []), reason=trial.get('reason'))
    if scores := trial.get('metrics'):
        summary.update(path_p95_mm=scores['path']['p95_mm'], dimension_max_mm=scores['dimensions']['max_mm'],
                       time_to_ready_s=trial['time_to_ready_s'])
    return summary


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_hangprinter_3(tmp_path):
    run_benchmark(tmp_path, 'hangprinter_3')


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_hangprinter_4(tmp_path):
    run_benchmark(tmp_path, 'hangprinter_4')


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_hangprinter_5(tmp_path):
    run_benchmark(tmp_path, 'hangprinter_5', verify_extra_sensor_run)


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_hangprinter_5_pulley_reduced(tmp_path):
    run_benchmark(tmp_path, 'hangprinter_5_pulley_reduced', verify_extra_sensor_run)


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_hangprinter_3_hyst_stickslip(tmp_path):
    run_benchmark(tmp_path, 'hangprinter_3_hyst_stickslip')


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_hangprinter_5_pulley_reduced_hyst_stickslip(tmp_path):
    run_benchmark(tmp_path, 'hangprinter_5_pulley_reduced_hyst_stickslip', verify_extra_sensor_run)


@pytest.mark.slow
@pytest.mark.heavy
def test_benchmark_slideprinter(tmp_path):
    run_benchmark(tmp_path, 'slideprinter')
