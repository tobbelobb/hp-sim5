"""Full headless autocal benchmarks. Opt in with pytest -m heavy."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import numpy as np
import pytest

from autocal._autocal_common import catalogued_machine
from autocal.design import MAX_PATH_ERROR_MM
from autocal.pose_fit import dataset_line_lengths, dataset_stretch
from autocal.sweep_strategy import JOINT_ATTEMPTS, MIN_PROFILED_PATHS, STABLE_STEP_MM
from autocal.tools.autocal_benchmark import benchmark_metrics, scoring_recording
from autocal.tools.benchmark_history import (
    REJECTION_LIMITS_MM, ROOT, base_machine, dependency_environment, git, measurement,
    prepare_benchmark_scene, results_text, run_autocal, verified_rejection,
)
from autocal.tools.imperfect_machine import convention_frame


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


def verify_stress_rejection(machine, dataset, manifest, truth_mm):
    """Score only a completed finite-servo budget rejection. Never feed truth back to the fit."""
    assert machine in REJECTION_LIMITS_MM
    assert JOINT_ATTEMPTS == 8 and STABLE_STEP_MM == 1
    assert manifest['machine_type'] == base_machine(machine)
    assert manifest['settings']['closedLoopMotorsEnabled'] is True
    assert manifest['settings']['closedLoopServoSpeedup'] == 1
    assert manifest['status'] == 'failed' and manifest['normal_completion'] is False
    assert manifest['stop_reason'] == 'joint-budget-exhausted' and manifest['exit_code'] == 2
    assert manifest['physics_returncode'] == 0 and manifest['kept_alive'] is False
    assert not any(v for k, v in manifest.items() if k == 'error' or k.endswith('_error'))
    assert not manifest.get('applied_parameters') and not manifest.get('saved_parameters_permanent')
    writes = {'apply_parameter_replies', 'save_parameters_reply', 'config_override_file', 'firmware_final'}
    assert writes.isdisjoint(manifest)
    sys_dir = dataset.with_suffix('.headless') / 'vsd/sys'
    assert sys_dir.is_dir() and not (sys_dir / 'config-override.g').exists()

    # A missing acquisition, a deferred final fit or an old fit followed by a
    # failed last path cannot establish why this run rejected.
    state = json.loads(dataset.with_suffix('.bootstrap_state.json').read_text())
    assert state['stage'] == 'failed'
    assert state['reason'] == 'Measurement budget exhausted without a validated joint fit'
    attempts = [json.loads(dataset.with_suffix(f'.joint_{n}.json').read_text())
                for n in range(1, JOINT_ATTEMPTS + 1)]
    assert not dataset.with_suffix(f'.joint_{JOINT_ATTEMPTS + 1}.json').exists()
    assert all(a['sweeps'] or a.get('acquisition_rejections') for a in attempts)
    assert attempts[-1]['sweeps']
    profiles = json.loads(dataset.read_text())['sweeps']
    assert [s['data_points'] for s in profiles] == [s['data_points'] for a in attempts for s in a['sweeps']]
    events = [json.loads(line) for line in dataset.with_suffix('.full_auto_log.jsonl').read_text().splitlines()]
    assert all(e['event'] == 'joint_fit_deferred' or
               (e['event'] == 'joint_fit' and e['checks']['accepted'] is False) for e in events)
    fit = events[-1]
    assert fit['event'] == 'joint_fit'
    json.dumps(fit, allow_nan=False)  # Includes diagnostics and all fitted coordinates.
    checks = fit['checks']
    assert checks['failed_checks'] == ['geometry uncertainty']
    assert checks['profiled_paths'] == len(profiles) >= MIN_PROFILED_PATHS
    rough = json.loads(dataset.with_suffix('.rough_bootstrap.json').read_text())['sweeps']
    assert checks['sweeps'] == len(rough) + len(profiles)
    assert len(checks['path_shifts_mm']) == len(checks['path_errors_mm']) == checks['sweeps']
    assert checks['points'] == sum(len(s['data_points']) for s in rough + profiles) > 0
    assert .9 <= checks['inlier_fraction'] <= 1
    assert 0 <= checks['max_fold_std_mm'] <= 3 * STABLE_STEP_MM
    assert 0 <= checks['max_shift_mm'] == max(checks['path_shifts_mm']) <= 2 * STABLE_STEP_MM
    assert 0 <= checks['max_path_error_mm'] == max(checks['path_errors_mm']) <= MAX_PATH_ERROR_MM
    assert .45 <= checks['effective_extension_scale'] <= 2.2

    # Same coordinate convention as benchmark_metrics, using the *unapplied* anchors.
    anchors = np.asarray(fit['anchors'], dtype=float)
    truth = np.asarray(list(truth_mm.values()), dtype=float)
    assert anchors.shape == truth.shape == (5 if machine.startswith('hangprinter_5_') else 4, 3)
    assert np.isfinite(anchors).all() and np.isfinite(truth).all()
    error = np.max(np.abs(convention_frame(anchors)[0] - convention_frame(truth)[0]))
    metrics = dict(uncertainty=checks['max_std_mm'], prediction=checks['max_path_error_mm'],
                   coordinate_error=float(error))
    result = dict(status='rejected', attempts=len(attempts), stop_reason=manifest['stop_reason'],
                  failed_checks=checks['failed_checks'], rejected_fit_mm=metrics)
    assert verified_rejection(dict(machine=machine, **result)), (metrics, REJECTION_LIMITS_MM[machine])
    return result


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
        assert result == 0 or (result == 2 and machine in REJECTION_LIMITS_MM), log.read_text(errors='replace')[-4000:]
        manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
        row['artifacts'] = {key: manifest[key] for key in ('rrf_sha256', 'physics_artifact') if key in manifest}
        if result == 2:
            row.update(verify_stress_rejection(machine, dataset, manifest, truth_mm))
        else:
            verify(dataset)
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
            fields = ('accuracy_mm', 'total_sim_s', 'rejected_fit_mm')
            print(machine, row['status'], {key: row[key] for key in fields if key in row})
        diagnostics = output / 'diagnostics' / log.stem
        headless = dataset.with_suffix('.headless')
        # Preserve the final dataset, individual acquisitions, and points streamed
        # before a collector could write its dataset.
        sweep_files = dataset.parent.glob(f'{dataset.stem}.*')
        sweep_data = [path for path in sweep_files
                      if path.suffix == '.json' or path.name.endswith('.partial-points.jsonl')]
        for source in (headless / 'manifest.json', headless / 'physics.log', headless / 'rrf.log', headless / 'build.log',
                       dataset.with_suffix('.full_auto.log'), dataset.with_suffix('.full_auto_log.jsonl'),
                       headless / 'vsd/sys/config-override.g',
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
