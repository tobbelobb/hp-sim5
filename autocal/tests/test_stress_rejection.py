"""Finite-servo CI exceptions require positive evidence from the final measurement."""
import json
from types import SimpleNamespace

import pytest

from autocal.tests import test_autocal_benchmark as benchmark
from autocal.tools import benchmark_history as history
from scripts import autocal_benchmark_ci as ci

HP3 = 'hangprinter_3_hyst_stickslip'
HP5R = 'hangprinter_5_pulley_reduced_hyst_stickslip'


def recording(folder, machine=HP3):
    folder.mkdir(exist_ok=True, parents=True)
    source = folder / 'sweeps.headless'
    (source / 'vsd/sys').mkdir(parents=True)
    manifest = dict(status='failed', normal_completion=False, machine_type=history.base_machine(machine),
                    settings=dict(closedLoopMotorsEnabled=True, closedLoopServoSpeedup=1),
                    stop_reason='joint-budget-exhausted', exit_code=2, physics_returncode=0, kept_alive=False)
    (source / 'manifest.json').write_text(json.dumps(manifest))
    state = dict(stage='failed', reason='Measurement budget exhausted without a validated joint fit')
    (folder / 'sweeps.bootstrap_state.json').write_text(json.dumps(state))
    sweeps = []
    for i in range(1, 9):
        # A recoverable acquisition rejection costs one attempt, but contributes no path.
        attempt = dict(sweeps=[], acquisition_rejections=[{}]) if i == 2 else dict(sweeps=[dict(data_points=[i])])
        (folder / f'sweeps.joint_{i}.json').write_text(json.dumps(attempt))
        sweeps.extend(attempt['sweeps'])
    (folder / 'sweeps.rough_bootstrap.json').write_text(json.dumps(dict(sweeps=[dict(data_points=[0])])))
    dataset = folder / 'sweeps.json'
    dataset.write_text(json.dumps(dict(sweeps=sweeps)))
    truth = dict(A=[0., -1900., -280.], B=[1600., 950., -280.], C=[-1600., 950., -280.])
    if machine == HP5R:
        truth['D'] = [-1900., 0., -280.]
    truth['I'] = [0., 0., 1900.]
    anchors = [p.copy() for p in truth.values()]
    anchors[0][2] += .6 if machine == HP3 else .84
    checks = dict(accepted=False, failed_checks=['geometry uncertainty'], points=8, sweeps=8, profiled_paths=7,
                  max_std_mm=1.049 if machine == HP3 else 1.635, inlier_fraction=1., effective_extension_scale=1.,
                  max_fold_std_mm=2., max_shift_mm=1., path_shifts_mm=[1.] * 8,
                  max_path_error_mm=.055, path_errors_mm=[.055] * 8)
    fit = dict(event='joint_fit', checks=checks, anchors=anchors)
    log = folder / 'sweeps.full_auto_log.jsonl'
    log.write_text(json.dumps(fit) + '\n')
    return SimpleNamespace(dataset=dataset, manifest=manifest, truth=truth, log=log, fit=fit, checks=checks)


def verify(case, machine=HP3):
    case.log.write_text(json.dumps(case.fit) + '\n')
    return benchmark.verify_stress_rejection(machine, case.dataset, case.manifest, case.truth)


@pytest.mark.parametrize('machine', [HP3, HP5R])
@pytest.mark.parametrize('metric', ['uncertainty', 'prediction', 'coordinate_error'])
def test_rejected_fit_regression_fails_independently(tmp_path, machine, metric):
    case = recording(tmp_path, machine)
    assert verify(case, machine)['status'] == 'rejected'
    worse = history.REJECTION_LIMITS_MM[machine][metric] + .001
    if metric == 'uncertainty':
        case.checks['max_std_mm'] = worse
    elif metric == 'prediction':
        case.checks['max_path_error_mm'] = case.checks['path_errors_mm'][0] = worse
    else:
        case.fit['anchors'][0][2] = case.truth['A'][2] + worse
    with pytest.raises(AssertionError):
        verify(case, machine)


@pytest.mark.parametrize('change', [
    dict(exit_code=1), dict(normal_completion=True), dict(status='complete'), dict(stop_reason='bootstrap-collection-failed'),
    dict(error='simulation failed'), dict(service_error='failed'), dict(recording_error='failed'),
    dict(physics_returncode=1), dict(applied_parameters=['M669 A0:0:0']), dict(saved_parameters_permanent=True),
    dict(save_parameters_reply=''), dict(apply_parameter_replies={}), dict(firmware_final={'M669': 'changed'}),
    dict(settings=dict(closedLoopMotorsEnabled=True, closedLoopServoSpeedup='perfect')),
])
def test_manifest_cannot_hide_failures_or_writes(tmp_path, change):
    case = recording(tmp_path)
    case.manifest.update(change)
    with pytest.raises(AssertionError):
        verify(case)


@pytest.mark.parametrize('change', [
    dict(accepted=True), dict(failed_checks=[]), dict(failed_checks=['geometry uncertainty', 'path prediction']),
    dict(inlier_fraction=.89), dict(max_fold_std_mm=3.1), dict(effective_extension_scale=2.3),
    dict(max_shift_mm=2.1, path_shifts_mm=[2.1] * 8), dict(path_errors_mm=[.4] * 8),
    dict(max_std_mm=1.), dict(max_std_mm=float('inf')), dict(rms_mm=float('nan')), dict(profiled_paths=6),
])
def test_final_checks_must_agree_with_rejection(tmp_path, change):
    case = recording(tmp_path)
    case.checks.update(change)
    with pytest.raises((AssertionError, ValueError)):
        verify(case)


@pytest.mark.parametrize('problem', ['missing', 'ninth', 'stale', 'deferred', 'nan', 'saved', 'ordinary'])
def test_final_fit_must_be_current_finite_unapplied_and_in_scope(tmp_path, problem):
    case = recording(tmp_path)
    if problem == 'missing':
        (tmp_path / 'sweeps.joint_3.json').unlink()
    elif problem == 'ninth':
        (tmp_path / 'sweeps.joint_9.json').touch()
    elif problem == 'stale':
        (tmp_path / 'sweeps.joint_8.json').write_text('{"sweeps": [], "acquisition_rejections": [{}]}')
    elif problem == 'deferred':
        case.fit['event'] = 'joint_fit_deferred'
    elif problem == 'nan':
        case.fit['anchors'][0][0] = float('nan')
    elif problem == 'saved':
        (tmp_path / 'sweeps.headless/vsd/sys/config-override.g').touch()
    with pytest.raises((AssertionError, ValueError, FileNotFoundError)):
        verify(case, 'hangprinter_3' if problem == 'ordinary' else HP3)


@pytest.mark.parametrize('machine', [HP3, HP5R])
@pytest.mark.parametrize('print_status', ['passed', 'rejected', 'infrastructure-error'])
def test_independent_print_and_history_after_rejection(tmp_path, monkeypatch, machine, print_status):
    case = recording(tmp_path / machine, machine)
    output = tmp_path / 'results'
    monkeypatch.setenv('AUTOCAL_BENCHMARK_OUTPUT', str(output))
    monkeypatch.setenv('AUTOCAL_FIRST_PRINT', '1')
    row = dict(machine=machine, measurement_id='test', github_run_id='4', commit='a' * 40, subject='test',
               fingerprint='b' * 64, observation_protocol='hardware-v1', date='2026-12-29T00:00:00Z')
    monkeypatch.setattr(benchmark, 'measurement', lambda *args, **kwargs: row.copy())
    monkeypatch.setattr(benchmark, 'dependency_environment', lambda _: {})
    monkeypatch.setattr(benchmark, 'prepare_benchmark_scene',
                        lambda *args: (history.base_machine(machine), None, case.truth))
    monkeypatch.setattr(benchmark, 'run_autocal', lambda *args, **kwargs: 2)
    monkeypatch.setattr(benchmark, 'benchmark_metrics', lambda *args, **kwargs: pytest.fail('scored an unapplied fit'))

    def first_print(name, folder):
        assert name == machine and folder == output / 'first-print' / f'{machine}-test'
        stop = 'joint-budget-exhausted' if print_status == 'rejected' else 'joint-validation'
        return dict(status=print_status, servo_tracking='perfect', stop_reason=stop)

    monkeypatch.setattr(benchmark, 'run_first_print', first_print)
    if print_status == 'infrastructure-error':
        with pytest.raises(AssertionError, match='infrastructure-error'):
            benchmark.run_benchmark(tmp_path, machine)
    else:
        benchmark.run_benchmark(tmp_path, machine)
    result, = history.read_results(output / f'{machine}.jsonl')
    assert result['status'] == 'rejected' and result['first_print']['status'] == print_status
    assert not set(history.METRICS).intersection(result)
    assert ci.completed(result) == (print_status != 'infrastructure-error')
    assert not ci.completed(dict(result, machine='hangprinter_3'))
    assert not ci.completed(dict(result, rejected_fit_mm={}))
    assert not ci.completed(dict(result, first_print={}))
    assert not ci.completed(dict(result, first_print=dict(status='failed', servo_tracking='perfect')))
    assert 'Finite-servo calibration rejected' in ' '.join(ci.review_measurement(result, []))
    text = history.markdown_summary([result])
    assert '0/1' in text and 'rejected' in text and 'unapplied fit' in text
    # Successful exits must still verify application, even on a stress fixture.
    monkeypatch.setattr(benchmark, 'run_autocal', lambda *args, **kwargs: 0)
    with pytest.raises(AssertionError):
        benchmark.run_benchmark(tmp_path, machine)
    assert history.read_results(output / f'{machine}.jsonl')[0]['status'] == 'failed'


def test_ci_requires_verified_result_and_a_clean_test_process(tmp_path, monkeypatch):
    result = dict(verify(recording(tmp_path / 'case')), machine=HP3, commit='a' * 40,
                  first_print=dict(status='rejected', servo_tracking='perfect', stop_reason='joint-budget-exhausted'))
    monkeypatch.setenv('GITHUB_STEP_SUMMARY', str(tmp_path / 'summary'))
    monkeypatch.setenv('BUILD_OUTCOME', 'success')
    destination = tmp_path / HP3 / f'{HP3}.jsonl'

    def run(*args, **kwargs):
        destination.write_text(history.results_text([result]))
        return SimpleNamespace(returncode=code)

    monkeypatch.setattr(ci.subprocess, 'run', run)
    code = 0
    assert ci.run_benchmark(HP3, tmp_path) == 0
    code = 1
    assert ci.run_benchmark(HP3, tmp_path) == 1
    code = 0
    result['rejected_fit_mm']['uncertainty'] = 1.1
    assert ci.run_benchmark(HP3, tmp_path) == 1
