import json
import subprocess
import tarfile

import pytest

from autocal.tests import test_autocal_benchmark as benchmark
from autocal.tools import benchmark_history as history
from scripts import autocal_benchmark_ci as ci
from scripts import backfill_autocal_parameters as backfill


def test_joint_benchmark_reads_the_paired_hp5_capture(tmp_path):
    archive = history.ROOT / 'research/output/session-2026-12-13-joint-default/evidence/runs.tar.xz'
    prefix = 'release/hangprinter_5/'
    names = {'sweeps.json', 'sweeps.rough_bootstrap.json', 'sweeps.bootstrap_state.json',
             'sweeps.headless/manifest.json'}
    with tarfile.open(archive, 'r|xz') as recording:
        for member in recording:
            relative = member.name.removeprefix(prefix)
            if member.name.startswith(prefix) and relative in names:
                target = tmp_path / relative
                target.parent.mkdir(exist_ok=True)
                target.write_bytes(recording.extractfile(member).read())
    dataset = tmp_path / 'sweeps.json'
    assert benchmark.verify_applied_calibration(dataset)['saved_parameters_permanent']
    combined, _ = benchmark.scoring_recording(dataset)
    points, accepted = benchmark.verify_extra_sensor_dataset(combined)
    assert points == 56 and accepted > 0
    dataset.with_suffix('.rough_bootstrap.json').unlink()
    with pytest.raises(ValueError, match='Invalid completed bootstrap'):
        benchmark.verify_applied_calibration(dataset)


def test_regression_thresholds_and_median():
    old = dict(accuracy_mm=0.99, convergence_sim_s=100, total_sim_s=100, precision_mm=4)
    current = dict(accuracy_mm=1.01, convergence_sim_s=None, total_sim_s=105, precision_mm=4.3)
    findings = history.regressions(old, current)
    assert set(findings) == {'accuracy_mm', 'convergence_sim_s'}
    assert '1 mm target' in findings['accuracy_mm']
    assert set(history.regressions(old, dict(current, total_sim_s=106, precision_mm=4.5))) == set(history.METRICS)
    assert history.metric_medians([old, current, current]) == current


def test_collector_bootstraps_and_preserves_repeats(tmp_path, monkeypatch, capsys):
    monkeypatch.delenv('GITHUB_RUN_ID', raising=False)
    monkeypatch.delenv('GITHUB_RUN_ATTEMPT', raising=False)
    root = tmp_path / 'source'
    root.mkdir()
    monkeypatch.setattr(history, 'ROOT', root)
    monkeypatch.setattr(ci, 'ROOT', root)
    contributions = root / 'backfill' / 'results.jsonl'
    monkeypatch.setattr(ci, 'BACKFILL_DIR', contributions.parent)

    def git(*args):
        return history.git(*args, cwd=root)

    git('init', '--quiet')
    git('config', 'user.name', 'Test')
    git('config', 'user.email', 'test@example.com')
    remote = tmp_path / 'remote.git'
    git('init', '--quiet', '--bare', str(remote))
    history.git('config', 'uploadpack.allowFilter', 'true', cwd=remote)
    git('remote', 'add', 'origin', str(remote))
    scorer = root / 'autocal/tools/autocal_benchmark.py'
    scorer.parent.mkdir(parents=True)
    scorer.write_text('# scorer\n')
    entry = root / 'autocal/autocal.py'
    entry.write_text('pass\n')
    catalog = root / history.CATALOG
    catalog.parent.mkdir()
    catalog.write_text(json.dumps({'machines': [], 'scenes': {'hp3': {'physics_substeps': 1}}}))
    git('add', '.')
    git('commit', '-qm', 'Baseline')
    first = git('rev-parse', 'HEAD')
    machine = history.MACHINES[0]
    old = dict(history.measurement(first, machine), status='ok', accuracy_mm=0.95, total_sim_s=100)
    history.write_results(contributions, [dict(old, commit=first[:12])])
    artifacts = tmp_path / 'artifacts'
    ci.collect(artifacts)
    parent, archived = ci.remote_history()
    assert archived == [old]
    assert git('ls-tree', '--name-only', parent).splitlines() == ['by-fingerprint.md', 'results.jsonl', 'summary.md']

    catalog.write_text(json.dumps({'machines': [], 'scenes': {'hp3': {'physics_substeps': 2}}}))
    git('commit', '-qam', 'Changed inputs')
    second = git('rev-parse', 'HEAD')
    monkeypatch.setenv('GITHUB_RUN_ID', '42')
    monkeypatch.setenv('GITHUB_RUN_ATTEMPT', '1')
    new = dict(history.measurement(second, machine, ci=True), status='ok', accuracy_mm=1.1, total_sim_s=108)
    assert ci.should_run(new, archived, first)
    legacy = history.fingerprint(first, machine, 1)
    assert legacy == history.fingerprint(second, machine, 1)
    assert old['fingerprint'] != new['fingerprint']
    legacy_row = dict(old, fingerprint=legacy)
    del legacy_row['fingerprint_version']
    list(history.verified_results([legacy_row]))
    failure = dict(new, measurement_id='ci:42:2:hangprinter_3', status='timeout', recorded_at='9999')

    monkeypatch.delenv('GITHUB_RUN_ID')
    repeat = dict(history.measurement(second, machine, repeat=2), status='ok', accuracy_mm=1.15, total_sim_s=112)
    git('push', '-q', 'origin', 'HEAD:refs/heads/main')
    shallow = tmp_path / 'shallow'
    git('clone', '-q', '--depth=1', '--branch=main', remote.as_uri(), str(shallow))
    root = shallow
    monkeypatch.setattr(history, 'ROOT', root)
    monkeypatch.setattr(ci, 'ROOT', root)
    monkeypatch.setattr(ci, 'BACKFILL_DIR', root / 'backfill')
    git('config', 'user.name', 'Test')
    git('config', 'user.email', 'test@example.com')
    history.write_results(ci.BACKFILL_DIR / 'results.jsonl', [dict(old, commit=first[:12]), repeat])
    retry = dict(old, measurement_id='legacy-retry', status='retry')
    history.write_results(ci.BACKFILL_DIR / 'retry.jsonl', [dict(retry, commit=first[:12]),
                                                            dict(retry, commit='0' * 40)])
    assert git('rev-parse', '--is-shallow-repository') == 'true'
    assert '1 mm target' in '\n'.join(ci.review_measurement(new, ci.remote_history()[1]))

    single_artifact = tmp_path / 'single-artifact'
    history.write_results(single_artifact / 'result.jsonl', [new])
    ci.collect(single_artifact)
    assert new in ci.remote_history()[1]

    history.write_results(artifacts / 'original' / 'result.jsonl', [new])
    diagnostic = artifacts / 'original' / 'diagnostics' / 'sweeps.full_auto_log.jsonl'
    diagnostic.parent.mkdir()
    diagnostic.write_text('{"event": "summary"}\n')
    history.write_results(artifacts / 'rerun' / 'result.jsonl', [failure])
    ci.collect(artifacts)
    assert git('rev-parse', '--is-shallow-repository') == 'false'
    tip, archived = ci.remote_history()
    assert {row['measurement_id'] for row in archived} == {r['measurement_id'] for r in (old, new, repeat, failure, retry)}
    assert '2/3' in git('show', f'{tip}:summary.md')
    assert '1 mm target' in '\n'.join(ci.review_measurement(new, archived))
    assert '::warning::' in capsys.readouterr().out
    mixed = dict(new, environment={'python': '3.12.1'})
    assert 'exploratory' in '\n'.join(ci.review_measurement(mixed, archived))
    ci.collect(artifacts)
    assert ci.remote_history()[0] == tip
    assert not ci.should_run(new, [row for row in archived if row != failure], second)
    assert ci.should_run(new, archived, second)
    with pytest.raises(ValueError, match='Fingerprint mismatch'):
        list(history.verified_results([dict(new, fingerprint=old['fingerprint'])]))
    with pytest.raises(subprocess.CalledProcessError):
        list(history.verified_results([dict(new, commit='0' * 40)]))

    parent = second
    for path in ('autocal/tests/test_autocal_benchmark.py', 'package.json', '.github/workflows/nodejs.yml'):
        changed = root / path
        changed.parent.mkdir(parents=True, exist_ok=True)
        changed.write_text('changed execution input\n')
        git('add', path)
        git('commit', '-qm', f'Change {path}')
        commit = git('rev-parse', 'HEAD')
        candidate = history.measurement(commit, machine, ci=True)
        assert candidate['fingerprint'] == new['fingerprint']
        assert ci.should_run(candidate, archived, parent)
        parent = commit


def test_summary_keeps_a_reverted_input_at_its_commit():
    rows = [dict(commit=sha * 40, date=f'2026-11-0{i}', machine=history.MACHINES[0], fingerprint=fp,
                 status='ok', accuracy_mm=error, subject=subject)
            for i, (sha, fp, error, subject) in enumerate(
                [('a', 'X', 1, 'Initial'), ('b', 'Y', 2, 'Regression'), ('c', 'X', 1, 'Revert')], 1)]
    summary = history.markdown_summary(rows)
    assert summary.index('Revert') < summary.index('Regression') < summary.index('Initial')
    aggregates = history.markdown_summary(rows, by_fingerprint=True)
    assert '2/2' in aggregates
    assert 'Revert' not in aggregates
    for text in (summary, aggregates):
        assert {line.count('|') for line in text.splitlines() if line.startswith('|')} == {13}


def test_scorer_fingerprint_includes_imported_source(tmp_path):
    entry = tmp_path / history.SCORER_ENTRY
    entry.parent.mkdir(parents=True)
    entry.write_text('from autocal.pose_fit import score\n')
    imported = tmp_path / 'autocal/pose_fit.py'
    imported.write_text('score = 1\n')
    original = history.scorer_fingerprint(tmp_path)
    imported.write_text('score = 2\n')
    assert history.scorer_fingerprint(tmp_path) != original


def test_failed_benchmark_retains_available_diagnostics(tmp_path, monkeypatch):
    output = tmp_path / 'artifacts'
    monkeypatch.setenv('AUTOCAL_BENCHMARK_OUTPUT', str(output))
    monkeypatch.setattr(benchmark, 'measurement', lambda *args, **kwargs: {
        'measurement_id': 'simulation', 'github_run_id': '42',
    })
    monkeypatch.setattr(benchmark, 'dependency_environment', lambda _: {})
    files = ['manifest.json', 'physics.log', 'rrf.log', 'sweeps.full_auto.log', 'sweeps.full_auto_log.jsonl']

    def timed_out(machine, dataset, repo, log, timeout_s):
        headless = dataset.with_suffix('.headless')
        headless.mkdir(parents=True)
        for name in files[:3]:
            (headless / name).write_text(name)
        for name in files[3:]:
            (dataset.parent / name).write_text(name)
        raise subprocess.TimeoutExpired('autocal', timeout_s)

    monkeypatch.setattr(benchmark, 'run_autocal', timed_out)
    machine = history.MACHINES[0]
    with pytest.raises(subprocess.TimeoutExpired):
        benchmark.run_benchmark(tmp_path, machine)
    assert history.read_results(output / f'{machine}.jsonl')[0]['status'] == 'timeout'
    assert {path.name for path in (output / 'diagnostics').rglob('*') if path.is_file()} == set(files)


def test_impaired_benchmark_scenarios_prepare_fingerprint_and_score(tmp_path):
    from autocal.tools.autocal_benchmark import benchmark_metrics
    from autocal.tools.imperfect_machine import convention_frame

    # Nominal machine returns (machine, None, None) and keeps distinct fingerprint from scenarios.
    assert history.prepare_benchmark_scene('hangprinter_3', tmp_path / 'nom') == ('hangprinter_3', None, None)
    head = history.git('rev-parse', 'HEAD')
    fp_nom = history.fingerprint(head, 'hangprinter_3')
    fp_hp3_imp = history.fingerprint(head, 'hangprinter_3_hyst_stickslip')
    fp_hp5r_imp = history.fingerprint(head, 'hangprinter_5_pulley_reduced_hyst_stickslip')
    assert fp_hp3_imp != fp_nom
    assert fp_hp5r_imp != history.fingerprint(head, 'hangprinter_5_pulley_reduced')

    for scenario, expect_bearing in [
        ('hangprinter_3_hyst_stickslip', False),
        ('hangprinter_5_pulley_reduced_hyst_stickslip', True),
    ]:
        base, scene_path, truth = history.prepare_benchmark_scene(scenario, tmp_path / scenario)
        assert base == history.BENCHMARK_SCENARIOS[scenario]['base_machine']
        assert scene_path is not None and scene_path.is_file()
        txt = scene_path.read_text()
        assert 'cablePath:hysteresisFraction = 0.35' in txt
        slope = json.loads((history.ROOT / history.STRESS_SPOOL_FIXTURE).read_text())[scenario]
        assert f'cablePath:spoolRadialFlattening = {slope:.17g}' in txt
        assert 'cablePath:hysteresisRecoveryTime = 90' in txt
        assert 'stepper:stictionTorque' in txt
        assert 'stepper:stictionSpeed = 0.25' in txt
        if expect_bearing:
            assert 'bearing:frictionTorque = 0.002' in txt
        assert len(truth) == (4 if base == 'hangprinter_3' else 5)

    # Verify benchmark_metrics scores shifted-top-anchor fits in the print convention frame.
    _, _, truth = history.prepare_benchmark_scene('hangprinter_3_hyst_stickslip', tmp_path / 'score_case')
    truth_arr = [truth[k] for k in ('A', 'B', 'C', 'D')]
    truth_frame, _ = convention_frame(truth_arr)
    fitted_frame = truth_frame.copy()
    fitted_frame[3, 2] += 0.75
    m669_init = 'M669 A0:-1900:-280 B1645.45:950:-280 C-1645.45:950:-280 D0:0:1900'
    m669_final = 'M669 ' + ' '.join(f'{k}{v[0]:.4f}:{v[1]:.4f}:{v[2]:.4f}' for k, v in zip('ABCD', fitted_frame))
    ds_path = tmp_path / 'score_case' / 'sweeps.json'
    ds_path.write_text(json.dumps({'machine_type': 'hangprinter_3', 'num_anchors': 4, 'dimensions': 3, 'sweeps': []}))
    headless = ds_path.with_suffix('.headless')
    headless.mkdir()
    (headless / 'manifest.json').write_text(json.dumps({
        'simulated_s': 1234.0, 'wall_s': 100.0, 'stop_reason': 'stable-estimate',
        'firmware_initial': {'M669': m669_init}, 'firmware_final': {'M669': m669_final},
    }))
    ds_path.with_suffix('.full_auto_log.jsonl').write_text('')
    metrics = benchmark_metrics(ds_path, history.ROOT, truth_mm=truth)
    assert metrics['accuracy_mm'] == pytest.approx(0.75, abs=1e-3)


M669_TRUTH = 'A:0.00, -1900.00, -280.00\nB:1900.00, 0.00, -280.00\nC:0.00, 1900.00, -280.00\nD:-1900.00, 0.00, -280.00\nI:0.00, 0.00, 1900.00'
M669_FIT = 'A:0.00, -1899.00, -282.00\nB:1900.50, 0.00, -280.00\nC:0.00, 1900.00, -280.00\nD:-1900.00, 0.00, -280.00\nI:0.00, 0.00, 1903.00'


def test_backfill_recovers_legacy_archive_with_only_a_log(tmp_path, monkeypatch):
    row = dict(machine='hangprinter_5', commit='a' * 40, github_run_id='42',
               measurement_id='ci:42:1:hangprinter_5', accuracy_mm=0.83)
    target = tmp_path / 'artifacts' / '42-1-hangprinter_5'
    target.mkdir(parents=True)
    (target / 'hangprinter_5-ci-42-1-hangprinter_5.log').write_text(
        'Anchors (M669): M669 A0:-1900.83:-279.98 B1899.50:0:-279.98 '
        'C-0.06:1899.88:-279.98 D-1900.67:-0.03:-279.98 I0.16:0.11:1900.07\n')
    config = 'M669 A0:-1900:-280 B1900:0:-280 C0:1900:-280 D-1900:0:-280 I0:0:1900'
    monkeypatch.setattr(backfill, 'git', lambda *args: config)
    result, reason = backfill.enrich(row, tmp_path, None)
    assert reason is None
    assert result == {'anchor_errors_mm': {'A': [0, -0.83, 0.02], 'B': [-0.5, 0, 0.02],
                                          'C': [-0.06, -0.12, 0.02], 'D': [-0.67, -0.03, 0.02],
                                          'I': [0.16, 0.11, 0.07]}}
    assert 'does not reproduce accuracy_mm' in backfill.enrich(dict(row, accuracy_mm=2), tmp_path, None)[1]


def test_successful_benchmark_archive_can_be_read_by_backfill(tmp_path, monkeypatch):
    scratch = tmp_path / 'scratch'
    output = scratch / 'artifacts' / '42-1-hangprinter_5'
    monkeypatch.setenv('AUTOCAL_BENCHMARK_OUTPUT', str(output))
    row = dict(measurement_id='ci:42:1:hangprinter_5', github_run_id='42',
               machine='hangprinter_5', commit='a' * 40)
    monkeypatch.setattr(benchmark, 'measurement', lambda *args, **kwargs: row.copy())
    monkeypatch.setattr(benchmark, 'dependency_environment', lambda _: {})
    monkeypatch.setattr(benchmark, 'benchmark_metrics', lambda *args, **kwargs: {'accuracy_mm': 3})

    def run_autocal(machine, dataset, repo, log, timeout_s, **kwargs):
        manifest_path = dataset.with_suffix('.headless') / 'manifest.json'
        manifest_path.parent.mkdir(parents=True)
        manifest_path.write_text(json.dumps({'firmware_initial': {'M669': M669_TRUTH},
                                             'firmware_final': {'M669': M669_FIT}}))
        return 0

    monkeypatch.setattr(benchmark, 'run_autocal', run_autocal)
    benchmark.run_benchmark(tmp_path, row['machine'], verify=lambda _: None)
    archived = history.read_results(output / 'hangprinter_5.jsonl')[0]
    result, reason = backfill.enrich(archived, scratch, None)
    assert reason is None
    assert result['anchor_errors_mm']['I'] == [0, 0, 3]


def test_backfill_recovers_an_original_local_run_without_a_measurement_id(tmp_path):
    row = dict(machine='hangprinter_5', commit='a' * 40, date='2026-11-04T00:00:00+00:00',
               run_dir='runs/aaaaaaaaaaaa/hangprinter_5', accuracy_mm=3)
    manifest = tmp_path / row['run_dir'] / 'sweeps.headless' / 'manifest.json'
    manifest.parent.mkdir(parents=True)
    manifest.write_text(json.dumps({'firmware_initial': {'M669': M669_TRUTH},
                                    'firmware_final': {'M669': M669_FIT}}))
    result, reason = backfill.enrich(row, tmp_path, None, local_runs=tmp_path)
    assert reason is None
    assert result['anchor_errors_mm']['I'] == [0, 0, 3]
    enriched = dict(row, **result)
    assert history.measurement_identity(enriched) == history.measurement_identity(row)
    assert history.merge_results([enriched], [row]) == [enriched]


def test_parameter_errors_cover_each_anchor_and_applied_stiffness():
    from autocal.tools.autocal_benchmark import parameter_errors, scene_stiffness_n
    result = parameter_errors(M669_TRUTH, M669_FIT, applied=['M669 A0:-1899:-282', 'M666 S18000.0'],
                              truth_stiffness_n=20000.0)
    assert result['anchor_errors_mm'] == {'A': [0.0, 1.0, -2.0], 'B': [0.5, 0.0, 0.0], 'C': [0.0, 0.0, 0.0],
                                          'D': [0.0, 0.0, 0.0], 'I': [0.0, 0.0, 3.0]}
    assert result['line_stiffness'] == dict(fitted_n=18000.0, truth_n=20000.0, error_pct=-10.0)
    # S left at its configured value is not an estimate.
    assert 'line_stiffness' not in parameter_errors(M669_TRUTH, M669_FIT, applied=['M669 A0:0:0'],
                                                    truth_stiffness_n=20000.0)
    scene = 'custom double cablePath:stiffnessPerUnitLength = 20000.0\n' * 2
    assert scene_stiffness_n(scene) == 20000.0
    assert scene_stiffness_n(scene + 'custom double cablePath:stiffnessPerUnitLength = 18000\n') is None


def test_planar_benchmark_compares_firmware_readback_with_scene_anchors(tmp_path, monkeypatch):
    base, scene, truth = history.prepare_benchmark_scene('slideprinter', tmp_path)
    assert base == 'slideprinter'
    assert truth == {'A': [0, -2037], 'B': [1719, 982], 'C': [-1588, 1073]}
    dataset = tmp_path / 'sweeps.json'
    dataset.write_text(json.dumps({'machine_type': base, 'num_anchors': 3, 'dimensions': 2, 'sweeps': []}))
    headless = dataset.with_suffix('.headless')
    headless.mkdir()
    initial = 'A:0, -1900, 0\nB:1645.45, 950, 0\nC:-1645.45, 950, 0'
    final = 'A:0, -2037.5, 0\nB:1719.3, 982, 0\nC:-1588, 1072.6, 0'
    (headless / 'manifest.json').write_text(json.dumps(dict(
        simulated_s=80, wall_s=10, stop_reason='joint-validation',
        firmware_initial={'M669': initial}, firmware_final={'M669': final},
    )))
    dataset.with_suffix('.full_auto_log.jsonl').write_text('')

    def assert_planar_seed(data, seed, *, joint_options):
        assert seed.shape == (3, 2)
        return 0.1

    from autocal.tools import autocal_benchmark
    monkeypatch.setattr(autocal_benchmark, 'split_fit_difference_mm', assert_planar_seed)
    metrics = autocal_benchmark.benchmark_metrics(dataset, history.ROOT, truth_mm=truth, scene=scene)
    assert metrics['accuracy_mm'] == pytest.approx(0.5)
    assert metrics['anchor_errors_mm'] == {'A': [0, -0.5], 'B': [0.3, 0], 'C': [0, -0.4]}
    assert metrics['total_sim_s'] == 80


def test_legacy_point_fit_reports_anchor_error_without_a_rejection_verdict(monkeypatch):
    from autocal.tools import robustness_benchmark

    machine = 'hangprinter_3'
    monkeypatch.setattr(robustness_benchmark, 'fit_recorded',
                        lambda _: {'anchors': robustness_benchmark.TRUTH[machine]})
    result = robustness_benchmark.measure(machine, 'disturbed')
    assert result['max_anchor_error_mm'] == 0.0
    assert result['accepted'] is None
    assert 'did not report rejected points' in result['note']


def test_scenario_parameter_errors_use_the_accuracy_frame():
    from autocal.tools.autocal_benchmark import parameter_errors
    from autocal.tools.imperfect_machine import convention_frame
    import numpy as np
    truth = {name: anchor for name, anchor in zip('ABCDI', [[0, -1900, -270], [1900, 0, -285], [0, 1900, -280],
                                                            [-1900, 0, -280], [20, -10, 1900]])}
    result = parameter_errors(M669_TRUTH, M669_FIT, truth_mm=truth)
    fitted = np.array([[0, -1899, -282], [1900.5, 0, -280], [0, 1900, -280], [-1900, 0, -280], [0, 0, 1903]])
    expected = convention_frame(fitted)[0] - convention_frame(np.array(list(truth.values()), dtype=float))[0]
    assert np.allclose(list(result['anchor_errors_mm'].values()), expected, atol=1e-4)


def test_enriched_rows_merge_with_their_original():
    row = dict(measurement_id='ci:1:1:hangprinter_3', date='2026-12-01T00:00:00+00:00', commit='a' * 40,
               machine='hangprinter_3', accuracy_mm=1.0)
    enriched = dict(row, anchor_errors_mm={'A': [1.0, 0.0, 0.0]})
    assert history.merge_results([enriched], [row]) == [enriched]
    assert history.merge_results([row], [enriched]) == [enriched]
    with pytest.raises(ValueError, match='Conflicting rows'):
        history.merge_results([enriched], [dict(row, accuracy_mm=2.0)])
    stiffness = dict(row, line_stiffness={'error_pct': -5.0})
    both = dict(enriched, line_stiffness={'error_pct': -5.0})
    assert history.merge_results([enriched], [stiffness]) == [both]
    with pytest.raises(ValueError, match='Conflicting line_stiffness'):
        history.merge_results([stiffness], [dict(row, line_stiffness={'error_pct': -6.0})])


def test_robustness_cases_match_benchmark_truth():
    from autocal.tools import robustness_benchmark, robustness_cases
    assert set(robustness_cases.ROBUSTNESS_MACHINES) == set(robustness_benchmark.TRUTH)
    for variant in robustness_cases.VARIANTS:
        for machine in robustness_cases.ROBUSTNESS_MACHINES:
            assert (robustness_benchmark.REFERENCES / f'{robustness_benchmark.dataset_name(variant, machine)}.json').is_file()


def test_import_cache_resolves_each_tree_and_relative_path(monkeypatch):
    source = """def load():
    try:
        from . import sibling
    except ImportError:
        match value:
            case 1:
                import fallback
"""
    import hashlib
    blob = hashlib.sha1(source.encode()).hexdigest()
    trees = {
        'before': {'left/entry.py': blob},
        'after': {'left/entry.py': blob, 'left/sibling.py': 'other', 'fallback.py': 'other'},
        'moved': {'right/entry.py': blob, 'right/sibling.py': 'other', 'left/sibling.py': 'other'},
    }
    monkeypatch.setattr(history, 'ENTRY_POINTS', ('left/entry.py', 'right/entry.py'))
    monkeypatch.setattr(history, 'git', lambda *args: '\n'.join(
        f'100644 blob {digest}\t{path}' for path, digest in trees[args[-1]].items()))
    monkeypatch.setattr(history, 'blob_text', lambda digest: source if digest == blob else '')
    for rev, tree in trees.items():
        files, _ = history.runtime_files(rev, 2)
        assert set(files) == set(tree) - ({'left/sibling.py'} if rev == 'moved' else set())


@pytest.mark.parametrize('event,branch,expected', [
    ('push', 'main', set(history.MACHINES)),
    ('push', 'topic', set(history.MACHINES) - {ci.HP5R_STRESS}),
    ('schedule', 'main', {ci.HP5R_STRESS}),
    ('workflow_dispatch', 'main', {ci.HP5R_STRESS}),
])
def test_ci_groups_keep_machine_coverage(monkeypatch, event, branch, expected):
    workflow = (history.ROOT / '.github/workflows/nodejs.yml').read_text()
    groups = [line.split()[1:] for line in workflow.splitlines() if line.strip().startswith('machines:')]
    assert all(1 <= len(group) <= 4 for group in groups)
    monkeypatch.setenv('GITHUB_EVENT_NAME', event)
    monkeypatch.setenv('GITHUB_REF_NAME', branch)
    monkeypatch.setenv('DEFAULT_BRANCH', 'main')
    monkeypatch.setenv('GITHUB_RUN_ATTEMPT', '1')
    monkeypatch.setattr(ci, 'remote_history', lambda: (None, []))
    monkeypatch.setattr(ci, 'measurement', lambda *args, **kwargs: {})
    monkeypatch.setattr(ci, 'should_run', lambda *args: True)
    assert sorted(m for group in groups for m in ci.plan(group)) == sorted(expected)


def test_execution_fingerprint_tracks_benchmark_action_without_rehashing_old_revisions(monkeypatch):
    import hashlib

    blobs = dict.fromkeys(history.EXECUTION_INPUTS, 'blob')
    monkeypatch.setattr(history, 'runtime_files', lambda *args: ({}, blobs))
    old_inputs = [(path, blobs[path]) for path in history.EXECUTION_INPUTS]
    assert history.execution_fingerprint('before') == hashlib.sha256(json.dumps(old_inputs).encode()).hexdigest()

    action = '.github/actions/autocal-benchmark/action.yml'
    blobs[action] = 'first definition'
    first = history.execution_fingerprint('first')
    blobs[action] = 'second definition'
    assert history.execution_fingerprint('second') != first


def test_benchmark_runs_record_independent_failures_and_reviews(tmp_path, monkeypatch):
    machines = ['hangprinter_3', 'hangprinter_5', ci.HP5R_STRESS]
    summary = tmp_path / 'summary'
    monkeypatch.setenv('GITHUB_STEP_SUMMARY', str(summary))
    monkeypatch.setenv('HP5R_SMOKE_OUTCOME', 'success')
    monkeypatch.setenv('BUILD_OUTCOME', 'success')
    monkeypatch.setattr(ci, 'remote_history', lambda: (None, []))
    monkeypatch.setattr(ci, 'git', lambda *args: 'abc')
    monkeypatch.setattr(ci, 'measurement', lambda commit, machine, ci: dict(commit=commit, machine=machine))

    def pytest_run(command, cwd, env):
        machine = command[-1].split('::test_benchmark_')[1]
        assert env['AUTOCAL_BENCHMARK_PREBUILT'] == '1'
        assert env['AUTOCAL_BENCHMARK_OUTPUT'] == str(tmp_path / machine)
        if machine != machines[0]:
            row = dict(machine=machine, commit='abc', status='ok' if machine == machines[-1] else 'timeout')
            history.write_results(tmp_path / machine / f'{machine}.jsonl', [row])
        return subprocess.CompletedProcess(command, int(machine != machines[-1]))

    monkeypatch.setattr(ci.subprocess, 'run', pytest_run)
    assert [ci.run_benchmark(machine, tmp_path) for machine in machines] == [1, 1, 0]
    assert [history.read_results(tmp_path / m / f'{m}.jsonl')[0]['status'] for m in machines] == [
        'setup-failed', 'timeout', 'ok']
    assert summary.read_text().count('### Autocal') == 3
    assert summary.read_text().count('HP5r replay and smoke') == 1


def test_benchmark_setup_failure_records_each_selected_machine(tmp_path, monkeypatch):
    monkeypatch.setenv('GITHUB_STEP_SUMMARY', str(tmp_path / 'summary'))
    monkeypatch.setenv('BUILD_OUTCOME', 'skipped')
    monkeypatch.setattr(ci, 'measurement', lambda commit, machine, ci: dict(commit=commit, machine=machine))
    machines = ['slideprinter', 'hangprinter_4']
    for machine in machines:
        assert ci.run_benchmark(machine, tmp_path) == 1
        row, = history.read_results(tmp_path / machine / f'{machine}.jsonl')
        assert row['machine'] == machine and row['status'] == 'setup-failed'


def test_group_selects_only_changed_machines_and_forces_retry(tmp_path, monkeypatch):
    monkeypatch.setenv('GITHUB_STEP_SUMMARY', str(tmp_path / 'summary'))
    monkeypatch.setenv('GITHUB_EVENT_NAME', 'push')
    monkeypatch.setenv('GITHUB_REF_NAME', 'main')
    monkeypatch.setenv('DEFAULT_BRANCH', 'main')
    monkeypatch.setenv('GITHUB_RUN_ATTEMPT', '1')
    snapshots = []
    monkeypatch.setattr(ci, 'remote_history', lambda: (snapshots.append(True), []))
    monkeypatch.setattr(ci, 'measurement', lambda commit, machine, ci: machine)
    monkeypatch.setattr(ci, 'should_run', lambda machine, rows, parent: machine == 'slideprinter')
    machines = ['hangprinter_3', 'slideprinter', 'hangprinter_4']
    assert ci.plan(machines) == ['slideprinter']
    monkeypatch.setenv('GITHUB_RUN_ATTEMPT', '2')
    assert ci.plan(machines) == machines
    assert len(snapshots) == 1
