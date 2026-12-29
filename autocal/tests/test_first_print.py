"""Small independent checks on the calibration-to-print benchmark."""
import json
import math
import subprocess

import numpy as np
import pytest

from autocal.tools import first_print as fp
from autocal.tools.print_artifact import PROBE_MOVES, IncompleteJob, Stroke, artifact, job, score


def trace(strokes, shift=(0, 0, 0), dry=False):
    samples, deposits = [], []
    point = np.zeros(3)
    for stroke in strokes:
        for _ in range(150):
            samples.append([len(samples) * .002, *(point + shift), 0, 0, 0])
        # At 80 mm/s the tip advances at most 0.16 mm per 2 ms sample.
        count = math.ceil(stroke.length / .16) + 1 if stroke.deposit else 21
        for point in stroke.at(np.linspace(0, 1, count)):
            length = stroke.length * .1 / count if stroke.deposit and not dry else 0
            if length:
                deposits.append([len(samples), length, *(point + shift)])
            samples.append([len(samples) * .002, *(point + shift), 1, length, 0])
    return dict(samples=samples, deposits=deposits, loads=[], home_step=1, dt_s=.002)


def test_print_is_scored_in_the_absolute_frame_including_the_vertical_return():
    strokes = artifact()
    ideal = score(trace(strokes), strokes, False)
    assert ideal['path']['max_mm'] < 1e-10
    assert ideal['deposition']['max_mm'] < 1e-10
    assert ideal['dimensions']['max_mm'] < 1e-10
    assert fp.verdict(ideal, fp.DEFAULT_LIMITS) == []
    shifted = score(trace(strokes, (4, 3, 1)), strokes, False)
    assert shifted['home_error_mm'] == pytest.approx(math.sqrt(26))
    assert shifted['dimensions']['max_mm'] < 1e-10
    assert shifted['first_layer']['p95_mm'] == pytest.approx(1)
    assert 'path_peak_mm' in fp.verdict(shifted, fp.DEFAULT_LIMITS)
    assert 'layer_p95_mm' in fp.verdict(shifted, fp.DEFAULT_LIMITS)


def test_reference_does_not_confuse_handedness_or_dry_travel_with_deposition():
    strokes = artifact()
    west = next(s for s in strokes if s.name == 'west-out')
    assert west.distance(np.array([[-10, -10, .6], [-10, 10, .6]])) == pytest.approx([0, math.sqrt(200)])
    assert ' E' not in job(strokes, True)[0]
    dry = score(trace(strokes, dry=True), strokes, True)
    assert dry['deposition'] is None and fp.verdict(dry, fp.DEFAULT_LIMITS) == []
    with pytest.raises(IncompleteJob, match='deposited'):
        score(trace(strokes, dry=True), strokes, False)
    with pytest.raises(IncompleteJob, match='Incomplete motion'):
        score(trace(strokes[:-1]), strokes, False)
    missing = trace(strokes)
    del missing['deposits'][-2:]
    with pytest.raises(IncompleteJob, match='deposited'):
        score(missing, strokes, False)


def first_stroke_deposits(measured):
    deposits = measured['deposits']
    end = next(i for i, d in enumerate(deposits[1:], 1) if d[0] > deposits[i - 1][0] + 1)
    return deposits[:end]


@pytest.mark.parametrize('half_gap', [.5, 15, 20])
def test_missing_extrusion_fails_even_with_conserved_filament_and_dimensions(half_gap):
    strokes = artifact()
    measured = trace(strokes)
    original = score(measured, strokes, False)
    # Bottom edge runs from X-20 to X20. At half_gap=20 only its endpoints remain.
    bottom = first_stroke_deposits(measured)
    kept = [d for d in bottom if abs(d[2]) >= half_gap]
    for event in kept:
        event[1] *= len(bottom) / len(kept)
    measured['deposits'][:len(bottom)] = kept
    metrics = score(measured, strokes, False)
    assert metrics['filament_mm'] == pytest.approx(original['filament_mm'])
    assert metrics['deposited_dimensions'] == original['deposited_dimensions']
    assert metrics['deposition_gap_mm'] >= 2 * half_gap
    assert metrics['features']['bottom']['deposition_gap_mm'] == metrics['deposition_gap_mm']
    failures = fp.verdict(metrics, fp.DEFAULT_LIMITS)
    assert 'deposition_gap_mm' in failures
    assert ('progress_peak_mm' in failures) == (half_gap >= 15)


def test_filament_redistribution_fails_progress_even_without_gaps():
    strokes = artifact()
    measured = trace(strokes)
    deposits = first_stroke_deposits(measured)
    for i in range(len(deposits) // 2):
        deposits[i][1] *= 1.5
        deposits[-1 - i][1] *= .5
    metrics = score(measured, strokes, False)
    assert fp.verdict(metrics, fp.DEFAULT_LIMITS) == ['progress_peak_mm']


def test_controls_and_reload_are_independent_of_fitter():
    truth = {'A': [0, -1800, -200]}
    assert fp.settings('initial', truth, 19000) == fp.settings('calibrated', truth, 19000) == []
    commands = fp.settings('exact-config', truth, 19000)
    assert fp.settings('exact-anchors', truth, 19000) == commands[:1]
    manifest = dict(firmware_final={'M669': 'A:0, -1900, -200', 'M666': 'M666 A1\nS20000.00'})
    log = 'Kinematics is hangprinter,\nA:0, -1800, -200\nM666 A1\nS19000.00'
    fp.check_readback(log, manifest, 'exact-config', commands)
    with pytest.raises(ValueError, match='M669'):
        fp.check_readback(log, manifest, 'calibrated', [])
    with pytest.raises(ValueError, match='M666'):
        fp.check_readback(log, manifest, 'exact-anchors', commands[:1])


def test_denominators_include_rejections_and_report_unobserved_prints():
    rows = [dict(accepted=True, status=s) for s in ('passed', 'homing-failed', 'probing-failed', 'infrastructure-error')]
    rows.append(dict(accepted=False, status='rejected'))
    result = fp.summarize(rows, 'print')
    assert result['success_rate'] == .2
    assert result['false_success_rate'] == pytest.approx(2 / 3)
    assert result['unscored_accepted'] == 1


def test_rejected_calibration_does_not_launch_a_job(tmp_path):
    source = tmp_path / 'sweeps.headless'
    source.mkdir()
    (tmp_path / 'truth.json').write_text('null')
    (source / 'manifest.json').write_text(json.dumps(dict(stop_reason='joint-budget-exhausted')))
    row = fp.run_case(tmp_path, {}, ['print'], fp.ARMS, fp.DEFAULT_LIMITS)
    assert row['status'] == 'rejected' and not row['accepted']
    assert not (tmp_path / 'print').exists()


def test_shutdown_failure_precedes_rejection_and_is_retried(tmp_path, monkeypatch):
    calls = []

    def collect(machine, dataset, *args, **kwargs):
        calls.append(kwargs)
        source = dataset.with_suffix('.headless')
        source.mkdir()
        manifest = dict(stop_reason='joint-budget-exhausted')
        if len(calls) == 1:
            manifest['service_error'] = 'simulator disconnected'
        (source / 'manifest.json').write_text(json.dumps(manifest))
        return 2

    monkeypatch.setattr(fp, 'run_autocal', collect)
    monkeypatch.setattr(fp, 'case_inputs', lambda *args: ('hangprinter_3', None, None))
    folder = tmp_path / 'case'
    folder.mkdir()
    for status in ('infrastructure-error', 'rejected', 'rejected'):
        result = fp.run_case(folder, dict(machine='hangprinter_3', seed=None), ['print'], fp.ARMS, fp.DEFAULT_LIMITS)
        assert result['status'] == status
    assert len(calls) == 2


def test_standalone_calibration_requests_perfect_tracking_and_checks_the_checkpoint(tmp_path, monkeypatch):
    source = tmp_path / 'sweeps.headless'

    def collect(*args, **kwargs):
        assert kwargs['extra_args'] == ('--servo-speedup', 'perfect')
        assert kwargs['save_print_start']
        source.mkdir()
        (source / 'manifest.json').write_text(json.dumps(dict(normal_completion=True)))
        settings = dict(closedLoopMotorsEnabled=True, closedLoopServoSpeedup=1)
        (source / 'print-start.json').write_text(json.dumps(dict(settings=settings)))
        return 0

    monkeypatch.setattr(fp, 'run_autocal', collect)
    monkeypatch.setattr(fp, 'case_inputs', lambda *args: ('hangprinter_4', None, None))
    monkeypatch.setattr(fp, 'benchmark_metrics', lambda *args, **kwargs: {})
    result = fp.run_case(tmp_path, dict(machine='hangprinter_4', seed=None, half_width_mm=75), ['print'], fp.ARMS, fp.DEFAULT_LIMITS)
    assert result['status'] == 'infrastructure-error'
    assert 'calibration servo tracking' in result['reason']


def test_ci_runs_a_separate_perfect_calibration_and_records_rejections(tmp_path, monkeypatch):
    from autocal.tests.test_autocal_benchmark import run_first_print

    def collect(machine, dataset, *args, **kwargs):
        assert machine == 'hangprinter_4' and dataset.parent == tmp_path / 'first-print'
        assert kwargs['prebuilt'] and kwargs['extra_args'] == ('--servo-speedup', 'perfect')
        source = dataset.with_suffix('.headless')
        source.mkdir()
        (source / 'manifest.json').write_text(json.dumps(dict(stop_reason='joint-budget-exhausted')))
        return 1

    monkeypatch.setenv('AUTOCAL_BENCHMARK_PREBUILT', '1')
    monkeypatch.setattr(fp, 'run_autocal', collect)
    monkeypatch.setattr(fp, 'case_inputs', lambda *args: ('hangprinter_4', None, None))
    summary = run_first_print('hangprinter_4', tmp_path / 'first-print')
    assert summary['servo_tracking'] == 'perfect'
    assert summary['status'] == 'rejected' and summary['stop_reason'] == 'joint-budget-exhausted'
    assert (tmp_path / 'first-print/result.json').is_file()


def test_print_requires_beads_and_planar_has_no_vertical_moves():
    strokes = artifact()
    with pytest.raises(IncompleteJob, match='bead'):
        score(dict(trace(strokes), print_contact=True, beads=[]), strokes, False)
    planar = artifact(planar=True)
    assert all(s.end[2] == 0 for s in planar)
    assert score(trace(planar), planar, False)['first_layer']['max_mm'] == 0


def test_paired_results_use_the_same_case_and_separate_modes():
    def measurement(value):
        return dict(path=dict(p95_mm=value), time_to_first_print_s=200)

    rows = [dict(accepted=True, status='passed',
                 runs={'print/calibrated': 'passed', 'dry/calibrated': 'homing-failed'},
                 metrics={'print/calibrated': measurement(.1), 'print/initial': measurement(2.1)}),
            dict(accepted=True, status='out-of-tolerance',
                 runs={'print/calibrated': 'out-of-tolerance', 'dry/calibrated': 'readback-failed'},
                 metrics={'print/calibrated': measurement(4)})]
    result = fp.summarize(rows, 'print')
    assert result['path_p95_mm']['worst'] == 4
    assert result['calibrated_minus_control_p95']['initial'] == dict(pairs=1, median_delta_mm=-2)
    assert fp.summarize(rows, 'dry')['false_success_rate'] == 1


def test_blind_plan_persists_and_resume_only_retries_infrastructure_errors(tmp_path, monkeypatch):
    import sys

    calls = []

    def run(folder, case, modes, arms, limits, *, align_bed):
        assert align_bed
        calls.append(case)
        assert modes == ['print', 'dry'] and tuple(arms) == fp.ARMS
        return dict(case, accepted=True, status='infrastructure-error' if len(calls) == 1 else 'probing-failed')

    root = tmp_path / 'jobs'
    monkeypatch.setattr(fp, 'run_case', run)
    monkeypatch.setattr(sys, 'argv', ['first_print', str(root), '--tier', 'blind', '--count', '2',
                                     '--seed', '127', '--controls', '--mode', 'both'])
    assert fp.main() == 1
    assert calls[0]['seed'] != calls[1]['seed']
    assert json.loads((root / 'plan.json').read_text())['servo_tracking'] == 'perfect'
    monkeypatch.setattr(sys, 'argv', ['first_print', str(root), '--resume'])
    assert fp.main() == 1
    assert len(calls) == 3 and calls[0] == calls[2]
    summary = json.loads((root / 'summary.json').read_text())
    assert summary['dry']['outcomes'] == summary['print']['outcomes'] == {'probing-failed': 2}
    assert summary['print']['false_success_rate'] == 1


def test_survey_changes_only_the_preamble_and_keeps_absolute_errors():
    strokes = artifact()
    plain, reference = job(strokes, False)
    aligned, aligned_reference = job(strokes, False, PROBE_MOVES)
    assert aligned_reference == reference and 'M375' not in plain
    assert aligned.index('G28') < aligned.index('M375') < aligned.index('M374')
    assert aligned.endswith(plain.split('M83\n')[1])
    points = [(0, 0, 0), *PROBE_MOVES, (0, 0, 0)]
    prep = [Stroke('probe', a, b, 6000, deposit=False) for a, b in zip(points, points[1:])]
    measured = trace(prep + strokes, shift=(0, 0, .4))
    measured['bed_alignment'] = dict(readings=[{} for _ in PROBE_MOVES], map_step=171 * len(PROBE_MOVES))
    metrics = score(measured, strokes, False)
    assert metrics['bed_alignment_s'] == pytest.approx(171 * .002 * len(prep))
    assert metrics['home_error_mm'] == pytest.approx(.4)
    assert metrics['first_layer']['p95_mm'] == pytest.approx(.4)
    assert 'layer_p95_mm' in fp.verdict(metrics, fp.DEFAULT_LIMITS)
    measured['bed_alignment']['map_step'] = len(measured['samples'])
    with pytest.raises(IncompleteJob, match='bed survey'):
        score(measured, strokes, False)


def test_bed_plane_uses_settled_clearance_and_preserves_correction_sign():
    subprocess.run(['node', '--input-type=module', '-e', """
        import assert from 'node:assert/strict';
        import { fitBedPlane, heightMap, ProbeContact, surveyBed } from './scripts/bed_plane.mjs';
        const moves = [[0,0,8], [-80,-80,8], [80,-80,8], [80,80,8], [-80,80,8], [0,0,8]];
        const samples = Array.from({length: 1000}, () => [0,0,0,0,0]);
        for (const [i, [x, y, z]] of moves.entries()) {
            const end = 100 + 150*i;
            samples[end][4] = 1;
            samples[end+75][3] = z - (.01*x - .02*y + .5) + .001;
        }
        const { plane, readings } = surveyBed(samples, .002, 1, moves);
        assert.deepEqual(heightMap(plane).trim().split('\\n').slice(-2), [
            '3.000000,8.000000', '-7.000000,-2.000000',
        ]);
        assert.ok(plane.residuals.every(r => Math.abs(r) < 1e-10));
        assert.equal(fitBedPlane(readings.map(p => ({...p, gap:8}))).offset, 0);
        assert.throws(() => fitBedPlane(readings.slice(0, 3).map(p => ({...p, y:p.x}))), /Collinear/);
        for (const gap of [0, -1]) {
            samples[175][3] = gap;
            assert.throws(() => surveyBed(samples, .002, 1, moves),
                e => e instanceof ProbeContact && e.readings[0].gap === gap);
        }
        samples[175][3] = NaN;
        assert.throws(() => surveyBed(samples, .002, 1, moves), /Invalid/);
        assert.throws(() => surveyBed(samples.slice(0,900), .002, 1, moves), /Incomplete/);
    """], cwd=fp.ROOT, check=True)


@pytest.mark.parametrize("planar", [False, True])
def test_first_print_rejects_mismatched_nozzle_contact(tmp_path, monkeypatch, planar):
    (tmp_path / "scene.usda").write_text("")
    manifest = dict(machine_type="slideprinter" if planar else "hangprinter_4",
                    rrf_binary="rrf", firmware_final=dict(M666="M666 A1"))
    folder = tmp_path / "print"
    folder.mkdir()
    monkeypatch.setattr(fp.subprocess, "run", lambda *args, **kwargs: None)
    fp.write(folder / "trace.json", dict(servo_tracking="perfect", print_contact=planar))
    with pytest.raises(RuntimeError, match="nozzle contact"):
        fp.evaluate(tmp_path, folder, manifest, "calibrated", None, artifact(planar=planar), False, fp.DEFAULT_LIMITS)


def test_observed_probe_failure_survives_firmware_error_but_missing_map_is_infrastructure(tmp_path, monkeypatch):
    (tmp_path / 'scene.usda').write_text('')
    manifest = dict(machine_type='hangprinter_4', rrf_binary='rrf', firmware_final=dict(M666='M666 A1'))
    folder = tmp_path / 'print'
    folder.mkdir()
    (folder / 'rrf.log').write_text('Kinematics is hangprinter,\\nM666 A1\\nFound the nozzle\\nError: no height map')
    monkeypatch.setattr(fp.subprocess, 'run', lambda *args, **kwargs: None)
    monkeypatch.setattr(fp, 'check_readback', lambda *args: None)
    failure = dict(reason='Bed probe clearance 0 mm', readings=[dict(gap=0)])
    data = dict(servo_tracking='perfect', print_contact=True, drive_commands=1, home_step=1, exit_code=1, probing_failure=failure)
    args = (tmp_path, folder, manifest, 'calibrated', None, artifact(), False, fp.DEFAULT_LIMITS)
    fp.write(folder / 'trace.json', data)
    assert fp.evaluate(*args) == dict(status='probing-failed', **failure)
    del data['probing_failure']
    fp.write(folder / 'trace.json', dict(data, exit_code=0))
    (folder / 'rrf.log').write_text("Kinematics is hangprinter,\\nM666 A1\\nFound the nozzle\\nCompleted G-code 'job.g'")
    with pytest.raises(RuntimeError, match='No confirmation of bed alignment'):
        fp.evaluate(*args)


def test_winch_and_extruder_on_one_board_have_independent_direction_histories():
    subprocess.run(['node', '--input-type=module', '-e', """
        import assert from 'node:assert/strict';
        import { SimulatedDrives } from './integrations/shared/driveLink.mjs';
        import { STEP_ANGLE_RAD } from './integrations/rrf/rrfFirmwareModel.js';
        const directions = ['C D,40.0,1,0', 'C D,40.1,0,0'];
        for (const order of [directions, directions.toReversed()]) {
            const commands = [];
            const remote = { axisToEntity: {}, addCommand: cmd => commands.push(cmd) };
            const drives = new SimulatedDrives({ dt: .002, remote, world: { update() {} } });
            drives.drives.set(40, { axis: 'A', angle: 0 });
            for (const line of order) drives.handle(line);
            drives.handle('C D,40.1,1,1500');
            drives.handle('C 0,40,0,0,1500,0,2,95.922,0,0');
            drives.handle('C 1,40,1500,0,1500,0,2,95.922,0,0');
            drives.settle();
            assert.deepEqual(commands.map(c => c.A), [2 * STEP_ANGLE_RAD, 4 * STEP_ANGLE_RAD]);
            assert.ok(Math.abs(commands[0].E + 1) < 1e-8);
            assert.ok(Math.abs(commands[1].E - 1) < 1e-8);
        }
    """], cwd=fp.ROOT, check=True)


def test_drive_link_delivers_filament_in_the_same_bucket_as_winch_motion():

    subprocess.run(['node', '--input-type=module', '-e', """
        import assert from 'node:assert/strict';
        import { SimulatedDrives } from './integrations/shared/driveLink.mjs';
        import { STEP_ANGLE_RAD } from './integrations/rrf/rrfFirmwareModel.js';
        const commands = [];
        const remote = { axisToEntity: {}, addCommand: cmd => commands.push(cmd) };
        const drives = new SimulatedDrives({ dt: .002, remote, world: { update() {} } });
        drives.drives.set(40, { axis: 'A', angle: 0 });
        drives.handle('C 0,40,0,0,1500,0,2,0,0');
        drives.handle('C 1,44,0,0,1500,0,95.922,0,0');
        drives.settle();
        assert.equal(commands.length, 1);
        assert.equal(commands[0].A, 2 * STEP_ANGLE_RAD);
        assert.ok(Math.abs(commands[0].E - 1) < 1e-8);
    """], cwd=fp.ROOT, check=True)


def test_collector_exit_during_refinement_is_retryable(tmp_path, monkeypatch):
    from autocal import autocal as cli

    attempts = iter([[], [{"ready": False}], [{"ready": True}]])

    def collect(machine, dataset, *args, **kwargs):
        error = subprocess.CalledProcessError(1, ["collector"])
        reason = cli._bootstrap_stop_reason(error, next(attempts))
        source = dataset.with_suffix(".headless")
        source.mkdir()
        fp.write(source / "manifest.json", dict(stop_reason=reason))
        return 2

    monkeypatch.setattr(fp, "run_autocal", collect)
    monkeypatch.setattr(fp, "case_inputs", lambda *args: ("hangprinter_4", None, None))
    folder = tmp_path / "case"
    folder.mkdir()
    case = dict(machine="hangprinter_4", seed=None, half_width_mm=75)
    for _ in range(3):
        row = fp.run_case(folder, case, ["print"], fp.ARMS, fp.DEFAULT_LIMITS)
        assert row["status"] == "infrastructure-error" and not row["accepted"]
        assert row["stop_reason"] == "bootstrap-collection-failed"
