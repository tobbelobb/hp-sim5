"""Benchmark ordinary Autocal through RRF restart, homing and the first print."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import random
import re
import secrets
import subprocess
import time

import numpy as np

from autocal._autocal_common import catalogued_machine
from autocal.headless_sim import source_hash
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.autocal_benchmark import benchmark_metrics, scene_stiffness_n
from autocal.tools.benchmark_history import MACHINES, ROOT, prepare_benchmark_scene, run_autocal
from autocal.tools.imperfect_machine import SUPPORTED, convention_frame, draw, nominal_anchors, perturbed_scene
from autocal.tools.print_artifact import PROBE_MOVES, IncompleteJob, artifact, job, score
from src.python.hp_sim5_sim.provenance import git_provenance

# Provisional engineering targets, deliberately separate from calibration acceptance.
DEFAULT_LIMITS = dict(path_p95_mm=1., path_peak_mm=2., dimension_mm=1., layer_p95_mm=.3,
                      deposition_gap_mm=.5, progress_peak_mm=2.)
SERVO_TRACKING = 'perfect'
ARMS = ('calibrated', 'initial', 'exact-anchors', 'exact-config')
REJECTIONS = ('joint-budget-exhausted', 'joint-validation-failed', 'unreliable-rough-bootstrap')


def write(path, value):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    temp.replace(path)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def settings(arm, truth, stiffness, scene='', spool=''):
    commands = []
    if arm in ('exact-anchors', 'exact-config'):
        for label, point in truth.items():
            xyz = [*point, 0] if len(point) == 2 else point
            commands.append('M669 ' + label + ':'.join(f'{v:.5f}' for v in xyz))
    if arm == 'exact-config':
        if not stiffness:
            raise ValueError('No common intrinsic rope EA for exact-config')
        commands.append(f'M666 S{stiffness:.5f}')
        slopes = {float(v) for v in re.findall(r'cablePath:spoolRadialFlattening\s*=\s*([-+.\deE]+)', scene)}
        if slopes:
            # The fixed-radius stress fixtures share a single contraction
            # slope (m/N). RRF uses K / radius_mm for contraction in mm/N.
            radius = re.search(r'(?m)^R([\d.:]+)', spool)
            buildup = re.search(r'\bQ([\d.]+)', spool)
            radii = {float(v) for v in radius[1].split(':')} if radius else set()
            if len(slopes) != 1 or len(radii) != 1 or not buildup or float(buildup[1]):
                raise ValueError('Cannot express the stress fixture with a single M666 K')
            commands.append(f'M666 K{slopes.pop() * 1000 * radii.pop():.8f}')
    return commands


def verdict(metrics, limits):
    measured = dict(path_p95_mm=metrics['path']['p95_mm'], path_peak_mm=metrics['path']['max_mm'],
                    layer_p95_mm=metrics['first_layer']['p95_mm'], dimension_mm=metrics['dimensions']['max_mm'])
    if metrics['deposition']:
        measured.update(deposition_gap_mm=metrics['deposition_gap_mm'], progress_peak_mm=metrics['progress_error']['max_mm'])
    failures = [k for k, v in measured.items() if v > limits[k]]
    if metrics['endpoint_max_mm'] > limits['path_peak_mm']:
        failures.append('endpoint_max_mm')
    if metrics['deposition'] and metrics['deposition']['max_mm'] > limits['path_peak_mm']:
        failures.append('deposition_peak_mm')
    if metrics.get('deposited_dimensions', {}).get('max_mm', 0) > limits['dimension_mm']:
        failures.append('deposited_dimension_mm')
    return failures


def check_readback(output, manifest, arm, commands):
    """Compare the fresh RRF's replies before G28, never its requested configuration."""
    expected = manifest['firmware_initial' if arm == 'initial' else 'firmware_final']
    anchors = parse_anchor_coordinates(expected['M669'])
    anchors.update(parse_anchor_coordinates('\n'.join(c for c in commands if c.startswith('M669 '))))
    got = parse_anchor_coordinates(output.split('Kinematics is hangprinter,')[-1].split('M666 ')[0])
    if not anchors or got.keys() != anchors.keys() or any(
        abs(x - y) > .011 for key, xyz in anchors.items() for x, y in zip(xyz, got[key])
    ):
        raise ValueError('M669 readback after restart differs from requested anchors')
    expected_spool = expected['M666'].strip()
    actual_spool = output.partition('Kinematics is hangprinter,')[2].partition('M666 ')[2]
    actual_spool = 'M666 ' + '\n'.join(actual_spool.splitlines()[:len(expected_spool.splitlines())])
    for command in commands:
        if command.startswith('M666 '):
            field = command[5]
            pattern = rf'\b{field}([\d.]+)'
            match = re.search(pattern, actual_spool)
            tolerance = .011 if field == 'S' else .000051
            if not match or abs(float(match[1]) - float(command[6:])) > tolerance:
                raise ValueError(f'Firmware did not apply {command}')
            expected_spool = re.sub(pattern, match[0], expected_spool)
    if expected_spool != actual_spool:
        raise ValueError('M666 readback after restart differs from requested configuration')


def evaluate(source, folder, manifest, arm, truth, strokes, dry, limits, *, align_bed=True):
    folder.mkdir(parents=True, exist_ok=True)
    planar = manifest['machine_type'] == 'slideprinter'
    probes = PROBE_MOVES if align_bed and not planar else []
    text, reference = job(strokes, dry, probes)
    scene = (source / 'scene.usda').read_text()
    commands = settings(arm, truth, scene_stiffness_n(scene), scene, manifest['firmware_final']['M666'])
    spec = dict(binary=manifest['rrf_binary'], reload=arm != 'initial', commands=commands, strokes=reference,
                planar=planar, probes=probes, servo_tracking=SERVO_TRACKING)
    write(folder / 'job.json', spec)
    (folder / 'job.gcode').write_text(text)
    with (folder / 'simulation.log').open('w') as log:
        subprocess.run(['node', 'scripts/first_print.mjs', source, folder], cwd=ROOT, timeout=420,
                       check=True, stdout=log, stderr=subprocess.STDOUT)
    trace = json.loads((folder / 'trace.json').read_text())
    if trace.get('servo_tracking') != SERVO_TRACKING:
        raise RuntimeError('Unexpected print servo tracking mode')
    expected_contact = not planar
    if trace.get('print_contact') is not expected_contact:
        raise RuntimeError('Unexpected nozzle contact mode for this machine')
    output = (folder / 'rrf.log').read_text()
    if 'Kinematics is hangprinter,' not in output or 'M666 ' not in output:
        raise RuntimeError(f'Missing firmware readback in {folder / "rrf.log"}')
    try:
        check_readback(output, manifest, arm, commands)
    except ValueError as error:
        return dict(status='readback-failed', reason=str(error))
    if 'Homing failed' in output:
        return dict(status='homing-failed', reason=next(s for s in output.splitlines() if 'Homing failed' in s))
    if not spec['planar'] and (not trace['drive_commands'] or not trace.get('home_step') or 'Found the nozzle' not in output):
        raise RuntimeError(f'No encoder homing confirmation: see {folder / "rrf.log"}')
    if trace['exit_code'] is None:
        raise RuntimeError('Firmware process killed or timed out')
    if probes and (failure := trace.get('probing_failure')):
        return dict(status='probing-failed', reason=failure['reason'], readings=failure['readings'])
    if trace['exit_code'] != 0 or 'Error:' in output or "Completed G-code 'job.g'" not in output:
        return dict(status='incomplete', reason='Firmware did not complete the job cleanly. See rrf.log')
    if probes:
        if not trace.get('bed_alignment') or 'height map saved to file' not in output:
            raise RuntimeError('No confirmation of bed alignment')
        sent = np.loadtxt(folder / 'sim-probe.csv', delimiter=',', skiprows=3)
        applied = np.loadtxt(folder / 'applied.csv', delimiter=',', skiprows=3)
        if applied.shape != (2, 2) or not np.allclose(sent, applied, atol=.00051, rtol=0):
            raise RuntimeError('RRF height map readback differs from supplied plane')
    try:
        metrics = score(trace, strokes, dry)
    except IncompleteJob as error:
        return dict(status='incomplete', reason=str(error))
    failures = verdict(metrics, limits)
    metrics['time_to_first_print_s'] = manifest['simulated_s'] + metrics['machine_s']
    return dict(status='out-of-tolerance' if failures else 'passed', failures=failures, metrics=metrics,
                drives=trace['drives'],
                bed_alignment=trace.get('bed_alignment'),
                time_to_ready_s=manifest['simulated_s'] + metrics['homing_and_settle_s'] + metrics.get('bed_alignment_s', 0))


def checkpoint_tracking(source):
    settings = json.loads((source / 'print-start.json').read_text())['settings']
    if not settings['closedLoopMotorsEnabled']:
        raise ValueError('Expected closed-loop motors in calibration checkpoint')
    if settings['closedLoopServoSpeedup'] != SERVO_TRACKING:
        raise ValueError('Unexpected calibration servo tracking mode')
    return settings['closedLoopServoSpeedup']


def evaluate_case(dataset, output, truth, width, modes, arms, limits, *, align_bed=True):
    source = dataset.with_suffix('.headless')
    calibration_tracking = checkpoint_tracking(source)
    manifest = json.loads((source / 'manifest.json').read_text())
    if not (manifest.get('normal_completion') and manifest.get('stop_reason') == 'joint-validation'
            and manifest.get('saved_parameters_permanent') and manifest.get('owned_rrf')
            and manifest.get('firmware_final', {}).get('M669')):
        raise ValueError('A successful, saved headless RRF joint calibration is required')
    if sha(Path(manifest['rrf_binary'])) != manifest['rrf_sha256']:
        raise ValueError('RRF binary differs from calibration')
    if sha(source / 'firmware-config.g') != manifest['firmware_config_sha256'] or sha(source / 'scene.usda') != manifest['scene_sha256']:
        raise ValueError('Firmware configuration or scene differs from calibration')
    machine = manifest['machine_type']
    if any(arm.startswith('exact-') for arm in arms):
        truth = truth or nominal_anchors(machine)
        # RRF expects the last anchor over the origin. Express the known
        # layout in the same print convention as Autocal, before homing.
        # The physical traces themselves are never rotated or aligned.
        anchors, _ = convention_frame(list(truth.values()))
        truth = dict(zip(truth, anchors.tolist(), strict=True))
    strokes = artifact(width, planar=machine == 'slideprinter')
    metadata = dict(calibration_tracking=calibration_tracking, servo_tracking=SERVO_TRACKING,
                  checkpoint=sha(source / 'print-start.json'), override=sha(source / 'vsd/sys/config-override.g'),
                  limits=limits, half_width_mm=width, machine=machine, revision=manifest['git_revision'],
                  homing='declared-planar-origin' if machine == 'slideprinter' else 'encoder-search',
                  print_contact=machine != 'slideprinter', align_bed=align_bed and machine != 'slideprinter')
    output.mkdir(exist_ok=True, parents=True)
    path = output / 'first-print.json'
    previous = json.loads(path.read_text()) if path.exists() else {}
    result = dict(metadata, runs={})
    if all(previous.get(k) == v for k, v in metadata.items()):
        result['runs'] = previous['runs']
    for mode in modes:
        for arm in arms:
            name = f'{mode}/{arm}'
            if name in result['runs'] and result['runs'][name]['status'] != 'infrastructure-error':
                continue
            folder = output / mode / arm
            try:
                trial = evaluate(source, folder, manifest, arm, truth, strokes, mode == 'dry', limits, align_bed=align_bed)
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                trial = dict(status='infrastructure-error', reason=str(error))
            result['runs'][name] = trial
            write(path, result)
    return result


def summarize(rows, mode):
    name = f'{mode}/calibrated'
    outcomes = Counter(r.get('runs', {}).get(name, r['status']) for r in rows)
    accepted = sum(r.get('accepted', False) for r in rows)
    failed = sum(outcomes[key] for key in ('readback-failed', 'homing-failed', 'probing-failed', 'out-of-tolerance', 'incomplete'))
    observed = failed + outcomes['passed']
    measured = [r['metrics'] for r in rows if r.get('metrics', {}).get(name)]
    paths = [m[name]['path']['p95_mm'] for m in measured]
    times = [m[name]['time_to_first_print_s'] for m in measured]
    paired = {}
    for arm in ARMS[1:]:
        control = f'{mode}/{arm}'
        delta = [m[name]['path']['p95_mm'] - m[control]['path']['p95_mm'] for m in measured if m.get(control)]
        if delta:
            paired[arm] = dict(pairs=len(delta), median_delta_mm=float(np.median(delta)))
    return dict(mode=mode, attempts=len(rows), accepted=accepted, outcomes=dict(outcomes),
                median_time_to_first_print_s=float(np.median(times)) if times else None,
                path_p95_mm=dict(n=len(paths), median=float(np.median(paths)),
                                 p95=float(np.percentile(paths, 95)), worst=max(paths)) if paths else None,
                calibrated_minus_control_p95=paired,
                success_rate=outcomes['passed'] / len(rows) if rows else None,
                false_success_rate=failed / observed if observed else None,
                unscored_accepted=accepted - observed)


def case_inputs(folder, machine, seed, perturbation=None):
    if seed is None:
        return prepare_benchmark_scene(machine, folder)
    params = draw(machine, seed, **(perturbation or {}))
    scene, moved = perturbed_scene((ROOT / catalogued_machine(machine)['scene']).read_text(),
                                   params['shifts_mm'], params['stiffness_scale'])
    write(folder / 'draw.json', dict(**params, moved=moved))
    path = folder / 'input-scene.usda'
    path.write_text(scene)
    truth = {label: [x + dx for x, dx in zip(point, params['shifts_mm'][label])]
             for label, point in nominal_anchors(machine).items()}
    return machine, path, truth


def calibration_error(manifest):
    """A shutdown failure can coexist with a recorded calibration stop reason."""
    for key in ('error', 'service_error', 'recording_error'):
        if manifest.get(key):
            return manifest[key]
    if manifest.get('physics_returncode'):
        return f"Physics exited with status {manifest['physics_returncode']}"
    return None


def run_case(folder, case, modes, arms, limits, *, align_bed=True, prebuilt=False):
    dataset = folder / 'sweeps.json'
    source = dataset.with_suffix('.headless')
    row = dict(**case, accepted=False)
    path = source / 'manifest.json'
    try:
        manifest = json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        manifest = {}
    reusable = manifest.get('stop_reason') in REJECTIONS or (
        manifest.get('normal_completion') and (source / 'print-start.json').exists())
    if not reusable or calibration_error(manifest):
        if any(folder.iterdir()):
            # Autocal requires a fresh dataset. Preserve interrupted diagnostics.
            folder.rename(folder.with_name(f'{folder.name}.interrupted-{time.time_ns()}'))
            folder.mkdir()
        base, scene, truth = case_inputs(folder, case['machine'], case['seed'], case.get('perturbation'))
        write(folder / 'truth.json', truth)
        code = run_autocal(base, dataset, ROOT, folder / 'calibration.log', 55 * 60, scene=scene, save_print_start=True,
                           extra_args=('--servo-speedup', SERVO_TRACKING), prebuilt=prebuilt)
        manifest = json.loads(path.read_text())
        if code and manifest.get('normal_completion'):
            raise RuntimeError(f'Autocal exited with {code} despite a complete manifest')
    reason = manifest.get('stop_reason')
    row.update(calibration_s=manifest.get('simulated_s'), stop_reason=reason, revision=manifest.get('git_revision'))
    if error := calibration_error(manifest):
        return dict(row, status='infrastructure-error', reason=error)
    if not manifest.get('normal_completion'):
        return dict(row, status='rejected' if reason in REJECTIONS else 'infrastructure-error',
                    reason=manifest.get('error') or reason or 'See calibration.log')
    row['accepted'] = True
    try:
        truth = json.loads((folder / 'truth.json').read_text())
        row['calibration'] = benchmark_metrics(dataset, ROOT, truth_mm=truth, scene=source / 'scene.usda')
        result = evaluate_case(dataset, folder, truth, case['half_width_mm'], modes, arms, limits, align_bed=align_bed)
    except (OSError, ValueError, RuntimeError) as error:
        return dict(row, status='infrastructure-error', reason=str(error))
    row['runs'] = {name: trial['status'] for name, trial in result['runs'].items()}
    row['reasons'] = {name: t.get('reason') or t.get('failures') for name, t in result['runs'].items()
                      if t['status'] != 'passed'}
    row['metrics'] = {name: {key: value for key, value in trial.get('metrics', {}).items() if key != 'features'}
                      for name, trial in result['runs'].items()}
    return dict(row, status=row['runs'][f'{modes[0]}/calibrated'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--tier', choices=['smoke', 'regression', 'blind'], default='smoke')
    parser.add_argument('--machine', choices=MACHINES, default='hangprinter_4')
    parser.add_argument('--count', type=int, default=8, help='Fresh blind cases')
    parser.add_argument('--seed', type=int, help='Reproduce a blind draw')
    parser.add_argument('--mode', choices=['dry', 'print', 'both'], default='print')
    parser.add_argument('--controls', action='store_true')
    parser.add_argument('--no-bed-alignment', action='store_true', help='Omit the post-homing bed survey and height map')
    parser.add_argument('--resume', action='store_true', help='Use saved plan and completed calibrations')
    for key, default in DEFAULT_LIMITS.items():
        parser.add_argument('--' + key.replace('_', '-'), type=float, default=default)
    args = parser.parse_args()
    root = args.output.resolve()
    provenance = git_provenance(ROOT)
    sources = dict(simulator=source_hash(), autocal=source_hash(('autocal',), ('.py',)))
    if args.resume:
        plan = json.loads((root / 'plan.json').read_text())
        if (plan['revision'] != provenance['git_revision'] or plan['sources'] != sources
                or plan.get('servo_tracking') != SERVO_TRACKING):
            parser.error('Resume with the recorded sources and Git revision or choose a new directory')
    else:
        if root.exists():
            parser.error('Choose a new directory or use --resume')
        limits = {key: getattr(args, key) for key in DEFAULT_LIMITS}
        if not all(0 < value < float('inf') for value in limits.values()):
            parser.error('Limits must be finite and positive')
        cases = [dict(machine=args.machine, half_width_mm=20, seed=None)]
        if args.tier == 'smoke' and args.machine in SUPPORTED:
            cases[0].update(seed=42, perturbation=dict(low_dz_max_mm=12, top_offset_max_mm=8, stiffness_error=.05))
        if args.tier == 'regression':
            cases = [dict(machine=m, half_width_mm=75, seed=None) for m in MACHINES]
        if args.tier == 'blind':
            if args.machine not in SUPPORTED or args.count < 1:
                parser.error('Blind draws require a base Hangprinter and a positive count')
            seed = args.seed if args.seed is not None else secrets.randbits(63)
            rng = random.Random(seed)
            cases = [dict(machine=args.machine, half_width_mm=rng.randint(35, 120), seed=rng.getrandbits(63))
                     for _ in range(args.count)]
        elif args.seed is not None:
            parser.error('--seed is for blind draws')
        root.mkdir(parents=True)
        plan = dict(tier=args.tier, cases=cases, limits=limits, servo_tracking=SERVO_TRACKING, revision=provenance['git_revision'],
                    dirty=provenance['git_dirty'], sources=sources, align_bed=not args.no_bed_alignment,
                    seed=seed if args.tier == 'blind' else None,
                    modes=['print', 'dry'] if args.mode == 'both' else [args.mode],
                    arms=ARMS if args.controls else ['calibrated'])
        write(root / 'plan.json', plan)
    rows = []
    for index, case in enumerate(plan['cases']):
        folder = root / f"{index:03d}-{case['machine']}"
        folder.mkdir(exist_ok=True)
        previous = folder / 'result.json'
        row = json.loads(previous.read_text()) if previous.exists() else None
        if not row or row['status'] == 'infrastructure-error' or 'infrastructure-error' in row.get('runs', {}).values():
            start = time.monotonic()
            try:
                row = run_case(folder, case, plan['modes'], plan['arms'], plan['limits'], align_bed=plan['align_bed'])
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                row = dict(**case, status='infrastructure-error', reason=str(error))
            row['wall_s'] = time.monotonic() - start
            write(previous, row)
        print(folder.name, row['status'], row.get('reason') or row.get('reasons', {}), flush=True)
        rows.append(row)
        summary = {mode: summarize(rows, mode) for mode in plan['modes']}
        write(root / 'summary.json', dict(summary, cases=rows))
    print(json.dumps(summary, indent=2))
    return int(any(s['success_rate'] != 1 for s in summary.values()) or
               any('infrastructure-error' in r.get('runs', {}).values() for r in rows))


if __name__ == '__main__':
    raise SystemExit(main())
