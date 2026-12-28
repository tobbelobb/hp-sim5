"""Repeatable, bounded native experiments with numeric and Rerun evidence."""
import hashlib
from importlib.metadata import version
import json
import math
import os
from pathlib import Path
import platform
import re
import time
import uuid
import warnings

from hp_sim5_sim.provenance import git_provenance
from hp_sim5_sim.storage import EXPERIMENTS_DIR, LOCAL_STORE_DIR, utc_now_iso

from .js_physics import JSPhysics
from .mirror import World, apply_state, capture_snapshot, sample  # noqa: F401 - re-exported API
from .recording import RerunSystem, blueprint

DEFAULT_SCENE = 'public/usd_scenes/hp3.usda'
MAX_STEPS = 10_000


def encode(value):
    return json.dumps(value, allow_nan=False, sort_keys=True)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def write_json(path, value):
    path.write_text(encode(value) + '\n')


def repo_path(root, value):
    path = (root / value).resolve()
    shared = (root / LOCAL_STORE_DIR / EXPERIMENTS_DIR).resolve()
    if not (path.is_relative_to(root.resolve()) or path.is_relative_to(shared)):
        raise ValueError('Input paths must be inside the repository')
    return path


def run_directory(root, run_id, *, existing=False):
    if not re.fullmatch(r'[0-9a-f]{32}', run_id):
        raise ValueError('Use the run_id returned by run_experiment')
    root = Path(root)
    stores = [root / LOCAL_STORE_DIR / EXPERIMENTS_DIR]
    if existing:
        if session := os.environ.get('HP_SIM5_SESSION_DIR'):
            stores.append(Path(session) / EXPERIMENTS_DIR)
        stores.append(root / 'research/output/scratch/experiments')
    for store in stores:
        output = store.resolve()
        directory = (output / run_id).resolve()
        if not directory.is_relative_to(output):
            raise ValueError('Experiment paths must stay inside the experiment output directory')
        if not existing or (directory / 'manifest.json').is_file():
            return directory
    raise FileNotFoundError(f'Experiment manifest not found: {run_id}')


def validate_commands(commands, axes, steps):
    if not isinstance(commands, list):
        raise ValueError('commands must be an array with at most one record per step')
    for command in commands:
        _validate_command(command, axes)
    # An Idle entry occupies `steps` physics steps; every other entry one.
    if sum(command['steps'] if command.get('type') == 'Idle' else 1 for command in commands) > steps:
        raise ValueError('commands must be an array with at most one record per step')


# One scheduled entry (integrations/shared/scheduledCommands.js): a command, an Idle run
# holding the targets for `steps` physics steps, or a Frame applying commands in one step.
def _validate_command(command, axes, in_frame=False):
    if not isinstance(command, dict):
        raise ValueError('Each command must be an object; {} holds the current targets')
    kind = command.get('type', '')
    if kind == 'Idle' and not in_frame:
        steps = command.get('steps')
        if set(command) - {'type', 'steps'} or isinstance(steps, bool) or not isinstance(steps, int) or steps < 1:
            raise ValueError('Idle holds the targets for a positive whole number of steps')
        return
    if kind == 'Frame' and not in_frame:
        if set(command) - {'type', 'commands'} or not isinstance(command.get('commands'), list):
            raise ValueError('Frame applies a list of commands in one step')
        for entry in command['commands']:
            _validate_command(entry, axes, in_frame=True)
        return
    if kind not in ('', 'Move', 'Add to reference', 'SetTorqueMode', 'SetPositionMode'):
        raise ValueError(f'Unsupported command type: {kind}')
    numeric = {'E', 'torqueNm'} | axes
    if kind == 'SetPositionMode':
        numeric.add('holdReferenceRad')
    allowed = numeric | {'type', 'axes', 'axis'}
    if set(command) - allowed:
        raise ValueError(f'Unknown command fields: {sorted(set(command) - allowed)}')
    nested = command.get('axes', {})
    if not isinstance(nested, dict) or set(nested) - axes:
        raise ValueError(f'axes must map known motor axes: {sorted(axes)}')
    numbers = [v for k, v in command.items() if k in numeric]
    numbers += list(nested.values())
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in numbers):
        raise ValueError('Motor angles, extrusion and torque must be finite numbers')
    if kind in ('SetTorqueMode', 'SetPositionMode') and command.get('axis') not in axes:
        raise ValueError(f'Mode changes require a known axis: {sorted(axes)}')
    if kind == '' and (nested or set(command) & axes):
        raise ValueError('Motor angle commands require type Move or Add to reference')


def metrics(samples):
    initial, final = samples[0], samples[-1]
    positions = {frame['path']: frame['position'] for frame in initial['effectors']}
    return {
        'effector_displacement_m': {frame['path']: math.dist(positions[frame['path']], frame['position'])
                                   for frame in final['effectors']},
        'peak_cable_force_n': max((force for row in samples for cable in row['cables']
                                   for force in cable['segment_forces_n']), default=0.),
        'peak_abs_length_error_m': max((abs(cable['lengths_m']['error']) for row in samples for cable in row['cables']
                                        if cable['lengths_m']['error'] is not None), default=0.),
        'peak_abs_tracking_error_rad': max((abs(motor['tracking_error_rad']) for row in samples for motor in row['motors']
                                            if motor['tracking_error_rad'] is not None), default=0.),
        'total_missed_step_slips': max(sum(motor['missed_step_slips'] for motor in row['motors']) for row in samples),
    }


def scene_motor_axes(source):
    from pxr import Sdf, Usd
    layer = Sdf.Layer.CreateAnonymous('.usda')
    layer.ImportFromString(source)
    stage = Usd.Stage.Open(layer)
    return {prim.GetName().removeprefix('Spool') for prim in stage.Traverse()
            if 'Spool' in (prim.GetAttribute('ecs:tags').Get() or [])}


def run_experiment(root, scene=DEFAULT_SCENE, *, steps=200, dt=None, commands=None, label='', record=True):
    root = Path(root).resolve()
    if isinstance(steps, bool) or not isinstance(steps, int) or not 1 <= steps <= MAX_STEPS:
        raise ValueError(f'steps must be an integer in [1, {MAX_STEPS}]')
    if dt is not None and (isinstance(dt, bool) or not isinstance(dt, (int, float)) or not math.isfinite(dt) or dt <= 0):
        raise ValueError('dt must be positive and finite')
    scene_path = repo_path(root, scene)
    if scene_path.is_relative_to(root):
        scene_ref = scene_path.relative_to(root)
    else:
        shared = Path(LOCAL_STORE_DIR) / EXPERIMENTS_DIR
        scene_ref = shared / scene_path.relative_to((root / shared).resolve())
    commands = [] if commands is None else commands
    frozen_scene = scene_path.read_text()
    validate_commands(commands, scene_motor_axes(frozen_scene), steps)
    started = time.perf_counter()
    run_id = uuid.uuid4().hex
    directory = run_directory(root, run_id)
    directory.mkdir(parents=True)
    (directory / 'scene.usda').write_text(frozen_scene)
    write_json(directory / 'commands.json', commands)
    source = hashlib.sha256()
    for path in sorted((root / 'src/python').rglob('*.py')):
        source.update(str(path.relative_to(root)).encode() + b'\0' + path.read_bytes())
    manifest = {'schema_version': 2, 'backend': 'headless-js', 'physics_engine': 'rust-native',
                'run_id': run_id, 'label': label, 'status': 'running',
                'scene': str(scene_ref), 'scene_generation': 0, 'steps': steps, 'dt_s': dt,
                'commands_sha256': digest(encode(commands).encode()), 'scene_sha256': digest(frozen_scene.encode()),
                'python_source_sha256': source.hexdigest(), **git_provenance(root),
                'python': platform.python_version(), 'platform': platform.platform(),
                'packages': {name: version(name) for name in ('numpy', 'rerun-sdk')},
                'construction_wall_s': time.perf_counter() - started, 'record': record,
                'artifacts': {name: str(directory / file) for name, file in
                              [('manifest', 'manifest.json'), ('scene', 'scene.usda'), ('commands', 'commands.json'),
                               ('telemetry', 'telemetry.jsonl'), ('snapshot', 'final.json')]}}
    if session := os.environ.get('HP_SIM5_SESSION_DIR'):
        manifest['investigation'] = Path(session).name
    recording = None
    physics = None
    write_json(directory / 'manifest.json', manifest)
    try:
        native_started = time.perf_counter()
        physics = JSPhysics(root, directory, scene_path, dt=dt)
        state = physics.request(dt=dt)
        validate_commands(commands, set(state['axes']), steps)
        dt = state['dt_s'] if dt is None else dt
        manifest.update(dt_s=dt, scene_generation=state.get('scene_generation', 0),
                        physics_engine=physics.physics_engine, physics_artifact=physics.physics_artifact,
                        js_physics_source_sha256=physics.physics_host_sha256)
        manifest['construction_wall_s'] += time.perf_counter() - native_started
        world = World()
        apply_state(world, state)
        if record:
            import rerun as rr
            recording = rr.RecordingStream('hp-sim5 research', recording_id=run_id)
            recording.set_sinks(rr.FileSink(directory / 'recording.rrd'), default_blueprint=blueprint())
            recording.log('experiment', rr.TextDocument(encode(manifest)), static=True)
            manifest['artifacts']['rrd'] = str(directory / 'recording.rrd')
            recorder = RerunSystem(recording)
        samples = []
        started = time.perf_counter()
        with warnings.catch_warnings(record=True) as caught, (directory / 'telemetry.jsonl').open('w') as output:
            warnings.simplefilter('always')
            for step in range(steps + 1):
                if step:
                    state = physics.request(steps=1, commands=commands if step == 1 else ())
                    apply_state(world, state)
                if record:
                    recorder.update(world, dt if step else 0.)
                row = sample(world, step, dt)
                output.write(encode(row) + '\n')  # rejects non-finite state
                samples.append(row)
            manifest['warnings'] = sorted({str(item.message) for item in caught})
        if recording is not None:
            recorder.flush()
        manifest.update(status='complete', metrics=metrics(samples), simulation_wall_s=time.perf_counter() - started)
        write_json(directory / 'final.json', capture_snapshot(world))
        if recording is not None:
            recording.flush(timeout_sec=5)
    except Exception as error:
        manifest.update(status='failed', error=str(error))
        raise
    finally:
        if physics is not None:
            physics.close()
        if recording is not None:
            recorder.flush()
            recording.disconnect()
        manifest['finished_at'] = utc_now_iso()
        write_json(directory / 'manifest.json', manifest)
    return manifest


def read_run(root, run_id, start_step=None, limit=20):
    directory = run_directory(root, run_id, existing=True)
    manifest = json.loads((directory / 'manifest.json').read_text())
    if start_step is None:
        return manifest
    if not 0 <= start_step <= manifest['steps'] or not 1 <= limit <= 100:
        raise ValueError('start_step must be inside the run; limit must be in [1, 100]')
    with (directory / 'telemetry.jsonl').open() as file:
        return {'run_id': run_id, 'samples': [json.loads(line) for i, line in enumerate(file)
                                            if start_step <= i < start_step + limit]}


def compare_runs(root, baseline_id, candidate_id):
    baseline, candidate = [read_run(root, run_id) for run_id in (baseline_id, candidate_id)]
    if any(run['status'] != 'complete' for run in (baseline, candidate)):
        raise ValueError('Only complete runs can be compared')
    if (baseline['steps'], baseline['dt_s']) != (candidate['steps'], candidate['dt_s']):
        raise ValueError('Compare runs with identical steps and dt')
    before, after = [read_run(root, run['run_id'], run['steps'], 1)['samples'][0] for run in (baseline, candidate)]
    positions = {frame['path']: frame['position'] for frame in before['effectors']}
    if set(positions) != {frame['path'] for frame in after['effectors']}:
        raise ValueError('Compare runs with identical effector identities')
    return {'baseline_id': baseline_id, 'candidate_id': candidate_id,
            'changed_inputs': [key for key in ('scene_sha256', 'commands_sha256', 'python_source_sha256', 'packages',
                                              'record', 'backend', 'physics_engine', 'physics_artifact',
                                              'js_physics_source_sha256')
                               if baseline.get(key) != candidate.get(key)],
            'metric_delta_candidate_minus_baseline': {key: candidate['metrics'][key] - value
                                                      for key, value in baseline['metrics'].items() if isinstance(value, (int, float))},
            'final_effector_distance_m': {frame['path']: math.dist(positions[frame['path']], frame['position'])
                                          for frame in after['effectors']},
            'interpretation': 'Differences are observations. A smaller error/force is not automatically a better calibration.'}
