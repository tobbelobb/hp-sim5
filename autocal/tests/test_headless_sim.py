import json
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import time
import signal

import numpy as np
import pytest

from autocal import autocal as ac
from autocal.headless_sim import HeadlessSimulation
from rerun.chunk import RrdReader
from websockets.sync.client import connect

ROOT = Path(__file__).resolve().parents[2]


def test_headless_implies_sim_and_keeps_fitting_options(tmp_path, monkeypatch):
    captured = {}

    def run(args, machine_type, collector_args, headless):
        captured.update(sim=args.sim, machine=machine_type, precision=args.stable_step_mm,
                        force_contrast=args.force_contrast, no_collect=args.no_collect, headless=headless)
        return 0

    monkeypatch.setattr(ac, '_run_full_auto', run)
    dataset = tmp_path / 'sweeps.json'
    rough = dataset.with_suffix('.rough_bootstrap.json')
    payload = json.dumps(dict(
        version="2.0", machine_type="hangprinter_3", num_anchors=4, dimensions=3,
        sweeps=[dict(id="joint_profile_001", fixed_anchors=[0, 3], fixed_lengths=[0., 0.],
                     drive_anchor=1, sensor_anchor=2, metadata={"sensor_force_profile": True},
                     data_points=[dict(l_drive=0., l_sensor=0.)])],
    ))
    dataset.write_text(payload)
    rough.write_text(payload)
    from autocal.rough_bootstrap import JOINT_SWEEPS, write_bootstrap_state
    write_bootstrap_state(dataset, "complete", checked_rough_path=rough, strategy=JOINT_SWEEPS)
    assert ac.main(['--headless-sim', '--machine-type', 'hangprinter_3', '--no-collect',
                    '--dataset', str(dataset), '--precision', 'high', '--force-contrast']) == 0
    assert captured == dict(sim=True, machine='hangprinter_3', precision=0.5,
                            force_contrast=True, no_collect=True, headless=None)


@pytest.mark.parametrize('flags', [ ['--firmware', 'klipper'], ['--machine-type', 'unknown'] ])
def test_headless_rejects_unavailable_backends(flags):
    with pytest.raises(SystemExit):
        ac.main(['--headless-sim', *flags])


@pytest.mark.parametrize('flags', [[], ['--headless-sim', '--no-collect']])
def test_owned_reference_requires_headless_collection(flags, monkeypatch):
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    with pytest.raises(SystemExit):
        ac.main(['--extended-reference', *flags])


@pytest.mark.parametrize('flags', [[], ['--headless-sim', '--no-collect'],
    ['--headless-sim', '--extended-reference'], ['--headless-sim', '--extended-reference-ws', 'ws://external']])
def test_recording_mode_requires_unambiguous_headless_collection(flags, monkeypatch):
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    with pytest.raises(SystemExit):
        ac.main(['--recording-mode', 'events', *flags])


def test_explicit_recording_mode_rejects_inherited_recorder(monkeypatch):
    monkeypatch.setenv('AUTOCAL_REFERENCE_WS', 'ws://external')
    with pytest.raises(SystemExit):
        ac.main(['--headless-sim', '--recording-mode', 'none'])


def test_failed_lifecycle_retains_clock_error_and_partial_points(tmp_path):
    from argparse import Namespace
    args = Namespace(machine_type='hangprinter_3', find_radii='global', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json', keep_sim_alive=False)
    service = HeadlessSimulation(args, [])
    partial = tmp_path / 'sweeps.json.partial-points.jsonl'
    partial.write_text('{"point":{"l_drive":1}}\n')
    (service.directory / 'clock.json').write_text(json.dumps(dict(wall_s=2., simulated_s=5., error=None)))
    service.__exit__(RuntimeError, RuntimeError('deliberate failure'), None)
    manifest = json.loads((service.directory / 'manifest.json').read_text())
    assert manifest['status'] == 'failed' and manifest['error'] == 'deliberate failure'
    assert manifest['simulated_s'] == 5. and manifest['service_wall_s'] == 2.
    assert not manifest['normal_completion']
    assert partial.read_text() == '{"point":{"l_drive":1}}\n'


def test_rejected_spool_model_fails_parameter_application():
    service = HeadlessSimulation.__new__(HeadlessSimulation)
    service.manifest = {}
    replies = {'M669': 'A:0, -1900, -280', 'M666': 'M666 A1 Q0.0000 K0.0150 V1 R30.00:30.00:30.00:30.00'}
    service.request = lambda kind, line: {'result': {'reply': replies.get(line, '')}}
    service.apply_parameters(['M669 A0:-1900:-280', 'M666 R30:30:30:30 Q0'])
    with pytest.raises(RuntimeError, match='did not accept'):
        service.apply_parameters(['M666 R30:30:30:30 Q0.007'])
    with pytest.raises(RuntimeError, match='did not accept'):
        service.apply_parameters(['M666 R35:35:35:35 Q0'])


@pytest.mark.slow
def test_application_waits_for_a_disconnected_collectors_advance(tmp_path):
    from argparse import Namespace
    import socket
    from urllib.parse import urlsplit
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json', keep_sim_alive=False)
    with HeadlessSimulation(args, []) as service:
        url = urlsplit(service.url)
        with socket.create_connection((url.hostname, url.port)) as client:
            body = json.dumps({'seconds': 60}).encode()
            client.sendall(f'POST /advance HTTP/1.1\r\nHost: localhost\r\nContent-Length: {len(body)}\r\n\r\n'.encode() + body)
            # The clock proves the advance is running before disconnecting.
            deadline = time.monotonic() + 15
            clock = service.directory / 'clock.json'
            while not clock.exists() or json.loads(clock.read_text()).get('total_steps', 0) < 1000:
                assert time.monotonic() < deadline
                time.sleep(.01)
        service.apply_parameters(['M669 A0:-1900:-280'])
        assert service.request('status')['total_steps'] == 30000
        assert service.manifest['applied_parameters'] == ['M669 A0:-1900:-280']


@pytest.mark.slow
@pytest.mark.parametrize('layering', [False, True])
@pytest.mark.parametrize('machine', ['hangprinter_3', 'hangprinter_4'])
def test_headless_geometry_and_control_settings_survive_reset(tmp_path, layering, machine):
    from argparse import Namespace
    args = Namespace(machine_type=machine, find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     buildup_factor=0, keep_sim_alive=False)
    collector_args = ['--line-layering'] if layering else []
    with HeadlessSimulation(args, collector_args) as service:
        initial = service.request('status')
        assert initial['settings']['physicsSubsteps'] == 1
        assert initial['settings']['enableLayering'] is layering
        applied = service.request('payload', payload={'type': 'simulation_settings', 'closedLoopMotorsEnabled': True, 'physicsSubsteps': 4})
        assert applied['result']['simulationSettings']['physicsSubsteps'] == 4
        assert applied['result']['simulationSettings']['closedLoopMotorsEnabled'] is True
        service.request('payload', payload={'type': 'reset'})
        reset = service.request('status')
        assert reset['epoch'] == 1
        assert reset['settings']['enableLayering'] is layering
        assert reset['settings']['closedLoopMotorsEnabled'] is True
        assert reset['settings']['physicsSubsteps'] == 4
        assert reset['settings']['effectivePhysicsSubsteps'] == 4
        assert reset['baked_scene_sha256'] == initial['baked_scene_sha256']
        service.request('payload', payload={'type': 'simulation_settings', 'lineLayeringEnabled': not layering})
        toggled = service.request('status')
        assert toggled['epoch'] == 2 and toggled['settings']['enableLayering'] is not layering
        assert toggled['settings']['closedLoopMotorsEnabled'] is True
        assert toggled['settings']['physicsSubsteps'] == 4
        assert 'solverIterations' not in toggled['settings']
        assert toggled['baked_scene_sha256'] != initial['baked_scene_sha256']
    assert service.manifest['initial_baked_scene_sha256'] == initial['baked_scene_sha256']
    assert service.manifest['baked_scene_sha256'] == hashlib.sha256(
        (service.directory / service.manifest['baked_scene_file']).read_bytes()).hexdigest()
    assert (service.directory / 'baked-scene.usda').exists()


def recorded_events(path, source):
    chunks = RrdReader(path).stream().filter(content=f'/autocal/{source}', components='event_json').to_chunks()
    events = [json.loads(value[0]) for chunk in chunks for value in chunk.to_record_batch().column('event_json').to_pylist()]
    return sorted(events, key=lambda event: (event['wall_time_ms'], event.get('monotonic_ms', 0)))


@pytest.mark.slow
@pytest.mark.parametrize('mode', [None, 'none', 'events', 'sampled', 'full'])
def test_headless_recording_modes_preserve_events_resets_and_finalization(tmp_path, monkeypatch, mode):
    from argparse import Namespace
    from autocal import extended_reference
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     keep_sim_alive=False, extended_reference=mode is None, recording_mode=mode)
    with HeadlessSimulation(args, []) as service:
        extended_reference.emit('run_start', test=True)
        service.request('advance', seconds=.05)
        service.request('gcode', line='M569.3 P40.0')
        service.request('payload', payload={'type': 'reset'})
        service.request('payload', payload={'type': 'set_speed_scale', 'value': 25})
        state = service.request('advance', seconds=.01)
        assert state['step'] == 5 and state['collector_time_s'] == pytest.approx(.06)
        assert state['simulated_s'] == pytest.approx(.06)
        assert state['settings']['timeScale'] == 25
        extended_reference.emit('run_complete', returncode=0)
    assert 'AUTOCAL_REFERENCE_WS' not in os.environ
    assert service.manifest['recording_mode'] == (mode or 'full')
    traces = [json.loads(line) for line in (service.directory / 'events.jsonl').read_text().splitlines()]
    assert {'gcode_send', 'gcode_reply', 'encoder_response', 'service_stopped'} <= {row['type'] for row in traces}
    for pid in service.manifest['services']:
        with pytest.raises(ProcessLookupError):
            os.kill(pid, 0)
    if mode == 'none':
        assert service.recorder is None
        assert not list(service.directory.glob('*.rrd'))
        assert not service.manifest.get('recordings')
        return
    assert service.manifest['physics_returncode'] == 0
    assert service.manifest['recording_drained']
    recording, = service.manifest['recordings']
    assert recording['backend'] == 'headless-js' and recording['status'] == 'finalized'
    assert recording['autocal_complete'] and not recording['rejected_messages']
    if mode == 'events':
        assert recording['physics_samples'] == 0 and recording['recording_mode'] == 'events'
        assert not recording.get('headless_segments')
    else:
        assert [segment['generation'] for segment in recording['headless_segments']] == [0, 1]
        assert recording['sample_stride'] == (100 if mode == 'sampled' else 10)
        assert recording['geometry_detail'] == 'compact'
        assert recording['physics_samples'] == (2 if mode == 'sampled' else 4)
    path = recording['rrd']
    assert len(RrdReader(path).recordings()) == 1
    events = recorded_events(path, 'headless')
    assert sum(event['kind'] == 'scene_context' for event in events) == 2
    assert events[-1]['kind'] == 'service_stopped'
    assert events[-1]['sim_time_s'] == pytest.approx(.01)
    assert all(event['sim_time_source'] == 'headless.researchClock' for event in events)
    encoder_events = [event for event in events if event['kind'] == 'encoder_response_sent']
    assert encoder_events and all(event['payload']['simulationClock']['source'] == 'headless.researchClock' for event in encoder_events)
    python_events = recorded_events(path, 'python')
    assert {event['kind'] for event in python_events} == {'headless_start', 'artifact', 'run_start', 'run_complete'}
    artifacts = {Path(event['payload']['path']).name: event['payload']['content'] for event in python_events if event['kind'] == 'artifact'}
    assert set(artifacts) == {'scene.usda', 'baked-scene.usda', 'firmware-config.g'}
    assert all(artifacts.values())
    clocks = RrdReader(path).stream().filter(content='/clocks/headless/flight_recorder', components='Scalars:scalars').to_chunks()
    assert bool(clocks) is (mode != 'events')
    assert all('wall_time' in chunk.timeline_names for chunk in clocks)


@pytest.mark.parametrize('stop_reason', ['patience', 'stable-estimate', 'joint-validation'])
def test_every_automatic_stop_reason_is_a_normal_completion(tmp_path, stop_reason):
    """The loop's early consensus stop is as normal a completion as patience."""
    from argparse import Namespace
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     keep_sim_alive=False)
    service = HeadlessSimulation(args, [])
    service.manifest.update(stop_reason=stop_reason, applied_parameters=['M669'])
    service.__exit__(None, None, None)
    assert service.manifest['status'] == 'complete' and service.manifest['normal_completion']


@pytest.mark.parametrize('stop_reason', ['stable-estimate', 'joint-validation'])
def test_unapplied_run_is_not_a_normal_completion(tmp_path, stop_reason):
    """A stop reason alone is not acceptance evidence; applied parameters are."""
    from argparse import Namespace
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     keep_sim_alive=False)
    service = HeadlessSimulation(args, [])
    service.manifest.update(stop_reason=stop_reason)
    service.__exit__(None, None, None)
    assert not service.manifest['normal_completion']


@pytest.mark.slow
@pytest.mark.parametrize('keep_alive', [False, True])
def test_extended_headless_rejects_crash_after_last_request(tmp_path, monkeypatch, keep_alive):
    from argparse import Namespace
    from autocal import extended_reference
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     keep_sim_alive=keep_alive, extended_reference=True)
    with pytest.raises(RuntimeError, match='Headless physics exited with status -9'):
        with HeadlessSimulation(args, []) as service:
            extended_reference.emit('run_start', test=True)
            service.request('advance', seconds=.05)
            service.manifest.update(stop_reason='patience', applied_parameters=['M669'])
            extended_reference.emit('run_complete', returncode=0)
            service.physics.kill()
            assert service.physics.wait(timeout=15) == -signal.SIGKILL
            # No further requests: shutdown must reject the stale successful clock.
    manifest = json.loads((service.directory / 'manifest.json').read_text())
    assert manifest['status'] == 'failed' and not manifest['normal_completion']
    assert manifest['physics_returncode'] == -signal.SIGKILL
    assert not manifest['recording_drained'] and not manifest['kept_alive']
    assert 'Headless physics exited with status -9' in manifest['service_error']
    assert 'did not confirm recording drain' in manifest['recording_error']
    recording, = manifest['recordings']
    assert recording['status'] == 'finalized'
    assert not any(event['kind'] == 'service_stopped' for event in recorded_events(recording['rrd'], 'headless'))
    assert 'AUTOCAL_REFERENCE_WS' not in os.environ
    for pid in manifest['services']:
        with pytest.raises(ProcessLookupError):
            os.kill(pid, 0)


def test_extended_headless_requires_drain_even_with_zero_exit_status(tmp_path, monkeypatch):
    from argparse import Namespace
    from types import SimpleNamespace
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json', keep_sim_alive=False)
    service = HeadlessSimulation(args, [])
    service.reference_url = 'ws://unused'
    service.physics = SimpleNamespace(returncode=0, poll=lambda: 0)
    service.manifest.update(stop_reason='patience', applied_parameters=['M669'])
    (service.directory / 'clock.json').write_text(json.dumps(dict(wall_s=2., error=None)))
    service.__exit__(None, None, None)
    assert service.manifest['status'] == 'complete' and service.manifest['normal_completion']
    assert 'did not confirm recording drain' in service.manifest['recording_error']
    assert service.manifest['physics_returncode'] == 0


@pytest.mark.slow
def test_extended_headless_continues_when_recorder_disconnects(tmp_path, monkeypatch):
    from argparse import Namespace
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     keep_sim_alive=False, extended_reference=True)
    with HeadlessSimulation(args, []) as service:
        service.recorder.terminate()
        service.recorder.wait(timeout=15)
        result = service.request('advance', seconds=.1)
    assert 'Flight recorder disconnected' in result['recording_error']
    assert service.manifest['status'] == 'complete'
    assert 'Flight recorder disconnected' in service.manifest['recording_error']


def test_recorder_readiness_failure_is_nonfatal(tmp_path, monkeypatch):
    from argparse import Namespace
    from types import SimpleNamespace
    monkeypatch.delenv('AUTOCAL_REFERENCE_WS', raising=False)
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                     recording_mode='events')
    service = HeadlessSimulation(args, [])
    monkeypatch.setattr(service, 'spawn', lambda *args: SimpleNamespace(poll=lambda: 1))
    monkeypatch.setattr('autocal.headless_sim.free_port', lambda: 9877)
    monkeypatch.setattr('websockets.sync.client.connect', lambda *args, **kwargs: (_ for _ in ()).throw(OSError('unavailable')))
    service._start_owned_recorder()
    assert service.reference_url is None
    assert 'Reference recorder did not start' in service.manifest['recording_error']
    assert 'AUTOCAL_REFERENCE_WS' not in os.environ


@pytest.mark.slow
def test_headless_uses_external_recorder_and_preserves_collector_clock(tmp_path, monkeypatch):
    from argparse import Namespace
    from autocal.headless_sim import free_port
    port = free_port()
    url = f'ws://127.0.0.1:{port}'
    with (tmp_path / 'recorder.log').open('w') as output:
        recorder = subprocess.Popen([sys.executable, 'scripts/hangprinter_flight_recorder.py',
            '--extended-reference', '--no-viewer', '--sample-stride', '1', '--geometry-detail', 'full',
            '--port', str(port), '--output', str(tmp_path)], cwd=ROOT, stdout=output, stderr=output)
    try:
        deadline = time.monotonic() + 15
        while True:
            try:
                with connect(url, open_timeout=1, close_timeout=1):
                    break
            except OSError:
                assert recorder.poll() is None, (tmp_path / 'recorder.log').read_text()
                assert time.monotonic() < deadline
                time.sleep(.05)
        monkeypatch.setenv('AUTOCAL_REFERENCE_WS', url)
        args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                         rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json',
                         keep_sim_alive=False, extended_reference=False)
        with HeadlessSimulation(args, []) as service:
            service.request('payload', payload={'type': 'set_speed_scale', 'value': 25})
            subprocess.run(['node', '--input-type=module', '-e', """
                import {createHeadlessBridge} from './autocal/control/primitives/headless_bridge.mjs';
                import {createReferenceLogger} from './autocal/control/primitives/extended_reference.mjs';
                const bridge = await createHeadlessBridge(process.argv[1]);
                const log = createReferenceLogger();
                await bridge.simulationClock.sleep(10);
                log.emit('gcode_send', {commandId: 'live-test', line: 'M115'}, bridge.simulationClock);
                log.emit('gcode_reply', {commandId: 'live-test', result: await bridge.sendGcodeLine('M115')}, bridge.simulationClock);
                await log.close();
            """, service.url], cwd=ROOT, check=True, timeout=15)
        assert recorder.poll() is None
        assert not service.manifest['owned_recorder']
    finally:
        recorder.terminate()
        recorder.wait(timeout=15)
    manifest, = [json.loads(path.read_text()) for path in tmp_path.glob('hangprinter-*.json')]
    assert manifest['status'] == 'finalized' and not manifest['rejected_messages']
    assert manifest['sample_stride'] == 1 and manifest['geometry_detail'] == 'full'
    assert manifest['end_step'] == 5 and manifest['end_time_s'] == pytest.approx(.01)
    events = recorded_events(manifest['rrd'], 'collector')
    assert [event['kind'] for event in events] == ['gcode_send', 'gcode_reply']
    assert all(event['sim_time_s'] == pytest.approx(.01) for event in events)
    assert all(event['sim_time_source'] == 'collector.headless.collectorClock' for event in events)
    assert all(event['sim_time_observed_wall_ms'] is not None for event in events)


@pytest.mark.slow
@pytest.mark.heavy
def test_fresh_hp3_full_auto_global_radii_and_matched_browser_collection(tmp_path):
    """No seed dataset, manual stopping, shortened collection or acceptance threshold."""
    dataset = tmp_path / 'hp3' / 'sweeps.json'
    log = tmp_path / 'full-auto.stdout.log'
    with log.open('w') as output:
        result = subprocess.run([sys.executable, 'autocal/autocal.py', '--headless-sim', '--extended-reference',
                                 '--machine-type', 'hangprinter_3', '--dataset', str(dataset),
                                 '--find-radii', 'global', '--base-radii', '30',
                                 '--buildup-factor', '0.636619', '--r0-bounds', '39,40'],
                                cwd=ROOT, stdout=output, stderr=output, timeout=1800)
    assert result.returncode == 0, log.read_text()[-4000:]
    manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
    assert manifest['normal_completion'] and manifest['status'] == 'complete'
    assert manifest['stop_reason'] in ('patience', 'stable-estimate')
    assert manifest['epoch'] == 1  # reset once before bootstrap, same world for later sweeps
    assert manifest['simulated_s'] > 0 and manifest['wall_s'] > 0
    assert manifest['firmware_config'] == 'sys/config_hp3_w_line_layers.g'
    assert [command.split()[0] for command in manifest['applied_parameters']] == ['M669', 'M666']
    assert '39.' in manifest['firmware_final']['M666']
    assert all(len(manifest[key]) == 64 for key in ('source_sha256', 'autocal_source_sha256',
                'scene_sha256', 'baked_scene_sha256', 'firmware_config_sha256', 'rrf_sha256'))
    data = json.loads(dataset.read_text())
    assert len(data['sweeps']) > 3
    assert all(len(sweep['data_points']) == 20 for sweep in data['sweeps'][:3])
    tuning = data['config']['force_tuning']
    assert tuning['auto_tuned']
    for pid in manifest['services']:
        with pytest.raises(ProcessLookupError):
            os.kill(pid, 0)
    iterations = [json.loads(line) for line in dataset.with_name('sweeps.full_auto_log.jsonl').read_text().splitlines()]
    decisions = [row['decision'] for row in iterations if 'decision' in row]
    assert 'collect' in decisions and decisions[-1] == 'accept'
    assert any(row.get('runs', [{}])[0].get('settings', {}).get('find_radii') == 'global' for row in iterations)
    recording, = manifest['recordings']
    assert recording['status'] == 'finalized' and recording['autocal_complete']
    assert recording['backend'] == 'headless-js' and not recording['rejected_messages']
    assert recording['physics_samples'] > 0 and recording['event_count'] > 0
    assert len(RrdReader(recording['rrd']).recordings()) == 1
    events = recorded_events(recording['rrd'], 'collector')
    assert sum(event['kind'] == 'measurement' for event in events) >= sum(len(sweep['data_points']) for sweep in data['sweeps'])
    assert sum(event['kind'] == 'collection_complete' for event in events) > 1
    python_events = recorded_events(recording['rrd'], 'python')
    artifacts = {event['payload']['path']: event['payload']['content'] for event in python_events if event['kind'] == 'artifact'}
    for path in (dataset, dataset.with_name('sweeps.full_auto.log'), dataset.with_name('sweeps.full_auto_log.jsonl')):
        assert artifacts[str(path)] == path.read_text()
    assert any(Path(path).is_relative_to(dataset.with_name('sweeps.stages')) for path in artifacts)
    assert any(event['kind'] == 'run_complete' for event in python_events)
    parity = tmp_path / 'browser'
    result = subprocess.run(['node', 'tests/parity3d/browser_collection.mjs', str(dataset), str(parity)],
                            cwd=ROOT, capture_output=True, text=True, timeout=900)
    assert result.returncode == 0, result.stdout + result.stderr
    comparison = json.loads((parity / 'parity.json').read_text())
    assert comparison['passed'] and comparison['points'] == 60 and comparison['sweeps'] == 3


@pytest.mark.slow
@pytest.mark.heavy
def test_interrupted_bootstrap_preserves_points_and_stops_owned_services(tmp_path):
    dataset = tmp_path / 'sweeps.json'
    output = (tmp_path / 'stdout.log').open('w')
    process = subprocess.Popen([sys.executable, 'autocal/autocal.py', '--headless-sim', '--extended-reference',
        '--machine-type', 'hangprinter_3', '--dataset', str(dataset), '--find-radii', 'global',
        '--base-radii', '30', '--buildup-factor', '0.636619', '--r0-bounds', '39,40', '--collector-args',
        '--no-auto-tune-force', '--force-low', '0.01', '--force-mid', '0.23', '--force-max', '9.2',
        '--max-travel-mm', '300'], cwd=ROOT, stdout=output, stderr=output)
    try:
        journal = Path(f'{dataset}.partial-points.jsonl')
        deadline = time.monotonic() + 180
        while not journal.exists() or not journal.stat().st_size:
            assert process.poll() is None, (tmp_path / 'stdout.log').read_text()
            assert time.monotonic() < deadline
            time.sleep(.1)
        process.send_signal(signal.SIGTERM)
        assert process.wait(timeout=15) == 130
        manifest = json.loads(dataset.with_suffix('.headless').joinpath('manifest.json').read_text())
        assert manifest['status'] == 'interrupted' and not manifest['normal_completion']
        assert manifest['simulated_s'] > 0
        recording, = manifest['recordings']
        assert recording['status'] == 'finalized' and not recording['autocal_complete']
        assert recording['physics_samples'] > 0 and not recording['rejected_messages']
        records = [json.loads(line) for line in journal.read_text().splitlines()]
        assert records and all('config' in record and 'point' in record for record in records)
        for pid in manifest['services']:
            with pytest.raises(ProcessLookupError):
                os.kill(pid, 0)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            process.wait(timeout=15)
        output.close()


@pytest.mark.parametrize("machine,stem,scene", [
    ("v3", "hp3", "hp3"), ("v4", "hp4", "hp4"),
    ("four_high_anchors", "skycam", "four_high_anchors"),
    ("cube_corners", "cubecorners", "cubecorners"),
    ("slideprinter", "slideprinter", "calibration/slideprinter"),
])
@pytest.mark.parametrize("layered", [False, True])
def test_headless_config_matches_scene(tmp_path, monkeypatch, machine, stem, scene, layered):
    from argparse import Namespace
    monkeypatch.delenv("AUTOCAL_RRF_SIM_CONFIG", raising=False)
    args = Namespace(machine_type=machine, rrf_config=None, config=None, dataset=tmp_path / "sweeps.json")
    service = HeadlessSimulation(args, ["--line-layering"] if layered else [])
    assert service.config == f"sys/config_{stem}{'_w_line_layers' if layered else ''}.g"
    assert service.scene.relative_to(ROOT / "public/usd_scenes").as_posix() == f"{scene}.usda"


def test_scene_override_is_recorded(tmp_path, monkeypatch):
    from argparse import Namespace
    scene = tmp_path / 'custom.usda'
    scene.write_text('#usda 1.0\n')
    monkeypatch.setenv('HP_SIM5_AUTOCAL_SCENE', str(scene))
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off',
                     rrf_config=None, config=None, dataset=tmp_path / 'sweeps.json', keep_sim_alive=False)
    service = HeadlessSimulation(args, [])
    assert service.scene == scene
    assert service.manifest['scene'] == str(scene)


def test_simulated_seconds_follows_latest_service_snapshot(tmp_path):
    service = HeadlessSimulation.__new__(HeadlessSimulation)
    service.directory = tmp_path
    assert service.simulated_seconds() is None
    (tmp_path / 'clock.json').write_text(json.dumps(dict(simulated_s=5.5, wall_s=1.)))
    assert service.simulated_seconds() == 5.5


@pytest.mark.slow
def test_spool_history_continues_across_collector_restarts(tmp_path):
    from argparse import Namespace
    from autocal._autocal_common import _merge_sweep_datasets
    from autocal.flex import FlexModel
    from autocal.pose_fit import dataset_spool_corrections
    args = Namespace(machine_type='hangprinter_3', find_radii='off', find_buildup_factor='off', rrf_config=None,
                     config=None, dataset=tmp_path / 'sweeps.json', buildup_factor=0, keep_sim_alive=False)
    collector_args = []
    with HeadlessSimulation(args, collector_args):
        for k in (1, 2):  # each collector process is a new trace session
            subprocess.run(['node', 'autocal/control/cli/collect_sweep_data.mjs', '--machineType', 'hangprinter_3',
                            '--maxSweeps', '1', '--sweepPoints', '3', '--fixed-targets', '0', '--force-low', '1',
                            '--force-mid', '5', '--force-max', '10', '--return-to-origin',
                            '--output-file', str(tmp_path / f'{k}.json'), *collector_args],
                           cwd=ROOT, check=True, capture_output=True, timeout=300)
    first, second = (json.loads((tmp_path / f'{k}.json').read_text()) for k in (1, 2))
    # The merge rejects a session that starts away from where the previous one stopped.
    merged = _merge_sweep_datasets(first, second)
    assert [trace['session_id'] for trace in merged['spool_trace']] == [
        first['spool_trace'][0]['session_id'], second['spool_trace'][0]['session_id']]
    model = FlexModel.from_m666(merged['config']['m666_before_data_collection'], num_axes=merged['num_anchors'])
    assert model.has_spool_physics
    assert np.isfinite(dataset_spool_corrections(merged, model)).all()
