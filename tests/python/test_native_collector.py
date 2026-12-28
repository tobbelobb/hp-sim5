import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from autocal.tools.anchor_errors import parse_anchor_coordinates
from hp_sim5_research.mirror import EncoderComponent, StepperMotorComponent, capture_snapshot as capture_machine_snapshot
from hp_sim5_research.configuration import world_configuration
from hp_sim5_research.session import NativeSession
from hp_sim5_research.services import RuntimeService
from hp_sim5_research.validation import validate_collection
from hp_sim5_research.experiments import sample

ROOT = Path(__file__).resolve().parents[2]

pytestmark = pytest.mark.slow


@pytest.mark.asyncio
async def test_bridge_encoder_order_unwrapping_and_diagnostic_offset(tmp_path):
    session = NativeSession(ROOT, tmp_path)
    try:
        for index, axis in enumerate('ABCD'):
            entity = session.remote.axis_to_entity[axis][0]
            session.world.get_component(entity, EncoderComponent).angle = (index + 2) * math.tau + .1
            session.world.get_component(entity, StepperMotorComponent).missed_step_encoder_offset = .5
        response = await session.handle({'type': 'encoder_request', 'requestId': 7, 'axes': ['D', 'A', 'Q', 'B']})
        assert response['requestId'] == 7
        assert response['anglesDeg'] == pytest.approx([math.degrees(5 * math.tau + .1),
                                                       math.degrees(2 * math.tau + .1), None,
                                                       math.degrees(3 * math.tau + .1)])
        assert session.step == 0
        row = sample(session.world, 0, session.dt)['motors'][0]
        assert row['encoder_angle_rad'] - row['diagnostic_encoder_angle_rad'] == pytest.approx(.5)
    finally:
        session.close()


@pytest.mark.asyncio
async def test_persistent_world_batch_motion_barrier_and_advance(tmp_path):
    session = NativeSession(ROOT, tmp_path)
    try:
        world = session.world
        await session.handle({'commands': [{'type': 'Move', 'A': .001}, {},
                                          {'type': 'SetTorqueMode', 'axis': 'B', 'torqueNm': -.001,
                                           'driver': 41, 'timestamp': 123}]})
        ack = await session.handle({'type': 'encoder_request', 'requestId': 1, 'axes': []})
        assert ack['anglesDeg'] == []
        assert 'forceObservation' not in ack
        assert session.step == 0 and session.remote.get_queue_length() == 3
        result = await session.handle({'type': 'encoder_request', 'requestId': 2, 'axes': list('ABCD')})
        assert len(result['anglesDeg']) == 4
        observed = result['forceObservation']
        assert observed['step'] == session.step
        motor = next(m for m in observed['motors'] if m['axis'] == 'B')
        assert motor['commanded_torque_nm'] == -.001
        assert math.isfinite(motor['realized_motor_torque_nm'])
        assert any(s['proximal'] for s in motor['strands'])
        assert any(s['distal'] for s in motor['strands'])
        assert session.remote.get_queue_length() == 0 and session.step == 3
        await session.advance(.01)
        assert session.world is world and session.step == 8
        assert session.world.get_component(session.remote.axis_to_entity['B'][0], StepperMotorComponent).torque_mode
        await session.handle({'type': 'set_speed_scale', 'value': 2})
        clock = session.collector_time_s
        await session.advance(.004)
        assert session.collector_time_s - clock == pytest.approx(.002)
        await session.handle({'type': 'reset'})
        assert session.world is not world and session.step == 0 and session.epoch == 1
        assert session.remote.get_queue_length() == 0
        with pytest.raises(ValueError, match='Klipper'):
            await session.handle({'type': 'klipper_api_session_start'})
        with pytest.raises(ValueError, match='finite'):
            await session.advance(float('nan'))
        with pytest.raises(ValueError, match='Unknown command'):
            await session.handle({'commands': [{'type': 'SetTorqueMode', 'axis': 'A', 'torqueNm': 0, 'speed': 1}]})
        with pytest.raises(ValueError, match='finite'):
            await session.handle({'commands': [{'type': 'SetPositionMode', 'axis': 'B', 'holdReferenceRad': True}]})
        with pytest.raises(ValueError, match='Unknown command'):
            await session.handle({'commands': [{'type': 'SetTorqueMode', 'axis': 'B', 'torqueNm': 0,
                                                'holdReferenceRad': 0}]})
        # Live RRF motion carries the same scheduled entries as file playback.
        await session.handle({'type': 'command', 'command': {'type': 'Frame', 'commands': [
            {'type': 'SetPositionMode', 'axis': 'B', 'driver': 41, 'holdReferenceRad': .125},
            {'type': 'Move', 'A': .002}]}})
        assert session.remote.commands[-1]['commands'][0]['holdReferenceRad'] == .125
        await session.handle({'type': 'command', 'command': {'type': 'Idle', 'steps': 4}})
        assert session.remote.get_queue_length() == 5
        await session.handle({'type': 'encoder_request', 'requestId': 3, 'axes': ['A']})
        assert session.step == 5 and session.remote.get_queue_length() == 0
        assert not session.world.get_component(session.remote.axis_to_entity['B'][0], StepperMotorComponent).torque_mode
    finally:
        session.close()
    events = [json.loads(line) for line in (tmp_path / 'events.jsonl').read_text().splitlines()]
    assert any(row['type'] == 'encoder_response' and row['step'] == 3 for row in events)


@pytest.mark.asyncio
async def test_bridge_sessions_end_at_an_applied_reset(tmp_path):
    session = NativeSession(ROOT, tmp_path)
    try:
        move = lambda value, sid: session.handle({'type': 'command', 'command': {'type': 'Move', 'A': value}, 'session': sid})
        read = lambda sid: session.handle({'type': 'encoder_request', 'requestId': 1, 'axes': ['A'], 'session': sid})
        assert await move(.001, 'b:1') is None
        assert 'sessionError' not in await read('b:1')
        # A later session starts only through a reset.
        assert (await move(.002, 'b:2'))['reason'] == 'session_not_established'
        assert (await session.handle({'type': 'reset', 'session': 'b:2'}))['type'] == 'reset_ack'
        assert (await move(.003, 'b:1'))['reason'] == 'session_superseded'
        assert (await read('b:1'))['sessionError'] == 'session_superseded'
        assert session.remote.get_queue_length() == 0
        # Motors the scene does not have are ignored, as in the browser.
        assert await session.handle({'type': 'command', 'command': {'type': 'Move', 'A': .001, 'Q': 1}, 'session': 'b:2'}) is None
        assert (await session.handle({'type': 'reset', 'session': 'b:1'}))['reason'] == 'session_superseded'
        expired = await session.handle({'type': 'reset', 'session': 'b:3', 'expiresInMs': 1}, received_at=0)
        assert expired['reason'] == 'reset_expired' and session.motion_session == 'b:2'
        assert (await session.handle({'type': 'reset', 'session': 'b:4'}))['type'] == 'reset_ack'
        # A reset never proposes an older session of the sender, nor one without an id.
        assert (await session.handle({'type': 'reset', 'session': 'b:3'}))['reason'] == 'session_superseded'
        assert (await session.handle({'type': 'reset', 'session': ''}))['reason'] == 'session_required'
        assert (await move(.001, ''))['reason'] == 'session_required'
        # Unconfigured firmware motors (M<id>) are ignored like other motors the scene lacks.
        assert await session.handle({'type': 'command', 'command': {'type': 'Move', 'A': .001, 'M55': 3}, 'session': 'b:4'}) is None
    finally:
        session.close()


@pytest.mark.asyncio
async def test_reset_keeps_generation_local_steps_and_unique_recording_indices(tmp_path):
    from rerun.chunk import RrdReader

    session = NativeSession(ROOT, tmp_path)
    try:
        await session.handle({'type': 'command', 'command': {'type': 'Move', **dict.fromkeys('ABCD', .1)}})
        await session.advance(.1)
        assert session.world.get_resource('sceneGeneration') == 1
        assert await session.handle({'type': 'reset', 'session': 's:2'}) == {'type': 'reset_ack', 'session': 's:2', 'generation': 1}
        assert (session.epoch, session.step, session.world.get_resource('sceneGeneration')) == (1, 0, 2)
        await session.handle({'type': 'command', 'command': {'type': 'Move', **dict.fromkeys('ABCD', -.2)}})
        await session.advance(.1)
        assert (session.step, session.world.get_resource('sceneGeneration')) == (50, 2)
    finally:
        session.close()

    chunks = RrdReader(tmp_path / 'recording.rrd').stream().filter(
        content='/world/machines/default/effector', components='Transform3D:translation').to_chunks()
    rows = []
    for chunk in chunks:
        batch = chunk.to_record_batch()
        rows.extend(zip(batch.column('sim_step').to_pylist(),
                        batch.column('scene_generation').to_pylist(),
                        batch.column('sim_step_in_generation').to_pylist(),
                        batch.column('Transform3D:translation').to_pylist()))
    rows.sort(key=lambda row: row[0])
    indices = [(0, 1, 0), (50, 1, 50), (51, 2, 0), (101, 2, 50)]
    assert [row[:3] for row in rows] == indices
    assert math.dist(rows[1][3][0], rows[3][3][0]) > .001

    events = [json.loads(line) for line in (tmp_path / 'events.jsonl').read_text().splitlines()]
    assert [(event['recording_step'], event['scene_generation'], event['step'])
            for event in events if event['type'] == 'observation'] == indices


@pytest.mark.asyncio
async def test_collection_rrd_rotation_finalizes_files_and_preserves_physics(tmp_path):
    from rerun.chunk import RrdReader
    session = NativeSession(ROOT, tmp_path)
    try:
        world = session.world
        session.start_recording(tmp_path / 'collection.rrd')
        await session.advance(.004)
        session.observe()
        session.start_recording(tmp_path / 'next.rrd')
        assert session.world is world and session.step == 2
        reader = RrdReader(tmp_path / 'collection.rrd')
        assert reader.blueprints()
        assert reader.store()  # requires the finalized footer, unlike a live file scan
    finally:
        session.close()


@pytest.mark.skipif(not os.environ.get('HP_SIM5_TEST_RERUN_VIEWER'),
                    reason='Requires an installed headless graphics driver')
@pytest.mark.asyncio
async def test_live_viewer_receives_collector_advances_and_can_seek(tmp_path):
    import asyncio
    import importlib.util
    from mcp import Client, StdioServerParameters
    spec = importlib.util.spec_from_file_location('research_agent', ROOT / 'scripts/research_agent.py')
    launcher = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launcher)
    viewer = service = None
    try:
        viewer, endpoint = launcher.start_viewer('headless', tmp_path)
        service = RuntimeService(ROOT, tmp_path / 'runtime', endpoint).start()
        service.call('configure', machine='hp4_w_line_layers')
        # Advance like the collector, without the step tool's explicit flush.
        service.call('advance', seconds=.1)
        await asyncio.sleep(5)
        service.call('advance', seconds=.1)
        parameters = StdioServerParameters(command=str(ROOT / '.venv/bin/rerun'),
            args=['viewer-mcp', '--endpoint', endpoint])
        # Rerun 0.38.1 supports initialize; SDK 2.3 discovery needs legacy mode.
        async with Client(parameters, read_timeout_seconds=30, mode='legacy') as client:
            state = await client.call_tool('rerun_get_viewer_state', {})
            assert not state.is_error
            data = json.loads(state.content[0].text)
            timelines = data['recordings'][0]['timelines']
            assert any(t['timeline']['name'] == 'sim_step' and t['time_range']['end'] == 100 for t in timelines)
            assert any(view['class'] == '3D' and view['visible'] for view in data['views'])
            seek = await client.call_tool('rerun_set_time_cursor',
                {'timeline': {'name': 'sim_step'}, 'time': {'time': 100}})
            assert not seek.is_error
    finally:
        if service is not None:
            service.close()
        launcher.stop_process(viewer)


@pytest.mark.asyncio
async def test_supervised_services_stdio_gcode_and_browser(tmp_path):
    from mcp import Client, StdioServerParameters
    import sys
    service = RuntimeService(ROOT, tmp_path)
    try:
        service.start()
        service.call('configure', machine='hp4_w_line_layers')
        parameters = StdioServerParameters(command=sys.executable, args=[str(ROOT / 'scripts/hp_sim5_mcp.py')],
            env={'HP_SIM5_RUNTIME_URL': service.endpoint, 'HP_SIM5_RUNTIME_TOKEN': service.token})
        async with Client(parameters, read_timeout_seconds=120) as client:
            assert not (await client.call_tool('capabilities', {})).is_error
            before = (await client.call_tool('runtime_status', {})).structured_content
            assert before['connected'] and before['step'] == 0
            assert all(item['exit_code'] is None for item in before['services'].values())
            reply = await client.call_tool('send_gcode', {'line': 'G1 H2 X1 F600'})
            assert not reply.is_error, reply.content
            read = await client.call_tool('send_gcode', {'line': 'M569.3 P40.0:41.0:42.0:43.0'})
            assert not read.is_error, read.content
            assert 'reply' in read.structured_content
            step = await client.call_tool('step_physics', {'steps': 10})
            assert step.structured_content['step'] > 10
            browser = await client.call_tool('start_browser_service', {})
            assert not browser.is_error, browser.content
            assert browser.structured_content['url'].startswith('http://127.0.0.1:')
            # Optional browser failure cannot poison the independent native backend.
            import asyncio
            import os
            import signal
            state = service.call('status')
            os.kill(state['services']['vite']['pid'], signal.SIGTERM)
            for _ in range(50):
                if service.call('status')['services']['vite']['exit_code'] is not None:
                    break
                await asyncio.sleep(.1)
            assert service.call('step', steps=1)['step'] > 0
            restarted = service.call('browser')
            assert restarted['url'] != browser.structured_content['url']
            assert service.call('status')['session_id'] == before['session_id']
            reset = await client.call_tool('reset_session', {})
            assert not reset.is_error, reset.content
            assert reset.structured_content['session_id'] != before['session_id']
            assert reset.structured_content['step'] == 0
    finally:
        service.close()
    assert service.process.poll() == 0


def test_real_rrf_native_collection_autocal_and_process_cleanup(tmp_path):
    service = RuntimeService(ROOT, tmp_path)
    try:
        service.start()
        before = service.call('configure', machine='hp4_w_line_layers')
        import time
        job = service.call('start_collection', options={'sweepPoints': 3, 'noiseSamples': 8})
        deadline = time.monotonic() + 920
        while True:
            status = service.call('job_status', job_id=job['job_id'])
            if status['status'] not in ('running', 'cancelling'):
                break
            assert time.monotonic() < deadline
            time.sleep(1)
        assert status['status'] == 'complete', status
        result = status['result']
        assert result['session_id'] == before['session_id']
        assert result['status'] == 'complete' and result['point_count'] == 6
        assert result['backend'] == 'headless-js' and result['partial_point_count'] == 6
        points = [json.loads(line) for line in Path(result['artifacts']['partial_points']).read_text().splitlines()]
        assert all('raw_angles_deg' in point['point'] for point in points)
        anchors = parse_anchor_coordinates(result['firmware_m669_before_collection'])
        validation = validate_collection(result['artifacts']['dataset'], anchors=list(anchors.values()))
        assert validation['autocal_residual_count'] == 6
        after = service.call('status')
        assert after['step'] == result['end_step'] > before['step']
        reply = service.call('gcode', line='M569.3 P40.0:41.0:42.0:43.0')
        assert 'reply' in reply
        reset = service.call('reset')
        assert reset['step'] == 0 and reset['session_id'] != before['session_id']
        assert Path(result['artifacts']['rrd']).stat().st_size > 0
    finally:
        service.close()
    assert service.process.poll() == 0


@pytest.mark.asyncio
async def test_cancel_freezes_at_fixed_step_boundary_and_rejects_later_payloads(tmp_path):
    import asyncio
    session = NativeSession(ROOT, tmp_path)
    try:
        await session.handle({'commands': [{'type': 'Move', 'A': .001}] * 100})
        advance = asyncio.create_task(session.advance(.2))
        await asyncio.sleep(0)
        boundary = session.stop_execution()
        with pytest.raises(RuntimeError, match='cancelled'):
            await advance
        assert session.step == boundary['step'] < 100
        assert session.remote.get_queue_length() == 0
        with pytest.raises(RuntimeError, match='cancelled'):
            await session.handle({'commands': [{'type': 'Move', 'A': 1}]})
        with pytest.raises(RuntimeError, match='cancelled'):
            await session.advance(.002)
        assert session.step == boundary['step']
    finally:
        session.close()


@pytest.mark.asyncio
@pytest.mark.parametrize('machine', ['hp3', 'hp4'])
async def test_headless_js_encoder_motion_and_recording(tmp_path, machine):
    session = NativeSession(ROOT, tmp_path / 'session', scene=f'public/usd_scenes/{machine}.usda')
    try:
        commands = [{'type': 'Move', 'A': index * .0002, 'E': .00001} for index in range(60)]
        commands += [{'type': 'SetTorqueMode', 'axis': 'B', 'torqueNm': -.003}] + [{}] * 39
        commands += [{'type': 'SetPositionMode', 'axis': 'B'}, {'type': 'Add to reference', 'A': .001}]
        await session.handle({'commands': commands})
        await session.advance(.01)
        assert session.queue_length() == len(commands) - 5
        response = await session.handle({'type': 'encoder_request', 'requestId': 1, 'axes': list('ABCD')})
        assert session.step == len(commands) and session.queue_length() == 0
        assert len(response['anglesDeg']) == 4 and all(math.isfinite(value) for value in response['anglesDeg'])
        snapshot = capture_machine_snapshot(session.world)
        assert snapshot['frames'] and snapshot['cables']
        world = session.world
        await session.handle({'type': 'reset'})
        assert session.step == 0 and session.epoch == 1 and session.world is not world
        await session.advance(.002)
        assert session.step == 1
    finally:
        session.close()


@pytest.mark.asyncio
async def test_headless_js_cancellation_and_worker_cleanup(tmp_path):
    import asyncio
    session = NativeSession(ROOT, tmp_path, backend='headless-js')
    process = session.js_physics.process
    try:
        await session.handle({'commands': [{'type': 'Move', 'A': .001}] * 1000})
        advance = asyncio.create_task(session.advance(2))
        await asyncio.sleep(0)
        boundary = await session.stop_at_boundary()
        with pytest.raises(RuntimeError, match='cancelled'):
            await advance
        assert 0 < session.step == boundary['step'] < 1000
        assert session.queue_length() == 0
        assert session.js_physics.request()['queue_length'] == 0
        with pytest.raises(RuntimeError, match='cancelled'):
            await session.handle({'commands': [{}]})
        assert session.step == boundary['step']
    finally:
        session.close()
    assert process.poll() == 0


@pytest.mark.asyncio
async def test_numeric_only_retains_encoder_observations_without_rrd(tmp_path):
    session = NativeSession(ROOT, tmp_path, backend='headless-js', record=False)
    try:
        await session.handle({'commands': [{'type': 'Move', 'A': .001}] * 100})
        await session.handle({'type': 'encoder_request', 'requestId': 1, 'axes': list('ABCD')})
        assert session.step == 100 and session.recording is None
        session.start_recording(tmp_path / 'rotated.rrd')
        assert session.recording is None and session.step == 100
    finally:
        session.close()
    assert not list(tmp_path.glob('*.rrd'))
    events = [json.loads(line) for line in (tmp_path / 'events.jsonl').read_text().splitlines()]
    assert any(event['type'] == 'encoder_response' and event['step'] == 100 for event in events)
    assert all(event['recording'] is None for event in events if event['type'] == 'observation')


@pytest.mark.asyncio
@pytest.mark.parametrize('record', [False, True])
async def test_failed_collection_finalizes_evidence_with_optional_recording(tmp_path, monkeypatch, record):
    import importlib.util
    spec = importlib.util.spec_from_file_location('research_runtime', ROOT / 'scripts/research_runtime.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setenv('HP_SIM5_RUNTIME_TOKEN', 'test-token')
    runtime = module.Runtime('unused', tmp_path)
    runtime.session_dir = tmp_path
    runtime.session_id = 'test-session'
    runtime.configuration = world_configuration(ROOT, {'machine': 'hp4_w_line_layers'}, backend='headless-js')
    runtime.collector_url = 'unused'
    runtime.physics_source_hash = runtime.bridge_source_hash = runtime.rrf_hash = runtime.config_hash = 'test-hash'
    runtime.rust_physics_hash = runtime.hash_rust_physics()
    runtime.processes = {'collector': SimpleNamespace(pid=1, poll=lambda: None)}
    runtime.session = NativeSession(ROOT, tmp_path, backend='headless-js', record=record)
    def fail_request(*args, **kwargs):
        raise RuntimeError('Deliberate collector failure')
    async def direct_call(function, *args, **kwargs):
        return function(*args, **kwargs)
    monkeypatch.setattr(module, 'request', fail_request)
    monkeypatch.setattr(module, 'stop_process', lambda process: None)
    # No HTTP server or executor is needed to exercise manifest finalization.
    monkeypatch.setattr(module.asyncio, 'to_thread', direct_call)
    try:
        old_worker = runtime.session.js_physics.process
        await runtime.session.handle({'type': 'reset'})
        assert old_worker.poll() == 0
        assert runtime.status()['services']['physics-js']['pid'] == runtime.session.js_physics.process.pid
        with pytest.raises(RuntimeError, match='Deliberate collector failure'):
            await runtime.collect({})
        path, = tmp_path.glob('*/manifest.json')
        manifest = json.loads(path.read_text())
        assert manifest['status'] == 'failed' and manifest['reset_required']
        assert runtime.session.error == 'Deliberate collector failure'
        assert (manifest['artifacts']['rrd'] is not None) == record
        assert Path(manifest['artifacts']['events']).exists()
    finally:
        runtime.session.close()


def test_live_collection_job_cancel_preserves_boundary_and_requires_reset(tmp_path):
    import time
    from rerun.chunk import RrdReader
    service = RuntimeService(ROOT, tmp_path).start()
    try:
        service.call('configure', machine='hp4_w_line_layers')
        job = service.call('start_collection', options={'sweepPoints': 3, 'noiseSamples': 4})
        deadline = time.monotonic() + 30
        while service.call('status')['step'] < 20:
            assert time.monotonic() < deadline
            time.sleep(.1)
        cancelled = service.call('cancel_job', job_id=job['job_id'])
        assert cancelled['status'] == 'cancelled', cancelled
        result = cancelled['result']
        boundary = result['cancel_boundary']
        assert boundary['reset_required']
        assert result['end_step'] == boundary['step']
        assert result['collector_boundary']['cancelled']
        assert result['steps_executed'] > 0
        assert Path(result['artifacts']['events']).stat().st_size > 0
        assert RrdReader(result['artifacts']['rrd']).store()
        before = service.call('status')
        time.sleep(.2)
        after = service.call('status')
        assert before['step'] == after['step'] == boundary['step']
        assert after['queue_length'] == 0 and after['reset_required']
        assert all(after['services'][name]['exit_code'] is not None for name in ('rrf', 'collector'))
        assert service.call('job_status', job_id=job['job_id'])['status'] == 'cancelled'
        with pytest.raises(RuntimeError, match='reset_session'):
            service.call('step', steps=1)
        reset = service.call('reset')
        assert reset['step'] == 0 and not reset['reset_required']
        assert reset['session_id'] != job['session_id']
    finally:
        service.close()


@pytest.mark.asyncio
async def test_attachment_reconnect_isolation_reset_and_dead_supervisor(tmp_path):
    import subprocess
    import sys
    from mcp import Client, StdioServerParameters
    session = tmp_path / 'hp3-radius-validation'
    session.mkdir()
    alias = tmp_path / ('a' * 32)
    alias.symlink_to(session.name, target_is_directory=True)
    service = RuntimeService(ROOT, session / 'native').start()
    service.call('configure', machine='hp4_w_line_layers')
    descriptor = alias / 'connection.json'
    descriptor.touch(mode=0o600)
    descriptor.write_text(json.dumps({'repo': str(ROOT), 'session_id': service.call('status')['session_id'],
        'runtime_endpoint': service.endpoint, 'runtime_token': service.token, 'viewer_endpoint': None}))
    command = [sys.executable, str(ROOT / 'scripts/research_attach.py'), str(descriptor)]
    parameters = StdioServerParameters(command=command[0], args=command[1:])
    try:
        async with Client(parameters, read_timeout_seconds=30) as client:
            before = (await client.call_tool('runtime_status', {})).structured_content
            await client.call_tool('step_physics', {'steps': 3})
            competing = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=5)
            assert competing.returncode != 0 and 'another chat' in competing.stderr
            assert service.token not in competing.stdout + competing.stderr
        async with Client(parameters, read_timeout_seconds=30) as client:
            reconnected = (await client.call_tool('runtime_status', {})).structured_content
            assert reconnected['session_id'] == before['session_id'] and reconnected['step'] == 3
            captured = await client.call_tool('capture_native_context', {'message': 'Inspect the continuing world', 'step': 3})
            assert captured.structured_content['sim_step'] == 3
            assert captured.structured_content['session_id'] == before['session_id']
            reset = (await client.call_tool('reset_session', {})).structured_content
            assert reset['session_id'] != before['session_id'] and reset['step'] == 0
        async with Client(parameters, read_timeout_seconds=30) as client:
            after = (await client.call_tool('runtime_status', {})).structured_content
            assert after['session_id'] == reset['session_id'] and after['step'] == 0
    finally:
        service.close()
    stale = subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=5)
    assert stale.returncode != 0 and 'restart --serve' in stale.stderr
    assert service.token not in stale.stdout + stale.stderr

@pytest.mark.parametrize('machine', ['hp5', 'hp5_pulley_reduced'])
def test_hp5_world_preserves_five_firmware_anchors_in_research_manifest(tmp_path, machine):
    service = RuntimeService(ROOT, tmp_path, record=False).start()
    try:
        world = service.call('configure', machine=machine)
        assert len(world['accepted_settings']['base_radii_mm']) == 5
        collected = service.call('collect', options={'sweepPoints': 3, 'noiseSamples': 16})
        assert collected['status'] == 'complete'
        data = json.loads(Path(collected['artifacts']['dataset']).read_text())
        assert data['num_anchors'] == 5
        assert len(data['config']['mm_per_degree']) == 5
        assert not set('ABCDI').intersection(data['config'].get('m669', {}))
        anchors = parse_anchor_coordinates(collected['firmware_m669_before_collection'])
        assert list(anchors) == list('ABCDI')
        assert anchors['I'] == [0., 0., 1900.]
        assert collected['validation']['autocal_residual_count'] == collected['point_count']
    finally:
        service.close()
