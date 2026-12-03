import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
from hp_sim5_research.archive import session_name

ROOT = Path(__file__).resolve().parents[2]
SCENE = 'public/usd_scenes/hp3.usda'


def test_research_tool_cli_discloses_one_schema_and_saves_full_call(monkeypatch, capsys, tmp_path):
    from scripts import research_tools

    schemas = [
        {'name': 'status', 'description': 'Check job status.\nMore details.', 'inputSchema': {'type': 'object'}},
        {'name': 'start', 'inputSchema': {'type': 'object'}},
    ]
    response = {
        'isError': True,
        'structuredContent': {'outcome': 'blocked', 'job_id': 'job-1', 'rows': list(range(1000))},
        'content': [{'type': 'text', 'text': 'Failure details. ' * 100}],
    }

    def relay(connection, server, operation, **kwargs):
        assert server == 'rerun'
        return schemas if operation == 'list_tools' else response

    monkeypatch.setattr(research_tools, 'call', relay)
    flags = ['--server', 'rerun']
    research_tools.main(['list', 'connection', *flags])
    assert json.loads(capsys.readouterr().out) == [
        {'name': 'status', 'description': 'Check job status.'}, {'name': 'start', 'description': ''},
    ]
    research_tools.main(['schema', 'connection', 'status', *flags])
    assert json.loads(capsys.readouterr().out) == schemas[0]
    research_tools.main(['list', 'connection', '--full', *flags])
    assert json.loads(capsys.readouterr().out) == schemas

    output = tmp_path / 'response.json'
    with pytest.raises(SystemExit) as failure:
        research_tools.main(['call', 'connection', 'status', '--output', str(output), *flags])
    assert failure.value.code == 1
    summary = json.loads(capsys.readouterr().out)
    assert summary['fields'] == {'outcome': 'blocked', 'job_id': 'job-1'}
    assert summary['isError'] and summary['omittedFields'] == 1
    assert len(summary['textPreview']) < 250
    assert summary['responseFile'] == str(output)
    assert json.loads(output.read_text()) == response

    monkeypatch.setenv('TMPDIR', str(tmp_path))
    monkeypatch.setattr(research_tools.tempfile, 'tempdir', None)
    with pytest.raises(SystemExit) as failure:
        research_tools.main(['call', 'connection', 'status', '--summary', *flags])
    assert failure.value.code == 1
    saved = Path(json.loads(capsys.readouterr().out)['responseFile'])
    assert saved.is_relative_to(tmp_path) and saved.stat().st_mode & 0o777 == 0o600
    assert json.loads(saved.read_text()) == response

    with pytest.raises(SystemExit) as failure:
        research_tools.main(['call', 'connection', 'status', *flags])
    assert failure.value.code == 1
    assert json.loads(capsys.readouterr().out) == response


@pytest.mark.parametrize('error,build_code', [('', 0),
    ('Native Rust physics build is stale.', 0),
    ('Native Rust physics is missing: physics.node', 0),
    ('Native Rust physics build is stale.', 1),
    ('Unexpected addon error', 0)])
def test_world_native_build_recovery(monkeypatch, capsys, error, build_code):
    from hp_sim5_research import js_physics
    calls = []

    def run(command, **kwargs):
        calls.append(command)
        assert kwargs['cwd'] == ROOT
        if command[0] == 'node':
            return subprocess.CompletedProcess(command, bool(error), stderr=error)
        assert command == ['npm', 'run', 'build:native']
        return subprocess.CompletedProcess(command, build_code)

    monkeypatch.setattr(js_physics.subprocess, 'run', run)
    rebuild = error.startswith('Native Rust physics')
    if error and (not rebuild or build_code):
        with pytest.raises(RuntimeError, match='recompilation failed' if rebuild else 'check failed'):
            js_physics.ensure_native_physics(ROOT)
    else:
        js_physics.ensure_native_physics(ROOT)
    assert len(calls) == (2 if rebuild else 1)
    assert capsys.readouterr().err == ('Native Rust physics build is stale, recompiling\n' if rebuild else '')


@pytest.fixture
def experiment_root(tmp_path):
    target = tmp_path / SCENE
    target.parent.mkdir(parents=True)
    shutil.copyfile(ROOT / SCENE, target)
    (tmp_path / 'src').mkdir()
    (tmp_path / 'src/python').symlink_to(ROOT / 'src/python', target_is_directory=True)
    (tmp_path / 'scripts').symlink_to(ROOT / 'scripts', target_is_directory=True)
    return tmp_path


@pytest.mark.slow
def test_real_physics_measurements_recording_and_reproducible_inputs(experiment_root):
    from rerun.chunk import RrdReader
    from hp_sim5_research.experiments import compare_runs, read_run, run_experiment
    root = experiment_root
    commands = [{'type': 'Move', 'A': i * .0003} for i in range(30)]
    first = run_experiment(root, steps=30, commands=commands)
    second = run_experiment(root, steps=30, commands=commands, record=False)
    assert first['status'] == second['status'] == 'complete'
    assert first['physics_engine'] == second['physics_engine'] == 'rust-native'
    assert first['physics_artifact']['sha256']
    assert first['metrics'] == second['metrics']
    assert first['metrics']['peak_cable_force_n'] > 0
    assert max(first['metrics']['effector_displacement_m'].values()) > 0
    assert first['scene_sha256'] == second['scene_sha256']
    assert first['python_source_sha256'] == second['python_source_sha256']
    assert read_run(root, first['run_id']) == first
    rows = read_run(root, first['run_id'], 0, 100)['samples']
    assert [row['step'] for row in rows] == list(range(31))
    assert rows[-1]['sim_time_s'] == .06
    assert rows[-1]['motors'] and rows[-1]['cables']
    assert any(motor['target_angle_rad'] == commands[-1]['A'] for motor in rows[-1]['motors'])
    rrd = Path(first['artifacts']['rrd'])
    assert RrdReader(rrd).blueprints()
    cable = rows[-1]['cables'][0]
    chunks = RrdReader(rrd).stream().filter(content='/line_lengths/' + cable['name'] + '/actual',
                                           components='Scalars:scalars').to_chunks()
    recorded_steps = [step for chunk in chunks for step in chunk.to_record_batch().column('sim_step').to_pylist()]
    assert sorted(recorded_steps) == list(range(31))
    comparison = compare_runs(root, first['run_id'], second['run_id'])
    assert comparison['changed_inputs'] == ['record']
    assert all(delta == 0 for delta in comparison['metric_delta_candidate_minus_baseline'].values())
    # Frozen scenes can reproduce physics after the original authored file changes.
    (root / SCENE).write_text('invalid replacement')
    frozen = run_experiment(root, first['artifacts']['scene'], steps=30, commands=commands, record=False)
    assert frozen['metrics'] == first['metrics']


@pytest.mark.slow
def test_movement_and_torque_changes_are_visible_and_comparison_is_honest(experiment_root):
    from rerun.chunk import RrdReader
    from hp_sim5_research.experiments import compare_runs, read_run, run_experiment
    root = experiment_root
    baseline = run_experiment(root, steps=200, record=False)
    # Reel in the load-bearing D lines gradually. A small offset on a low
    # anchor can leave HP3's final effector position unchanged.
    commands = [{'type': 'Move', 'D': step * .0003} for step in range(200)]
    trial = run_experiment(root, steps=200, commands=commands, record=False)
    difference = compare_runs(root, baseline['run_id'], trial['run_id'])
    assert difference['changed_inputs'] == ['commands_sha256']
    assert max(difference['final_effector_distance_m'].values()) > 1e-6
    assert trial['metrics']['peak_abs_length_error_m'] > 0
    torque = run_experiment(root, steps=3, commands=[{'type': 'SetTorqueMode', 'axis': 'A', 'torqueNm': .003},
                                                   {}, {'type': 'SetPositionMode', 'axis': 'A'}])
    rows = read_run(root, torque['run_id'], 0, 4)['samples']
    axis = lambda row: next(motor for motor in row['motors'] if motor['axis'] == 'A')
    assert axis(rows[1])['mode'] == 'torque'
    assert axis(rows[1])['tracking_error_rad'] is None
    assert axis(rows[3])['mode'] == 'position'
    affected = {cable['name'] for cable in rows[1]['cables'] if cable['lengths_m']['commanded'] is None}
    assert affected
    for row in rows:
        for cable in row['cables']:
            lengths = cable['lengths_m']
            if cable['name'] in affected and row['step'] in (1, 2):
                assert lengths['commanded'] is lengths['error'] is None
            else:
                assert lengths['error'] == lengths['actual'] - lengths['commanded']
    reader = RrdReader(torque['artifacts']['rrd'])
    for namespace, name in (('line_lengths', 'commanded'), ('line_errors', 'error')):
        path = f'/{namespace}/{min(affected)}/{name}'
        for component, expected in (('Scalars:scalars', [0, 3]), ('Clear:is_recursive', [1])):
            chunks = reader.stream().filter(content=path, components=component).to_chunks()
            steps = [step for chunk in chunks for step in chunk.to_record_batch().column('sim_step').to_pylist()]
            assert sorted(steps) == expected
    with pytest.raises(ValueError, match='identical steps and dt'):
        compare_runs(root, baseline['run_id'], torque['run_id'])


@pytest.mark.parametrize('options, message', [
    ({'steps': 0}, 'steps must'), ({'steps': True}, 'steps must'),
    ({'steps': 10_001}, 'steps must'), ({'dt': float('nan')}, 'dt must'),
    ({'commands': [{'type': 'Move', 'Q': 1}]}, 'Unknown command'),
    ({'commands': [{'type': 'Move', 'A': float('inf')}]}, 'finite'),
    ({'commands': [{'type': 'SetTorqueMode', 'axis': 'Q'}]}, 'known axis'),
    ({'commands': [{'A': .1}]}, 'require type'),
    ({'commands': [{'type': 'G1', 'A': .1}]}, 'Unsupported command'),
    ({'commands': [None]}, 'must be an object'),
    # An Idle entry occupies its steps: this one runs past the experiment's two.
    ({'steps': 2, 'commands': [{'type': 'Idle', 'steps': 2}, {'type': 'Move', 'A': .1}]}, 'one record per step'),
])
def test_invalid_experiments_do_not_write_success_artifacts(experiment_root, options, message):
    from hp_sim5_research.experiments import run_experiment
    with pytest.raises(ValueError, match=message):
        run_experiment(experiment_root, record=False, **options)
    assert not (experiment_root / 'research/output').exists()
    assert not (experiment_root / 'output/experiments').exists()


def test_input_and_artifact_path_boundaries(experiment_root):
    from hp_sim5_research.experiments import read_run, run_experiment
    with pytest.raises(ValueError, match='inside the repository'):
        run_experiment(experiment_root, str(ROOT / SCENE), record=False)
    with pytest.raises(ValueError, match='run_id'):
        read_run(experiment_root, '../outside')


def test_read_shared_run_from_two_investigations_and_read_legacy_run(experiment_root, monkeypatch):
    from hp_sim5_research.experiments import read_run

    shared_id, legacy_id = 'a' * 32, 'b' * 32
    shared = experiment_root / 'output/experiments' / shared_id
    session = experiment_root / 'research/output/session-old'
    legacy = session / 'experiments' / legacy_id
    for directory in (shared, legacy):
        directory.mkdir(parents=True)
        (directory / 'manifest.json').write_text('{}')
    monkeypatch.setenv('HP_SIM5_SESSION_DIR', str(session))
    assert read_run(experiment_root, shared_id) == read_run(experiment_root, legacy_id) == {}
    monkeypatch.setenv('HP_SIM5_SESSION_DIR', str(session.with_name('session-new')))
    assert read_run(experiment_root, shared_id) == {}


@pytest.mark.slow
def test_fresh_experiment_and_readback_with_shared_worktree_output(experiment_root, tmp_path):
    from hp_sim5_research.experiments import compare_runs, read_run, run_experiment
    shared = tmp_path.parent / (tmp_path.name + '-shared-output')
    shared.mkdir()
    (experiment_root / 'output').mkdir()
    (experiment_root / 'output/experiments').symlink_to(shared, target_is_directory=True)
    first = run_experiment(experiment_root, steps=3, record=False)
    second = run_experiment(experiment_root, steps=3, record=False)
    assert Path(first['artifacts']['manifest']).is_relative_to(shared)
    assert read_run(experiment_root, first['run_id']) == first
    assert len(read_run(experiment_root, first['run_id'], 0, 4)['samples']) == 4
    replay = run_experiment(experiment_root, first['artifacts']['scene'], steps=3, record=False)
    assert replay['scene_sha256'] == first['scene_sha256']
    assert replay['scene'] == f"output/experiments/{first['run_id']}/scene.usda"
    assert all(value == 0 for value in compare_runs(experiment_root, first['run_id'], second['run_id'])[
        'metric_delta_candidate_minus_baseline'].values())
    escaped_id = 'f' * 32
    (shared / escaped_id).symlink_to(tmp_path.parent, target_is_directory=True)
    with pytest.raises(ValueError, match='inside the experiment output'):
        read_run(experiment_root, escaped_id)


@pytest.mark.slow
@pytest.mark.asyncio
async def test_browser_interventions_keep_a_valid_mcp_object_result(tmp_path):
    from mcp import Client, StdioServerParameters
    server = tmp_path / 'browser_mcp.py'
    server.write_text('import importlib.util\n'
                      f'spec=importlib.util.spec_from_file_location("browser_mcp",{str(ROOT / "scripts/hp_sim5_mcp.py")!r})\n'
                      'module=importlib.util.module_from_spec(spec)\n'
                      'spec.loader.exec_module(module)\n'
                      'module.supervised_request=lambda operation, **args: [{"action":"pause"}] if args["action"]=="interventions" else {"backend":"browser-js"}\n'
                      'module.mcp.run(transport="stdio")\n')
    async with Client(StdioServerParameters(command=sys.executable, args=[str(server)])) as client:
        result = await client.call_tool('browser_action', {'page_id': 'fixture-page', 'action': 'interventions'})
        assert not result.is_error, result.content
        assert result.structured_content == {'interventions': [{'action': 'pause'}]}
        observed = await client.call_tool('browser_action', {'page_id': 'fixture-page', 'action': 'observe'})
        assert not observed.is_error and observed.structured_content == {'backend': 'browser-js'}


@pytest.mark.slow
@pytest.mark.asyncio
async def test_stdio_mcp_discovery_execution_readback_and_error(experiment_root):
    from mcp import Client, StdioServerParameters
    server = experiment_root / 'test_mcp_server.py'
    server.write_text(
        'import runpy\n'
        f'namespace = runpy.run_path({str(ROOT / "scripts/hp_sim5_mcp.py")!r})\n'
        f'namespace["run_experiment"].__globals__["ROOT"] = namespace["Path"]({str(experiment_root)!r})\n'
        'namespace["mcp"].run(transport="stdio")\n'
    )
    parameters = StdioServerParameters(command=sys.executable, args=[str(server)])
    async with Client(parameters, read_timeout_seconds=30) as client:
        tools = (await client.list_tools()).tools
        assert {tool.name for tool in tools} == {'capabilities', 'run_experiment', 'read_experiment', 'compare_experiments',
                                               'runtime_status', 'send_gcode', 'capture_native_context', 'reset_session',
                                               'step_physics', 'configure_session', 'start_browser_service', 'start_collection', 'collection_status', 'cancel_collection',
                                               'browser_status', 'browser_action', 'start_autocal', 'autocal_status', 'cancel_autocal',
                                               'research_preflight', 'start_test', 'test_status', 'cancel_test'}
        config_tool = next(tool for tool in tools if tool.name == 'configure_session')
        assert config_tool.input_schema['properties']['configuration']['$ref'] == '#/$defs/WorldSettings'
        settings_schema = config_tool.input_schema['$defs']['WorldSettings']
        assert settings_schema['additionalProperties'] is False
        assert 'enum' not in str(settings_schema['properties']['machine'])
        autocal_tool = next(tool for tool in tools if tool.name == 'start_autocal')
        recording = autocal_tool.input_schema['properties']['recording_mode']
        assert recording['enum'] == ['none', 'events', 'sampled', 'full']
        assert recording['default'] == 'events'
        result = await client.call_tool('capabilities', {})
        assert not result.is_error
        assert result.structured_content['machine_catalog'].startswith('machines/catalog.json')
        assert result.structured_content['full_autocal']['default_recording_mode'] == 'events'
        result = await client.call_tool('run_experiment', {'scene': SCENE, 'steps': 3, 'record': False})
        assert not result.is_error, result.content
        run = result.structured_content
        assert run['status'] == 'complete'
        result = await client.call_tool('read_experiment', {'run_id': run['run_id'], 'start_step': 2, 'limit': 2})
        assert [row['step'] for row in result.structured_content['samples']] == [2, 3]
        result = await client.call_tool('compare_experiments', {'baseline_id': run['run_id'], 'candidate_id': run['run_id']})
        assert result.structured_content['changed_inputs'] == []
        captured = await client.call_tool('capture_native_context', {'message': 'Investigate this selected step',
            'run_id': run['run_id'], 'step': 1, 'selected_entity': 'effector'})
        assert not captured.is_error, captured.content
        assert captured.structured_content['sim_step'] == 1
        assert captured.structured_content['run_id'] == run['run_id']
        assert captured.structured_content['backend'] == 'headless-js'
        assert captured.structured_content['physics_engine'] == 'rust-native'
        result = await client.call_tool('run_experiment', {'scene': SCENE, 'commands': [{'type': 'Move', 'A': 'bad'}]})
        assert result.is_error
