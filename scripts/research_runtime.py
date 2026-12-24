"""Launcher-owned native session, RRF and collector; never spawned by agent commands."""
import asyncio
import hashlib
from importlib.metadata import version
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time
import tempfile
import uuid
from urllib.parse import urlparse
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/python'))
sys.path.insert(0, str(ROOT))

from hp_sim5_research.experiments import encode, write_json
from hp_sim5_research.services import free_port, free_ports, request, stop_process, wait_ready, register_test_process
from hp_sim5_research.services import process_live
from hp_sim5_research.session import NativeSession
from hp_sim5_research.browser import BrowserConnection
from hp_sim5_research.autocal_jobs import AutocalJobs
from hp_sim5_research.configuration import is_hangprinter_config, world_configuration, prepare_world
from hp_sim5_research.preflight import preflight
from hp_sim5_research.test_jobs import TestJobs
from scripts.build_test_artifacts import rrf_simulator


UNAVAILABLE = 'No world exists yet; configure_session builds one for a named machine'


class Runtime:
    def __init__(self, endpoint, directory):
        self.endpoint, self.directory = endpoint, Path(directory)
        self.token = os.environ['HP_SIM5_RUNTIME_TOKEN']
        self.processes = {}
        self.session = self.socket_task = None
        self.backend = os.environ.get('HP_SIM5_PHYSICS_BACKEND', 'headless-js')
        # No world exists until configure_session names a machine.
        self.configuration = None
        self.world_metadata = {}
        self.runtime_error = None
        self.last_world_attempt = None
        self.generation = 0
        self.session_id = None
        self.session_dir = None
        self.vsd_temp = None
        self.stop = asyncio.Event()
        self.busy = False
        self.changing_world = False
        self.handlers = set()
        self.browser_lock = asyncio.Lock()
        self.browser = None
        self.browser_recorder_port = None
        self.jobs = {}
        self.active_job = None
        self.autocal = AutocalJobs(ROOT, self.directory)
        self.tests = TestJobs(ROOT, self.directory)
        self.preflight_lock = asyncio.Lock()
        self.browser_url = None
        self.python_source_hash = self.hash_sources([ROOT / 'src/python', ROOT / 'scripts'], '*.py')

    @staticmethod
    def hash_sources(directories, pattern):
        source = hashlib.sha256()
        for path in sorted(path for directory in directories for path in directory.rglob(pattern)):
            source.update(str(path.relative_to(ROOT)).encode() + b'\0' + path.read_bytes())
        return source.hexdigest()

    @classmethod
    def hash_rust_physics(cls):
        digest = hashlib.sha256(cls.hash_sources([ROOT / 'src/wasm/cable_solver/src'], '*.rs').encode())
        for name in ('src/wasm/cable_solver/Cargo.toml', 'src/wasm/cable_solver/Cargo.lock',
                     'src/wasm/cable_solver/native/node_bridge.c', 'scripts/build_native_physics.mjs',
                     'scripts/train_native_physics.mjs'):
            digest.update(name.encode() + b'\0' + (ROOT / name).read_bytes())
        artifact = Path(os.environ.get('HP_SIM5_NATIVE_ENGINE', ROOT / 'src/wasm/cable_solver/target/native/physics.node'))
        digest.update(str(artifact).encode() + b'\0' + (artifact.read_bytes() if artifact.exists() else b'missing'))
        return digest.hexdigest()

    def spawn(self, name, command):
        self.directory.mkdir(parents=True, exist_ok=True)
        log_path = self.directory / f'{name}.log'
        with log_path.open('a') as log:
            # Node restores inherited TTY modes on SIGTERM; resets must not touch Codex's TTY.
            process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                                       stdout=log, stderr=log, start_new_session=True)
        self.processes[name] = process
        register_test_process(process)
        return process, log_path

    async def start(self, configuration):
        world_id = uuid.uuid4().hex
        directory = self.directory / world_id
        directory.mkdir(parents=True)
        metadata = {'schema_version': 2, 'world_id': world_id, 'session_id': world_id,
                    'generation': self.generation + 1, 'previous_world_id': self.session_id,
                    'requested_settings': json.loads(configuration.requested_json),
                    'effective_settings': configuration.effective(), 'status': 'preparing'}
        candidate = None
        retired = False
        try:
            metadata.update(prepare_world(ROOT, directory, configuration))
            # Validate physics/backend availability before retiring a usable world.
            binary = await asyncio.to_thread(rrf_simulator, stdout=sys.stderr)
            rrf_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
            candidate = NativeSession(ROOT, directory, backend=configuration.backend,
                record=os.environ.get('HP_SIM5_RECORD', '1') != '0',
                frozen_scene=(directory / 'scene.usda').read_text(), layering=configuration.layering,
                simulation_settings=configuration.simulation_settings())
            candidate_state = candidate.status()
            metadata['geometry'] = {key: candidate_state[key] for key in ('layering_flags', 'cable_half_widths_m')}
            # The motors this world runs, as its physics worker applied them.
            metadata['simulation_settings'] = candidate_state['simulation_settings']
            metadata['effective_settings']['servo_speedup'] = candidate_state['simulation_settings']['closedLoopServoSpeedup']
            async with self.browser_lock:
                await self.close_session()
                retired = True
                self.session, candidate = candidate, None
                self.session_id, self.session_dir = world_id, directory
                self.world_metadata = metadata
                self.generation += 1
                self.physics_source_hash = self.hash_sources([ROOT / 'src/js', ROOT / 'hp-sim-3d'], '*.js')
                self.rust_physics_hash = self.hash_rust_physics()
                self.bridge_source_hash = self.hash_sources([ROOT / 'integrations/rrf', ROOT / 'integrations/shared',
                                                            ROOT / 'autocal/control', ROOT / 'scripts'], '*.*js')
                metadata.update(python_source_sha256=self.python_source_hash,
                                bridge_source_sha256=self.bridge_source_hash,
                                js_physics_source_sha256=self.physics_source_hash if configuration.backend == 'headless-js' else None,
                                physics_engine=self.session.status()['physics_engine'],
                                physics_artifact=self.session.status()['physics_artifact'],
                                rust_physics_sha256=self.rust_physics_hash if configuration.backend == 'headless-js' else None,
                                rrf_sha256=rrf_hash)
                self.rrf_hash = rrf_hash
                self.config_hash = metadata['firmware_config_sha256']
                # Freeze the selected firmware config in a private VSD, never edit repository RRF files.
                # RRF's MaxFilenameLength is 120, including the host path.
                self.vsd_temp = tempfile.TemporaryDirectory(prefix='hp-sim5-vsd-')
                vsd = Path(self.vsd_temp.name)
                shutil.copytree(ROOT / 'RRF/run/vsd/sys', vsd / 'sys')
                shutil.copyfile(directory / 'firmware-config.g', vsd / 'sys/research.g')
                rrf_port, ws_port, collector_port = free_ports(3)
                self.rrf_url = f'http://127.0.0.1:{rrf_port}'
                self.collector_url = f'http://127.0.0.1:{collector_port}'
                self.spawn('rrf', [str(binary), '--vsd', str(vsd),
                                   '-c', 'sys/research.g', '--server', '-p', str(rrf_port)])
                process, log = self.spawn('collector', ['node', 'scripts/research_collector.mjs', self.rrf_url,
                                                       str(ws_port), str(collector_port), self.endpoint])
                ready = await asyncio.to_thread(wait_ready, process, self.collector_url, 'status', log, token=self.token, timeout=40)
                metadata['firmware_initial'] = ready['firmware_initial']
                if not is_hangprinter_config(metadata['firmware_initial']):
                    raise RuntimeError('RRF did not load the matching Hangprinter configuration')
                self.socket_task = asyncio.create_task(self.session.run_socket(f'ws://127.0.0.1:{ws_port}'))
                await asyncio.wait_for(self.session.connected.wait(), timeout=5)
                self.session.event('session_started', rrf_url=self.rrf_url, **metadata)
                self.configuration = configuration
                self.runtime_error = None
                metadata.update(status='ready', reset_required=False)
        except Exception as error:
            if candidate is not None:
                candidate.close()
            if retired:
                await self.close_session()
                self.runtime_error = str(error)
            metadata.update(status='failed', error=str(error), reset_required=retired,
                            recovery='reset_session retries the last accepted configuration')
            raise RuntimeError(f'{error}; world evidence: {directory / "manifest.json"}') from None
        finally:
            self.last_world_attempt = dict(metadata)
            write_json(directory / 'manifest.json', metadata)

    def input_changed(self, path, expected):
        return expected is not None and (not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != expected)

    def status(self):
        processes = dict(self.processes)
        if self.session is not None and self.session.js_physics is not None:
            processes['physics-js'] = self.session.js_physics.process
        return {**(self.session.status() if self.session else {'connected': False, 'step': 0, 'error': self.runtime_error}),
                'world_configuration': self.world_metadata, 'world_id': self.session_id, 'generation': self.generation,
                'accepted_settings': self.configuration and self.configuration.effective(), 'last_world_attempt': self.last_world_attempt, 'session_directory': str(self.directory),
                'machine_design': self.configuration and self.configuration.machine, 'session_id': self.session_id, 'busy': self.busy,
                'active_job': self.active_job, 'active_autocal_job': self.autocal.active,
                'active_test_job': self.tests.active,
                'reset_required': self.session is None or bool(self.session.error) or
                                  any(process.poll() is not None for name, process in processes.items() if name in ('rrf', 'collector', 'physics-js')), 'browser_url': self.browser_url,
                'source_changed': {
                    'scene_requires_session_reset': self.configuration is not None and self.input_changed(ROOT / self.configuration.scene, self.world_metadata.get('authored_scene_sha256')),
                    'firmware_requires_session_reset': self.configuration is not None and self.input_changed(ROOT / 'RRF/run/vsd' / self.configuration.firmware_config, self.world_metadata.get('firmware_source_sha256')),
                    'rrf_requires_session_reset': self.input_changed(Path(os.environ.get('HP_SIM5_RRF_BINARY') or ROOT / 'RRF/build/rrf_simulator'), self.world_metadata.get('rrf_sha256')),
                    'python_requires_launcher_restart': self.python_source_hash != self.hash_sources([ROOT / 'src/python', ROOT / 'scripts'], '*.py'),
                    'bridge_requires_session_reset': self.generation > 0 and self.bridge_source_hash != self.hash_sources(
                        [ROOT / 'integrations/rrf', ROOT / 'integrations/shared', ROOT / 'autocal/control', ROOT / 'scripts'], '*.*js'),
                    'js_physics_requires_session_reset': self.generation > 0 and self.backend == 'headless-js' and self.physics_source_hash !=
                        self.hash_sources([ROOT / 'src/js', ROOT / 'hp-sim-3d'], '*.js'),
                    'rust_physics_requires_session_reset': self.generation > 0 and self.backend == 'headless-js' and self.rust_physics_hash != self.hash_rust_physics()},
                'services': {name: {'pid': process.pid, 'exit_code': process.poll(),
                                    'log': str(self.session_dir / 'physics-js.log') if name == 'physics-js'
                                    else str(self.directory / f'{name}.log')}
                             for name, process in processes.items()},
                'artifacts': {'rrd': str(self.session.recording_path) if self.session.recording is not None else None,
                              'events': str(self.session_dir / 'events.jsonl'), 'scene': str(self.session_dir / 'scene.usda'),
                              'authored_scene': str(self.session_dir / 'authored-scene.usda'),
                              'world_manifest': str(self.session_dir / 'manifest.json')} if self.session else
                              {'world_manifest': str(self.session_dir / 'manifest.json')} if self.session_dir else {}}

    async def collect(self, args, job=None):
        from autocal.sweep_types import MachineConfig, MachineType
        from autocal.sweep_config_generator import generate_sweep_configs
        machine = MachineConfig.from_type(MachineType(self.configuration.machine_type))
        default = generate_sweep_configs(machine)[-1]
        configs = args.get('configs', [{'fixed': default['fixed_anchors'],
                                      'drive': default['drive_anchor'], 'sensor': default['sensor_anchor']}])
        if not isinstance(configs, list) or not 1 <= len(configs) <= 12:
            raise ValueError('Supply 1–12 Hangprinter sweep configurations')
        for cfg in configs:
            if not isinstance(cfg, dict) or not isinstance(cfg.get('fixed'), list):
                raise ValueError('A sweep needs fixed, drive and sensor anchors')
            roles = cfg['fixed'] + [cfg.get('drive'), cfg.get('sensor')]
            if (len(cfg['fixed']) != machine.constraints_for_1dof
                    or any(type(i) is not int or not 0 <= i < machine.num_anchors for i in roles)
                    or len(set(roles)) != len(roles)
                    or not set(machine.must_be_fixed_anchors).issubset(cfg['fixed'])
                    or not machine.sweep_pair_allowed(cfg['fixed'], cfg['drive'], cfg['sensor'])):
                raise ValueError('Sweep requires distinct fixed, drive and sensor anchors with carrying anchors fixed')
        options = args.get('options', {})
        allowed = {'sweepPoints', 'fixedTargets', 'feed', 'forceLow', 'forceMid', 'forceMax',
                   'sensorCollectionForce', 'noiseSamples', 'returnToOrigin', 'projectZeroTension', 'preserveBuildupFactor'}
        if not isinstance(options, dict) or set(options) - allowed:
            raise ValueError(f'Collector options must be among {sorted(allowed)}')
        points = options.get('sweepPoints', 6)
        if type(points) is not int or not 3 <= points <= 100:
            raise ValueError('sweepPoints must be an integer in [3, 100]')
        settling = args.get('settling_timeout_s', 30)
        if not isinstance(settling, (int, float)) or not 1 <= settling <= 120:
            raise ValueError('settling_timeout_s must be in [1, 120]')
        run_id = job['job_id'] if job else uuid.uuid4().hex
        directory = self.session_dir / run_id
        directory.mkdir()
        artifacts = {'dataset': str(directory / 'sweeps.json'), 'manifest': str(directory / 'manifest.json'),
                     'events': str(directory / 'events.jsonl'), 'rrd': str(directory / 'recording.rrd'),
                     'scene': str(self.session_dir / 'scene.usda'),
                     'firmware_config': str(self.session_dir / 'firmware-config.g')}
        if not self.session.recording_enabled:
            artifacts['rrd'] = None
        manifest = {'schema_version': 2, 'kind': 'native_collection',
                    'run_id': run_id, 'backend': self.session.backend, 'session_id': self.session_id, 'status': 'running',
                    'world_configuration': json.loads(encode(self.world_metadata)), 'world_id': self.session_id, 'generation': self.generation,
                    'reset_required': False, 'machine_design': self.configuration.machine, 'configs': configs, 'options': {**options, 'sweepPoints': points},
                    'start_step': self.session.step, 'dt_s': self.session.dt,
                    'events_start_byte': self.session.events.tell(),
                    'clock': self.session.status()['clock'], 'artifacts': artifacts,
                    'simulation_settings': self.session.status()['simulation_settings'],
                    'scene_sha256': hashlib.sha256(self.session.frozen_scene.encode()).hexdigest(),
                    'rrf_sha256': self.rrf_hash, 'firmware_config_sha256': self.config_hash,
                    'python_source_sha256': self.python_source_hash, 'bridge_source_sha256': self.bridge_source_hash,
                    'js_physics_source_sha256': self.physics_source_hash if self.session.backend == 'headless-js' else None,
                    'physics_engine': self.session.status()['physics_engine'],
                    'physics_artifact': self.session.status()['physics_artifact'],
                    'rust_physics_sha256': self.rust_physics_hash if self.session.backend == 'headless-js' else None,
                    'python': sys.executable,
                    'packages': {name: version(name) for name in ('numpy', 'usd-core', 'rerun-sdk', 'websockets')},
                    'git_revision': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()}
        if job is not None:
            job['result'] = manifest
        write_json(directory / 'manifest.json', manifest)
        started = time.monotonic()
        physics_started = self.session.physics_wall_s
        observation_started = self.session.observation_wall_s
        worker_started = self.session.worker_wall_s
        wall_timeout = min(14400, max(900, 900 * len(configs) * points / 3))
        manifest['wall_timeout_s'] = wall_timeout
        self.session.deadline = started + wall_timeout
        try:
            self.session.start_recording(directory / 'recording.rrd')
            collected = await asyncio.to_thread(request, self.collector_url, 'collect',
                                    {'configs': configs, 'options': manifest['options'],
                                     'settlingTimeoutMs': settling * 1000,
                                     'sweepConfigFile': str(directory / 'configs.txt'), 'outputFile': artifacts['dataset'],
                                     'partialFile': str(directory / 'partial-points.jsonl'), 'backend': self.session.backend,
                                     'machine_type': self.configuration.machine_type, 'layering': self.configuration.layering},
                                    token=self.token, timeout=wall_timeout + 5)
            manifest['collector_options'] = collected['collectionOptions']
            from autocal.json_schema import load_json_file
            from autocal.spool_model import validate_dataset_has_raw_angles
            from autocal.dataset_roles import _validate_sweep_roles
            from autocal.tools.anchor_errors import parse_anchor_coordinates
            data = load_json_file(Path(artifacts['dataset']), schema='sweep_dataset')
            validate_dataset_has_raw_angles(data)
            _validate_sweep_roles(data)
            from hp_sim5_research.validation import validate_collection
            manifest['firmware_m669_before_collection'] = collected['firmwareM669BeforeCollection']
            anchors = parse_anchor_coordinates(manifest['firmware_m669_before_collection'])
            manifest['validation'] = validate_collection(artifacts['dataset'], anchors=list(anchors.values()))
            count = sum(len(sweep['data_points']) for sweep in data['sweeps'])
            if not count:
                raise ValueError('Collector returned no measurement points')
            manifest.update(status='complete', sweep_count=len(data['sweeps']), point_count=count,
                            dataset_sha256=hashlib.sha256(Path(artifacts['dataset']).read_bytes()).hexdigest())
        except Exception as error:
            if job is not None and job.get('cancel_boundary'):
                manifest.update(status='cancelled', cancel_boundary=job['cancel_boundary'],
                                collector_boundary=job.get('collector_boundary'), reset_required=True)
            else:
                manifest.update(status='failed', error=str(error), reset_required=True)
                self.session.error = str(error)
                await asyncio.to_thread(stop_process, self.processes['collector'])
                raise RuntimeError(f'{error}; collection evidence: {artifacts["manifest"]}') from None
        finally:
            manifest.update(end_step=self.session.step, steps_executed=self.session.step - manifest['start_step'],
                            wall_s=time.monotonic() - started,
                            physics_wall_s=self.session.physics_wall_s - physics_started,
                            worker_wall_s=self.session.worker_wall_s - worker_started,
                            observation_wall_s=self.session.observation_wall_s - observation_started)
            manifest['simulated_s'] = manifest['steps_executed'] * self.session.dt
            manifest['realtime_factor'] = manifest['simulated_s'] / manifest['wall_s']
            partial = directory / 'partial-points.jsonl'
            if partial.exists():
                artifacts['partial_points'] = str(partial)
                manifest['partial_point_count'] = len(partial.read_text().splitlines())
            self.session.deadline = None
            if manifest['status'] == 'complete':
                self.session.start_recording(self.session_dir / f'live-{uuid.uuid4().hex}.rrd')
            elif self.session.recording is not None:
                self.session.recorder.flush()
                self.session.recording.flush(timeout_sec=5)
                self.session.recording.disconnect()
                self.session.recording = None
            self.session.events.flush()
            shutil.copyfile(self.session_dir / 'events.jsonl', artifacts['events'])
            manifest['events_end_byte'] = self.session.events.tell()
            manifest['events_sha256'] = hashlib.sha256(Path(artifacts['events']).read_bytes()).hexdigest()
            write_json(directory / 'manifest.json', manifest)
        return manifest

    async def start_browser(self, args):
        if self.browser_url and self.processes['vite'].poll() is not None:
            self.browser_url = None
        if self.browser_recorder_port and self.processes['browser-recorder'].poll() is not None:
            self.browser_recorder_port = None
        if self.browser is None:
            self.browser = await BrowserConnection(self.directory).start()
        if args.get('record') and self.browser_recorder_port is None:
            self.browser_recorder_port = free_port()
            command = [sys.executable, str(ROOT / 'scripts/hangprinter_flight_recorder.py'),
                       '--port', str(self.browser_recorder_port), '--output', str(self.directory / 'browser-recordings'), '--no-viewer']
            viewer = os.environ.get('HP_SIM5_VIEWER_URL')
            if viewer:
                command += ['--viewer-endpoint', viewer]
            process, log = self.spawn('browser-recorder', command)
            for _ in range(150):
                if process.poll() is not None:
                    raise RuntimeError(f'Browser recorder failed; read {log}')
                try:
                    reader, writer = await asyncio.open_connection('127.0.0.1', self.browser_recorder_port)
                    writer.close()
                    await writer.wait_closed()
                    break
                except OSError:
                    await asyncio.sleep(.1)
            else:
                raise RuntimeError(f'Browser recorder did not become ready; read {log}')
        if self.browser_url is None:
            port = free_port()
            process, log = self.spawn('vite', ['node', 'node_modules/vite/bin/vite.js',
                                               '--host', '127.0.0.1', '--port', str(port), '--strictPort'])
            self.browser_url = f'http://127.0.0.1:{port}/hp-sim5/hp-sim-3d/'
            def check_vite():
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline and process.poll() is None:
                    try:
                        with urlopen(self.browser_url, timeout=1) as response:
                            if response.status == 200:
                                return
                    except OSError:
                        time.sleep(.1)
                raise RuntimeError(f'Vite failed readiness; read {log}')
            await asyncio.to_thread(check_vite)
        from urllib.parse import urlencode
        query = {'research_ws': self.browser.url}
        if self.browser_recorder_port:
            query['rerun_ws'] = f'ws://127.0.0.1:{self.browser_recorder_port}'
        return {'url': self.browser_url + '?' + urlencode(query), 'backend': 'browser-js',
                'native_session_id': self.session_id, 'shared_with_native': False,
                'recordings': str(self.directory / 'browser-recordings'),
                'log': str(self.directory / 'vite.log')}

    async def run_job(self, job, args):
        try:
            job['result'] = await self.collect(args, job)
            if job['status'] != 'cancelling':
                job['status'] = job['result']['status']
        except Exception as error:
            job.update(status='failed', error=str(error), reset_required=bool(self.session.error))
        finally:
            if job['status'] != 'cancelling':
                self.busy = False
                self.active_job = None

    async def cancel_job(self, job):
        job['cancel_boundary'] = await self.session.stop_at_boundary()
        try:
            job['collector_boundary'] = await asyncio.to_thread(request, self.collector_url, 'cancel',
                                                               token=self.token, timeout=5)
        except (OSError, RuntimeError, ValueError) as error:
            job['collector_cancel_error'] = str(error)
        for name in ('rrf', 'collector'):
            await asyncio.to_thread(stop_process, self.processes[name])
        await job['task']
        job['status'] = 'cancelled'
        result = job.get('result')
        if result is not None:
            result.update(status='cancelled', collector_boundary=job.get('collector_boundary'),
                          cancel_boundary=job['cancel_boundary'], reset_required=True)
            write_json(Path(result['artifacts']['manifest']), result)
        self.busy = False
        self.active_job = None

    async def dispatch(self, operation, args):
        if operation == 'preflight':
            if set(args) - {'expected_configuration'}:
                raise ValueError('Supply only expected_configuration')
            if self.preflight_lock.locked() or self.changing_world or self.stop.is_set():
                raise ValueError('Preflight/restart/shutdown is already in progress; retry after it completes')
            async with self.preflight_lock:
                return await preflight(self, ROOT, args.get('expected_configuration'))
        if operation == 'start_test':
            if self.stop.is_set():
                raise RuntimeError('Supervisor is shutting down')
            return self.tests.start(args)
        if operation == 'test_status':
            return self.tests.status(args.get('job_id'))
        if operation == 'cancel_test':
            return await self.tests.cancel(args.get('job_id'))
        if operation == 'start_autocal':
            if self.changing_world:
                raise ValueError('World restart is in progress')
            if self.stop.is_set():
                raise RuntimeError('Supervisor is shutting down')
            if 'machine' not in args and self.configuration is not None:
                args = {**args, 'machine': self.configuration.machine}
            return self.autocal.start(args)
        if operation == 'autocal_status':
            return self.autocal.status(args.get('job_id'))
        if operation == 'cancel_autocal':
            return await self.autocal.cancel(args.get('job_id'))
        if operation in ('job_status', 'cancel_job'):
            job = self.jobs.get(args.get('job_id'))
            if job is None:
                raise ValueError('Unknown collection job')
            if operation == 'cancel_job':
                if job['status'] == 'running':
                    job['status'] = 'cancelling'
                    job['cancel_task'] = asyncio.create_task(self.cancel_job(job))
                if job.get('cancel_task'):
                    await asyncio.shield(job['cancel_task'])
            result = {key: value for key, value in job.items() if key not in ('task', 'cancel_task')}
            if job['status'] in ('running', 'cancelling'):
                result['progress'] = {'step': self.session.step, 'sim_time_s': self.session.step * self.session.dt,
                                      'queue_length': self.session.queue_length()}
            return result
        if operation in ('capture_context', 'clock', 'advance') and self.session is None:
            raise RuntimeError(UNAVAILABLE if self.configuration is None else 'World unavailable; inspect status and reset_session')
        if operation == 'capture_context':
            message = args.get('message')
            if not isinstance(message, str) or not message.strip():
                raise ValueError('Supply a research message')
            step = args.get('step', self.session.step)
            if type(step) is not int or not 0 <= step <= self.session.step:
                raise ValueError('Select a recorded native step in this session')
            if step == self.session.step:
                self.session.observe()
            observation = recording = recording_step = scene_generation = None
            with (self.session_dir / 'events.jsonl').open() as events:
                for line in events:
                    event = json.loads(line)
                    if event['type'] == 'observation' and event['step'] == step and event['epoch'] == self.session.epoch:
                        observation = event['sample']
                        recording = event.get('recording')
                        recording_step = event.get('recording_step')
                        scene_generation = event.get('scene_generation')
            if observation is None:
                raise ValueError('No numerical observation exists at this step in the current generation')
            context = {'capture_id': uuid.uuid4().hex, 'backend': self.session.backend, 'session_id': self.session_id,
                       'scene_generation': scene_generation, 'sim_step_in_generation': step,
                       'sim_step': step if recording_step is None else recording_step,
                       'sim_time_s': step * self.session.dt,
                       'timeline': 'sim_step', 'selected_entity': args.get('selected_entity'), 'message': message,
                       'recording': recording, 'observation': observation}
            self.directory.mkdir(parents=True, exist_ok=True)
            with (self.directory / 'native-context.jsonl').open('a') as output:
                output.write(encode(context) + '\n')
            return context
        if operation == 'browser':
            async with self.browser_lock:
                return await self.start_browser(args)
        if operation == 'browser_status':
            status = self.browser.status() if self.browser else {'backend': 'browser-js', 'connected': False}
            status['recordings'] = [json.loads(path.read_text()) for path in
                                    sorted((self.directory / 'browser-recordings').glob('*.json'))]
            return status
        if operation == 'browser_action':
            if not self.browser:
                raise RuntimeError('Start the browser service first')
            return await self.browser.call(args['action'], args.get('args', {}), args['page_id'])
        if operation == 'status':
            return self.status()
        if operation == 'clock':
            return self.session.status()
        if operation == 'advance':
            seconds = args.get('seconds', 0)
            if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
                raise ValueError('seconds must be a number')
            return await self.session.advance(seconds * self.session.speed)
        if operation == 'shutdown':
            self.stop.set()
            await self.tests.close()
            await self.autocal.close()
            if self.active_job is not None:
                await self.dispatch('cancel_job', {'job_id': self.active_job})
            return {'stopping': True}
        if operation in ('reset', 'configure') and (self.active_job or self.autocal.active):
            raise ValueError('A job is active; explicitly cancel_collection or cancel_autocal first')
        if operation in ('reset', 'configure') and self.preflight_lock.locked():
            raise ValueError('Preflight is in progress; retry after it completes')
        if self.busy:
            raise ValueError('Session has an active operation')
        worker_failed = self.session is not None and self.session.js_physics is not None and self.session.js_physics.process.poll() is not None
        if operation != 'configure' and self.configuration is None:
            raise RuntimeError(UNAVAILABLE)
        if operation not in ('reset', 'configure') and (self.session is None or self.session.error or worker_failed or
                                    any(self.processes[name].poll() is not None for name in ('rrf', 'collector'))):
            raise RuntimeError(f'Session failed; inspect status and reset_session: {self.runtime_error or (self.session.error if self.session else 'world unavailable')}')
        self.busy = True
        try:
            if operation == 'start_collection':
                job = {'job_id': uuid.uuid4().hex, 'status': 'running', 'session_id': self.session_id,
                       'backend': self.session.backend}
                self.jobs[job['job_id']] = job
                self.active_job = job['job_id']
                job['task'] = asyncio.create_task(self.run_job(job, args))
                return {key: value for key, value in job.items() if key != 'task'}
            if operation == 'collect':
                return await self.collect(args)
            if operation == 'gcode':
                line = args.get('line')
                if not isinstance(line, str) or not line.strip() or len(line) > 1000 or '\n' in line or '\r' in line:
                    raise ValueError('Supply one G-code line of at most 1000 characters')
                return await asyncio.to_thread(request, self.collector_url, 'gcode', {'line': line}, token=self.token)
            if operation == 'step':
                steps = args.get('steps', 1)
                if type(steps) is not int or not 1 <= steps <= 10_000:
                    raise ValueError('steps must be an integer in [1, 10000]')
                result = await self.session.advance(steps * self.session.dt)
                self.session.observe()
                if self.session.recording is not None:
                    self.session.recorder.flush()
                    self.session.recording.flush(timeout_sec=5)
                return result
            if operation in ('reset', 'configure'):
                if operation == 'configure' and 'machine' not in args and self.configuration is not None:
                    args = {**args, 'machine': self.configuration.machine}
                config = world_configuration(ROOT, args, backend=self.backend) if operation == 'configure' else self.configuration
                self.changing_world = True
                try:
                    await self.start(config)
                finally:
                    self.changing_world = False
                return self.status()
            raise ValueError('Unknown runtime operation')
        finally:
            if operation != 'start_collection' or self.active_job is None:
                self.busy = False

    async def connection(self, reader, writer):
        task = asyncio.current_task()
        self.handlers.add(task)
        try:
            await self.handle_http(reader, writer)
        finally:
            self.handlers.discard(task)
            writer.close()

    async def handle_http(self, reader, writer):
        try:
            header = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), timeout=5)
            lines = header.decode().split('\r\n')
            headers = {k.lower(): v for k, v in (line.split(': ', 1) for line in lines[1:] if ': ' in line)}
            if headers.get('authorization') != f'Bearer {self.token}':
                raise ValueError('Unauthorized')
            size = int(headers.get('content-length', 0))
            if not 0 <= size <= 1_000_000:
                raise ValueError('Request body too large')
            body = await reader.readexactly(size)
            result = await self.dispatch(lines[0].split()[1].strip('/'), json.loads(body or '{}'))
            data = encode(result).encode()
            status = '200 OK'
        except Exception as error:
            result, status = {'error': str(error)}, '400 Bad Request'
            data = encode(result).encode()
        writer.write(f'HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {len(data)}\r\nConnection: close\r\n\r\n'.encode() + data)
        await writer.drain()
        writer.close()
        await writer.wait_closed()

    async def close_session(self):
        if self.browser is not None:
            await self.browser.close()
            self.browser = None
        self.browser_recorder_port = None
        if self.socket_task is not None:
            self.socket_task.cancel()
            await asyncio.gather(self.socket_task, return_exceptions=True)
        for process in reversed(list(self.processes.values())):
            await asyncio.to_thread(stop_process, process)
        self.processes.clear()
        if self.vsd_temp is not None:
            self.vsd_temp.cleanup()
            self.vsd_temp = None
        self.browser_url = None
        if self.session is not None:
            self.session.observe()
            self.session.event('session_archived', session_id=self.session_id)
            self.world_metadata.update(status='archived', end_step=self.session.step, reset_required=bool(self.session.error))
            write_json(self.session_dir / 'manifest.json', self.world_metadata)
            self.session.close()
            self.session = None


async def main():
    runtime = Runtime(*sys.argv[1:])
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, runtime.stop.set)
    server = None
    async def watch_owner():
        owner = json.loads(os.environ.get('HP_SIM5_RUNTIME_OWNER', 'null'))
        while owner and not runtime.stop.is_set():
            if not process_live(owner):
                runtime.stop.set()
                return
            await asyncio.sleep(.2)
    owner_watch = asyncio.create_task(watch_owner())
    try:
        server = await asyncio.start_server(runtime.connection, '127.0.0.1', urlparse(runtime.endpoint).port)
        async with server:
            await runtime.stop.wait()
    finally:
        owner_watch.cancel()
        await asyncio.gather(owner_watch, return_exceptions=True)
        if server is not None:
            server.close()
        await runtime.autocal.close()
        await runtime.tests.close()
        if runtime.active_job is not None:
            await runtime.dispatch('cancel_job', {'job_id': runtime.active_job})
        pending = [task for job in runtime.jobs.values() for key, task in job.items() if key in ('task', 'cancel_task')] + list(runtime.handlers)
        for task in pending:
            task.cancel()
        await asyncio.gather(*pending, return_exceptions=True)
        await runtime.close_session()


if __name__ == '__main__':
    asyncio.run(main())
