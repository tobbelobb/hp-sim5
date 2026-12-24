"""Persistent fixed-step native world implementing the browser's bridge protocol."""
import asyncio
import json
import math
import os
import time
import uuid
from pathlib import Path

import rerun as rr
from websockets.asyncio.client import connect

from . import mirror
from .experiments import DEFAULT_SCENE, encode, repo_path, sample, validate_commands
from .js_physics import JSPhysics
from .recording import RerunSystem, blueprint


class NativeSession:
    # simulation_settings: closedLoopMotorsEnabled and closedLoopServoSpeedup (a number >= 1,
    # 'odrive' or 'perfect'); omitted ones take a collection world's defaults: closed loop on
    # the scenes' ODrive drives (hp-sim-3d/app/servo-tracking.js COLLECTION_SERVO_SPEEDUP).
    def __init__(self, root, directory, scene=DEFAULT_SCENE, *, backend='headless-js', record=True, frozen_scene=None, layering=True,
                 simulation_settings=None):
        if backend != 'headless-js':
            raise ValueError('Only the native Rust physics backend is available')
        self.backend = backend
        self.recording_enabled = record
        self.root = Path(root).resolve()
        self.js_physics = None
        self.worker_lock = asyncio.Lock()
        self.physics_wall_s = 0.
        self.worker_wall_s = 0.
        self.observation_wall_s = 0.
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.layering = layering
        self.requested_simulation_settings = dict(simulation_settings or {})
        if frozen_scene is None:
            frozen_scene = repo_path(self.root, scene).read_text()
        self.frozen_scene = frozen_scene
        self.scene_path = self.directory / 'scene.usda'
        self.scene_path.write_text(self.frozen_scene)
        self.world = mirror.World()
        self.remote = mirror.RemoteSpoolSystem()
        self.dt = None
        self.step = 0
        self.recording_step_offset = 0
        self.epoch = 0
        self.motion_session = None
        self.motion_session_reset = False
        self.retired_sessions = set()
        self.motion_senders = {}
        self.collector_time_s = 0.
        self.speed = 1.
        self.connected = asyncio.Event()
        self.lock = asyncio.Lock()
        self.error = None
        self.deadline = None
        self.cancel_requested = False
        self.recording_id = uuid.uuid4().hex
        self.events = (self.directory / 'events.jsonl').open('w')
        self.recording = None
        self.recorder = None
        try:
            self._start_physics()
            self.trace_service_settings()
            self.start_recording(self.directory / 'recording.rrd')
        except Exception:
            self.close()
            raise

    def _start_physics(self):
        self.js_physics = JSPhysics(self.root, self.directory, self.scene_path, layering=self.layering, dt=self.dt,
                                    simulation_settings=self.requested_simulation_settings)
        state = self.js_physics.request(dt=self.dt)
        self.dt = state['dt_s']
        if not math.isclose(self.dt, .002, abs_tol=1e-12):
            raise ValueError('RRF bridge requires a 0.002 s physics timestep')
        # Each new worker starts at generation 1. The session owns the generation across resets.
        mirror.apply_state(self.world, state, scene_generation=self.epoch + 1)
        self.remote.axis_to_entity = {axis: list(ids) for axis, ids in state.get('axes', {}).items()}
        self.remote.set_queue_length(state.get('queue_length', 0))
        if len(self.remote.axis_to_entity) < 4 or set(self.remote.axis_to_entity) - set('ABCDIJKLO'):
            raise ValueError('Collection requires Hangprinter spool axes')

    def trace_service_settings(self):
        # Each world's starting motor settings, which no bridge payload states, so that
        # replays (scripts/replay_collection.py) run the same motors.
        settings = self.js_physics.simulation_settings
        self.event('service_settings', **{key: settings[key] for key in ('closedLoopMotorsEnabled', 'closedLoopServoSpeedup')})

    def start_recording(self, path):
        if self.recording is not None:
            self.recorder.flush()
            self.recording.flush(timeout_sec=5)
            self.recording.disconnect()  # finalize this file's footer before returning it
        self.recording_path = Path(path)
        self.last_observed = None
        if not self.recording_enabled:
            self.recorder = None
            self.observe()
            return
        self.recording = rr.RecordingStream('hp-sim5 collection', recording_id=self.recording_id,
            batcher_config=rr.ChunkBatcherConfig(flush_tick=5., flush_num_bytes=16 * 1024 * 1024))
        sinks = [rr.FileSink(self.recording_path)]
        viewer = os.environ.get('HP_SIM5_VIEWER_URL')
        self.live_viewer = bool(viewer)
        self.next_live_flush = time.monotonic() + 5
        if viewer:
            sinks.append(rr.GrpcSink(viewer.replace('http://', 'rerun+http://') + '/proxy'))
        self.recording.set_sinks(*sinks, default_blueprint=blueprint(timeline='sim_step'))
        self.recorder = RerunSystem(self.recording)
        self.last_observed = None
        self.observe()
        if self.live_viewer:
            self.recorder.flush()

    def event(self, kind, **values):
        self.events.write(encode({'type': kind, 'epoch': self.epoch, 'step': self.step,
                                 'sim_time_s': self.step * self.dt, 'scene_generation': self.world.get_resource('sceneGeneration'), **values}) + '\n')
        self.events.flush()

    def observe(self):
        # Record at 10 simulated Hz and at every encoder observation. Physics remains 500 Hz.
        if self.last_observed == (self.epoch, self.step):
            return
        started = time.monotonic()
        self.last_observed = (self.epoch, self.step)
        recording_step = None
        if self.recorder is not None:
            recording_step = self.recording_step_offset + self.step
            self.recorder.step = self.step
            self.recorder.elapsed = self.step * self.dt
            self.recorder.update(self.world, 0., recording_step=recording_step)
        self.event('observation', sample=sample(self.world, self.step, self.dt),
                   recording=str(self.recording_path) if self.recording is not None else None,
                   recording_step=recording_step)
        if self.recording is not None and self.live_viewer and time.monotonic() >= self.next_live_flush:
            # Explicit delivery also updates the Viewer during long collector advances.
            self.recorder.flush()
            self.recording.flush(timeout_sec=5)
            self.next_live_flush = time.monotonic() + 5
        self.observation_wall_s += time.monotonic() - started

    def encoder_angles(self, axes):
        # Match externalCommandSocket: first mapped EncoderComponent, raw degrees.
        result = []
        for axis in axes:
            angle = None
            for entity in self.remote.axis_to_entity.get(axis, []):
                encoder = self.world.get_component(entity, mirror.EncoderComponent)
                if encoder is not None and math.isfinite(encoder.angle):
                    angle = math.degrees(encoder.angle)
                    break
            result.append(angle)
        return result

    def stop_execution(self):
        # Called on the event loop between fixed steps. No later payload may mutate this world.
        self.cancel_requested = True
        queued = self.queue_length()
        self.remote.clear_command_queue()
        if self.js_physics is not None:
            state = self.js_physics.request(clear_commands=True)
            mirror.apply_state(self.world, state, scene_generation=self.epoch + 1)
            self.remote.set_queue_length(state.get('queue_length', 0))
        self.error = 'Collection cancelled; reset_session is required'
        self.observe()
        self.event('execution_cancelled', discarded_commands=queued)
        return {'step': self.step, 'sim_time_s': self.step * self.dt,
                'discarded_commands': queued, 'boundary': 'before next fixed physics step',
                'reset_required': True}

    async def stop_at_boundary(self):
        self.cancel_requested = True
        # JS yields between bounded batches; report the observed stopped step.
        async with self.worker_lock:
            return self.stop_execution()

    async def advance_js(self, count):
        remaining = count
        while remaining:
            if self.cancel_requested:
                raise RuntimeError(self.error or 'Collection cancelled; reset_session is required')
            if self.deadline is not None and time.monotonic() > self.deadline:
                raise TimeoutError('Collection exceeded its wall-time budget')
            batch = min(remaining, 50 - self.step % 50)
            async with self.worker_lock:
                if self.cancel_requested:
                    raise RuntimeError(self.error or 'Collection cancelled; reset_session is required')
                commands = list(self.remote.commands)
                self.remote.clear_command_queue()
                started = time.monotonic()
                # One bounded batch takes milliseconds; yield between batches so
                # cancellation and bridge delivery do not wait for an entire move.
                state = self.js_physics.request(steps=batch, commands=commands)
                self.worker_wall_s += time.monotonic() - started
                self.physics_wall_s += state['physics_wall_s'] - self.js_physics.physics_wall_s
                self.js_physics.physics_wall_s = state['physics_wall_s']
                if state['step'] != self.step + batch:
                    raise RuntimeError('JS worker did not execute the requested fixed steps')
                mirror.apply_state(self.world, state, scene_generation=self.epoch + 1)
                self.remote.set_queue_length(state.get('queue_length', 0))
                self.step = state['step']
                self.collector_time_s += batch * self.dt / self.speed
                if self.step % 50 == 0:
                    self.observe()
            remaining -= batch
            await asyncio.sleep(0)
        if self.cancel_requested:
            raise RuntimeError(self.error or 'Collection cancelled; reset_session is required')
        if self.recording is not None and self.live_viewer:
            self.recorder.flush()
        return self.status()

    def queue_length(self):
        return self.remote.get_queue_length()

    async def advance(self, seconds=0., *, drain=False):
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not math.isfinite(seconds) or not 0 <= seconds <= 120:
            raise ValueError('Advance seconds must be finite and in [0, 120]')
        async with self.lock:
            count = max(math.ceil(seconds / self.dt - 1e-9), self.queue_length() if drain else 0)
            if count > 60_000:
                raise ValueError('Motion exceeds the 60,000-step completion bound')
            return await self.advance_js(count)

    def status(self):
        return {'connected': self.connected.is_set(), 'epoch': self.epoch, 'step': self.step,
                'sim_time_s': self.step * self.dt, 'collector_time_s': self.collector_time_s,
                'dt_s': self.dt, 'speed_scale': self.speed, 'queue_length': self.queue_length(),
                'layering_flags': {key: self.world.get_resource(key) for key in
                    ('enableLayering', 'layeringFrictionEffectiveRadius', 'layeringRenderWraps')},
                'cable_half_widths_m': sorted({self.world.get_component(entity, mirror.CablePathComponent).cable_half_width
                                              for entity in self.world.query([mirror.CablePathComponent])}),
                'simulation_settings': self.js_physics.simulation_settings,
                'backend': self.backend, 'physics_engine': self.js_physics.physics_engine,
                'physics_artifact': self.js_physics.physics_artifact,
                'physics_wall_s': self.physics_wall_s,
                'worker_wall_s': self.worker_wall_s,
                'observation_wall_s': self.observation_wall_s,
                'clock': 'fixed-step; collector delays advance simulation time', 'error': self.error}

    # Only an applied reset starts the session it proposes; the bridge clears its
    # delivery failure only on the acknowledgement.
    async def _reset(self, payload, received_at):
        session = payload.get('session')
        if session is not None and session == self.motion_session and self.motion_session_reset:
            return {'type': 'reset_ack', 'session': session, 'generation': self.epoch}
        sender, _, count = str(session).rpartition(':')
        older = sender and count.isdigit() and int(count) <= self.motion_senders.get(sender, 0)
        if session is not None and (session in self.retired_sessions or session == self.motion_session or older):
            return {'type': 'reset_rejected', 'reason': 'session_superseded', 'session': session}
        if session is not None and not (sender and count.isdigit()):
            return {'type': 'reset_rejected', 'reason': 'session_required', 'session': session}
        async with self.lock:
            expires = payload.get('expiresInMs')
            if received_at is not None and isinstance(expires, (int, float)) and (time.monotonic() - received_at) * 1000 > expires:
                return {'type': 'reset_rejected', 'reason': 'reset_expired', 'session': session}
            old_world = self.world
            self.world = mirror.World()
            self.epoch += 1
            self.js_physics.close()
            self.dt = None
            self._start_physics()
            assert self.world is not old_world
            # Reserve the next recording step for the new world's step zero.
            self.recording_step_offset += self.step + 1
            self.step = 0
            self.remote.clear_command_queue()
            self.trace_service_settings()
            self.observe()
        if session is not None:
            if self.motion_session is not None:
                self.retired_sessions.add(self.motion_session)
            self.motion_session = session
            self.motion_session_reset = True
            self.motion_senders[sender] = int(count)
        return {'type': 'reset_ack', 'session': session, 'generation': self.epoch}

    # The bridge's motion session (integrations/shared/motionDeliveryGuard.js): a sender's
    # first session starts with its first payload, later ones only through an applied
    # reset; payloads of an earlier session neither move nor observe this world.
    def _session_refusal(self, session):
        if session is None or session == self.motion_session:
            return None
        if session in self.retired_sessions:
            return 'session_superseded'
        sender, _, count = str(session).rpartition(':')
        if not (sender and count.isdigit()):
            return 'session_required'
        if count == '1' and sender not in self.motion_senders and self.motion_session is None:
            self.motion_session = session
            self.motion_senders[sender] = 1
            return None
        return 'session_not_established'

    async def handle(self, payload, received_at=None):
        if self.cancel_requested:
            raise RuntimeError(self.error)
        kind = payload.get('type')
        self.event('bridge_payload', payload=payload)
        session = payload.get('session')
        if kind == 'reset':
            return await self._reset(payload, received_at)
        refusal = self._session_refusal(session) if kind == 'encoder_request' or kind == 'command' or 'commands' in payload else None
        if refusal and kind == 'encoder_request':
            return {'type': 'encoder_response', 'requestId': payload['requestId'], 'session': session,
                    'axes': payload['axes'], 'anglesDeg': [], 'sessionError': refusal}
        if refusal:
            return {'type': 'motion_session_invalidated', 'reason': refusal, 'session': session}
        if kind == 'encoder_request':
            if payload['axes']:
                await self.advance(drain=True)
            angles = self.encoder_angles(payload['axes'])
            self.observe()
            if self.recording is not None and self.live_viewer:
                self.recorder.flush()
            self.event('encoder_response', request_id=payload['requestId'], axes=payload['axes'], angles_deg=angles)
            observation = self.world.get_resource('forceObservation')
            extra = {}
            if observation and payload['axes']:
                motors = [m for m in observation['motors'] if m['axis'] in payload['axes']]
                if motors:
                    extra['forceObservation'] = {**observation, 'motors': motors, 'generation': self.world.get_resource('sceneGeneration')}
            return {'type': 'encoder_response', **extra, 'requestId': payload['requestId'], 'session': payload.get('session'),
                    'axes': payload['axes'], 'anglesDeg': angles}
        if kind == 'set_speed_scale':
            value = payload['value']
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError('Speed scale must be positive and finite')
            self.speed = value
        if kind and kind.startswith('klipper_'):
            raise ValueError('Klipper streamed motion is not supported by this RRF session')
        commands = ([payload['command']] if kind == 'command' else []) + payload.get('commands', [])
        # Bridge records carry firmware provenance which the motor API does not consume,
        # and, like the browser, the world ignores motors its scene does not have.
        axes = set(self.remote.axis_to_entity)
        def plain(command):
            if command.get('type') == 'Frame' and isinstance(command.get('commands'), list):
                return {**command, 'commands': [entry for entry in map(plain, command['commands']) if entry is not None]}
            if command.get('type') in ('SetTorqueMode', 'SetPositionMode') and command.get('axis') not in axes:
                return None
            if command.get('type') in ('Move', 'Add to reference'):
                return {k: v for k, v in command.items() if k in axes or k in ('type', 'E', 'axes')}
            return {k: v for k, v in command.items() if k not in ('driver', 'timestamp')}
        commands = [entry for entry in map(plain, commands) if entry is not None]
        validate_commands(commands, axes, 60_000)
        steps = sum(command['steps'] if command.get('type') == 'Idle' else 1 for command in commands)
        if self.queue_length() + steps > 60_000:
            raise ValueError('Native command queue exceeds 60,000 steps')
        for command in commands:
            self.remote.add_command(command)

    async def run_socket(self, url):
        try:
            async with connect(url, max_size=16 * 1024 * 1024) as socket:
                self.connected.set()
                # Stamp each message on arrival, so a reset that waits behind slow work expires.
                inbox = asyncio.Queue()

                async def receive():
                    async for message in socket:
                        await inbox.put((time.monotonic(), message))
                    await inbox.put(None)
                reader = asyncio.create_task(receive())
                try:
                    while (item := await inbox.get()) is not None:
                        received_at, message = item
                        payload = json.loads(message)
                        # Over the socket every session payload must name its session.
                        if isinstance(payload, dict) and payload.get('session') is None:
                            payload['session'] = ''
                        response = await self.handle(payload, received_at=received_at)
                        if response is not None:
                            await socket.send(encode(response))
                finally:
                    reader.cancel()
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self.error = str(error)
            self.event('failure', error=self.error)
        finally:
            self.connected.clear()

    def close(self):
        if self.js_physics:
            self.js_physics.close()
        if self.recording is not None:
            if self.recorder is not None:
                self.recorder.flush()
            self.recording.flush(timeout_sec=5)
            self.recording.disconnect()
