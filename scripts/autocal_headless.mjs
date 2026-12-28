// Persistent production Rust/WASM world and direct in-process RRF bridge owned by autocal.py.
import { setPhysicsSubsteps } from '../hp-sim-3d/app/physics-substeps.js';
import fs from 'node:fs';
import http from 'node:http';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { setImmediate as yieldStep } from 'node:timers/promises';
import WebSocket from 'ws';
import { createHash } from 'node:crypto';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { setLineLayeringFeatureFlags } from '../hp-sim-3d/app/line-layering-flags.js';
import { setClosedLoopMotorFeatureFlags } from '../hp-sim-3d/app/closed-loop-flags.js';
import { closedLoopServoSpeedupOf, collectionServoSpeedup, reportedServoSpeedup, setClosedLoopServoSpeedup } from '../hp-sim-3d/app/servo-tracking.js';
import { createExternalCommandController } from '../hp-sim-3d/app/externalCommandSocket.js';
import { RrfHttpBridge } from '../integrations/rrf/rrfHttpBridge.js';
import { FlightRecorder } from '../hp-sim-3d/app/flightRecorder.js';
import { captureFlightRecorderSnapshot } from '../hp-sim-3d/app/flightRecorderSnapshot.js';
import { WasmPhysicsEngine } from '../src/js/cable_joints_3d/wasm_physics_engine.js';

const [scene, rrfUrl, _wsPort, apiPort, directory, initialLayering, recordingMode] = process.argv.slice(2);
const sceneText = fs.readFileSync(scene, 'utf8');
const clockPath = `${directory}/clock.json`;
const solverChoice = (process.env.HP_SIM5_PHYSICS_SOLVER || 'native').toLowerCase();
const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
let wasmModule = null, wasmArtifact;
if (solverChoice === 'wasm') {
  const wasmPath = path.resolve(process.env.HP_SIM5_WASM_PATH || path.join(repoRoot, 'public/wasm/cable_solver.wasm'));
  const bytes = fs.readFileSync(wasmPath);
  wasmModule = await WebAssembly.compile(bytes);
  wasmArtifact = { path: wasmPath, sha256: createHash('sha256').update(bytes).digest('hex') };
} else if (solverChoice !== 'native') {
  throw new Error(`Unsupported HP_SIM5_PHYSICS_SOLVER: ${solverChoice} (expected native or wasm)`);
}

let step = 0, epoch = 0, totalSteps = 0, speed = 1, collectorTime = 0, stopped = false, failure = null;
let lineLayeringEnabled = initialLayering === 'true', closedLoopMotorsEnabled = false, physicsSubsteps;
// Autocal stands in for the hardware, so its closed-loop motors start as every
// collection world's do (servo-tracking.js COLLECTION_SERVO_SPEEDUP: the
// scenes' ODrive drives), not on the app's perfect tracking. The collector's
// simulation settings (`--servo-speedup`) change it.
let closedLoopServoSpeedup = collectionServoSpeedup();
let world, remote, dt, bakedScene, bakedSceneFile, bakedSceneHash, physicsBackend, physicsSystem, extruderSystem, researchClock;
const fullEventsLog = recordingMode !== 'none' || process.env.HP_SIM5_KEEP_EVENTS_LOG === '1';
function buildWorld() {
  const cableSolverBackend = wasmModule ? new WasmPhysicsEngine(wasmModule) : undefined;
  ({ world, remote, dt, bakedScene } = createHeadlessWorld(sceneText, {
    lineLayeringEnabled, closedLoopMotorsEnabled, closedLoopServoSpeedup, physicsSubsteps, cableSolverBackend,
  }));
  remote.recordHistory = false;
  physicsBackend = world.getResource('cableSolverBackend');
  physicsSystem = world.systems.find(system => system.physicsSubstep === true) ?? null;
  extruderSystem = world.systems.find(system => system.constructor?.name === 'ExtruderSystem') ?? null;
  if (wasmArtifact) world.setResource('physicsArtifact', wasmArtifact);
  bakedSceneFile = `baked-scene${epoch ? `-${epoch}` : ''}.usda`;
  fs.writeFileSync(`${directory}/${bakedSceneFile}`, bakedScene);
  bakedSceneHash = createHash('sha256').update(bakedScene).digest('hex');
}
buildWorld();
let recordingDrained = false, recordingError = null;
const started = performance.now();
const maxPhysicsSteps = Number(process.env.HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS || Infinity);
let recorder = process.env.AUTOCAL_REFERENCE_WS ? new FlightRecorder({ world,
  url: process.env.AUTOCAL_REFERENCE_WS, WebSocketClass: WebSocket, source: 'headless',
  recordPhysics: recordingMode !== 'events', nonFatal: true }) : null;
function disableRecorder(error) {
  const message = String(error?.message ?? error ?? 'Recording unavailable');
  recordingError ||= message;
  try { recorder?.fail(error instanceof Error ? error : new Error(message)); } catch {}
  recorder = null;
}
function attachRecorder() {
  world.setResource('sceneGeneration', epoch);
  researchClock = { generation: epoch, step: 0, time: 0, source: 'headless.researchClock' };
  world.setResource('researchClock', researchClock);
  world.setResource('timeScale', speed);
  if (!recorder) return;
  recorder.world = world;
  recorder.extendedReference = true;
  recorder.contextProvider = () => ({ backend: 'headless-js', physics_engine: world.getResource('physicsEngine'), physics_artifact: world.getResource('physicsArtifact'), scene, sourceText: sceneText,
    bakedSourceText: bakedScene, baked_scene_file: bakedSceneFile, baked_scene_sha256: bakedSceneHash,
    node_version: process.version, settings: { ...Object.fromEntries(['gravity', 'dt', 'timeScale', 'enableLayering',
      'layeringFrictionEffectiveRadius', 'closedLoopMotorsEnabled', 'physicsSubsteps'].map(key => [key, world.getResource(key)])),
      closedLoopServoSpeedup: reportedServoSpeedup(closedLoopServoSpeedupOf(world)) } });
  world.setResource('flightRecorder', recorder);
  world.registerSystem(recorder);
  if (recorder.socket?.readyState === 1) recorder.update(world, 0);
}
attachRecorder();
if (recorder) {
  try { await recorder.ensureConnected(recorder.url); }
  catch (error) { disableRecorder(error); }
}

const events = fs.openSync(`${directory}/events.jsonl`, 'a');
const EVENT_FLUSH_BYTES = 65536;
let eventBuffer = [];
let eventBufferBytes = 0;
let firmwareCommandEvent = null;
function flushEvents() {
  if (!eventBuffer.length) return;
  fs.writeSync(events, eventBuffer.join(''));
  eventBuffer = [];
  eventBufferBytes = 0;
}
function bufferEvent(record) {
  const line = JSON.stringify(record) + '\n';
  eventBuffer.push(line);
  eventBufferBytes += line.length;
  if (eventBufferBytes >= EVENT_FLUSH_BYTES) flushEvents();
}
function flushFirmwareCommands() {
  if (!firmwareCommandEvent) return;
  bufferEvent(firmwareCommandEvent);
  firmwareCommandEvent = null;
}
function event(type, values = {}) {
  flushFirmwareCommands();
  bufferEvent({ type, epoch, step, sim_time_s: step * dt, ...values });
}
// Each world's starting motors, which a client's settings may not mention,
// so that replays (profile_headless.mjs, replay_collection.py) run the same ones.
function traceServiceSettings() {
  event('service_settings', { closedLoopMotorsEnabled, closedLoopServoSpeedup: reportedServoSpeedup(closedLoopServoSpeedup) });
}
traceServiceSettings();
function traceFirmwareCommand(command) {
  // The replay tools accept both individual commands and FIFO command arrays.
  // Group only firmware commands arriving at the same clock boundary.
  if (!firmwareCommandEvent || firmwareCommandEvent.step !== step || firmwareCommandEvent.epoch !== epoch
      || firmwareCommandEvent.payload.commands.length >= 256) {
    flushFirmwareCommands();
    firmwareCommandEvent = { type: 'bridge_payload', epoch, step, sim_time_s: step * dt,
      payload: { type: 'commands', commands: [] } };
  }
  firmwareCommandEvent.payload.commands.push(command);
}

function effectivePhysicsSubsteps() {
  return physicsSystem?.physicsSubsteps?.(world) ?? world.getResource('physicsSubsteps') ?? 1;
}

function status({ includeArtifact = true } = {}) {
  const base = { backend: 'headless-js', physics_engine: world.getResource('physicsEngine'), step, epoch, total_steps: totalSteps, dt_s: dt,
    simulated_s: totalSteps * dt, collector_time_s: collectorTime, wall_s: (performance.now() - started) / 1000,
    queue_length: remote.getQueueLength(), error: failure, recording_drained: recordingDrained,
    recording_error: recordingError,
    baked_scene_file: bakedSceneFile, baked_scene_sha256: bakedSceneHash,
    settings: { enableLayering: world.getResource('enableLayering') === true,
      closedLoopMotorsEnabled: world.getResource('closedLoopMotorsEnabled') === true,
      closedLoopServoSpeedup: reportedServoSpeedup(closedLoopServoSpeedupOf(world)),
      physicsSubsteps: world.getResource('physicsSubsteps'), effectivePhysicsSubsteps: effectivePhysicsSubsteps(), timeScale: speed } };
  if (includeArtifact) base.physics_artifact = world.getResource('physicsArtifact');
  return base;
}
let lastClockWriteMs = 0;
function writeClock(state = null, { force = false } = {}) {
  const now = performance.now();
  if (!force && now - lastClockWriteMs < 250) return;
  lastClockWriteMs = now;
  const snapshot = state ?? status({ includeArtifact: false });
  // Readers poll this file while physics is advancing. Publish a complete snapshot.
  const temporary = `${clockPath}.tmp`;
  fs.writeFileSync(temporary, JSON.stringify(snapshot));
  fs.renameSync(temporary, clockPath);
}
writeClock(null, { force: true });

async function advance(seconds = 0, drain = false) {
  if (!Number.isFinite(seconds) || seconds < 0) throw new Error('Advance seconds must be finite and nonnegative');
  // Collector waits are simulation seconds, as in createBrowserClock. This
  // headless world already steps as fast as possible; playback speed must not
  // lengthen force trials or change their polling and settling windows.
  const count = Math.max(Math.ceil(seconds / dt - 1e-9), drain ? remote.getQueueLength() : 0);
  if (count <= 0) return;
  const canFastBatch = !recorder && Boolean(physicsBackend?.stepBatch)
    && !world.getResource('pauseState')?.paused && !world.getResource('errorState')?.hasError;
  let remaining = count;
  let batchedAny = false;
  let lastYieldMs = performance.now();
  while (remaining > 0) {
    if (stopped || failure) throw new Error(failure ?? 'Simulation stopped');
    if (totalSteps >= maxPhysicsSteps) {
      failure = 'Physics step budget exhausted';
      throw new Error(failure);
    }
    const budgetLeft = Number.isFinite(maxPhysicsSteps) ? maxPhysicsSteps - totalSteps : remaining;
    if (canFastBatch) {
      const idleRun = remote.consumeIdleRun(Math.min(remaining, budgetLeft, 1000));
      if (idleRun > 0) {
        const substeps = effectivePhysicsSubsteps();
        const savedDt = world.getResource('dt');
        const stepDt = dt / substeps;
        try {
          world.setResource('dt', stepDt);
          const expected = idleRun * substeps;
          if (physicsBackend.stepBatch(world, stepDt, expected) !== expected) {
            throw new Error('Physics backend returned an incomplete batch');
          }
        } catch (error) {
          // Both the queue and the solver may have moved past the published clock.
          failure = `Physics batch failed: ${error.message}`;
          writeClock(null, { force: true });
          throw new Error(failure, { cause: error });
        } finally {
          world.setResource('dt', savedDt);
        }
        step += idleRun;
        totalSteps += idleRun;
        collectorTime += idleRun * dt;
        remaining -= idleRun;
        batchedAny = true;
        researchClock.step = step;
        researchClock.time = step * dt;
        const now = performance.now();
        if (now - lastClockWriteMs >= 250) writeClock();
        if (remaining > 0 && now - lastYieldMs >= 20) {
          lastYieldMs = now;
          await yieldStep();
        }
        continue;
      }
    }
    if (recorder) {
      try {
        if (!recorder.socket || recorder.socket.readyState !== 1) throw new Error(recorder.error || 'Flight recorder disconnected');
        if (!recorder.readyForStep()) await recorder.drain(10000, { all: false });
      } catch (error) { disableRecorder(error); }
    }
    world.update(dt);
    step++;
    totalSteps++;
    collectorTime += dt;
    remaining--;
    researchClock.step = step;
    researchClock.time = step * dt;
    if (totalSteps % 1000 === 0) writeClock();
    if (remaining > 0 && (step & 255) === 0) {
      const now = performance.now();
      if (now - lastYieldMs >= 20) {
        lastYieldMs = now;
        await yieldStep();
      }
    }
  }
  if (batchedAny) {
    extruderSystem?.update(world, dt);
  }
}

// Use the browser's actual command dispatch and encoder conversion directly in-process
// without serializing every 2 ms command through a loopback WebSocket server. The
// controller's replies come back from handlePayload; this socket never opens.
class ObservationSocket {
  static OPEN = 1;
  readyState = 1;
  addEventListener() {}
  send() {}
}
let controller;
function attachController() {
  controller = createExternalCommandController({ world, url: 'ws://observation', WebSocketCtor: ObservationSocket,
    featureFlags: {
      setPhysicsSubstepsState(count) { physicsSubsteps = setPhysicsSubsteps(world, count); },
      get lineLayeringEnabled() { return lineLayeringEnabled; },
      setLineLayeringEnabledState(enabled) {
        lineLayeringEnabled = enabled;
        setLineLayeringFeatureFlags(world, enabled);
      },
      setClosedLoopMotorsEnabledState(enabled) {
        closedLoopMotorsEnabled = enabled;
        setClosedLoopMotorFeatureFlags(world, enabled);
      },
      setServoTrackingState(speedup) { closedLoopServoSpeedup = setClosedLoopServoSpeedup(world, speedup); },
    },
    commands: {
      getRemoteSystem: () => remote,
      pushExternalCommands(batch) { batch.forEach(command => remote.addCommand(command)); return true; },
      handleUserReset() {
        // The new world counts motor and encoder angles from zero, as the browser's does.
        rrfBridge.resetSimulationReference();
        epoch++; step = 0; buildWorld();
        traceServiceSettings();
        attachRecorder();
        attachController();
      },
      applyTimeScaleChange(value) { speed = value; world.setResource('timeScale', speed); },
    }, runtime: { resume() {} }, logger: { info() {}, log() {}, warn() {} },
  });
  controller.connect();
}
attachController();

let encoderRequestSeq = 1;

const FAULT_REPLIES = new Set(['commands_rejected', 'motion_session_invalidated', 'reset_rejected']);

// Applies a payload; resolves with its replies, and fails on any the simulator refused.
async function applyPayload(payload, fromFirmware = false) {
  if (!fullEventsLog && fromFirmware && payload.type === 'command') {
    traceFirmwareCommand(payload.command);
  } else if (fullEventsLog || (!(fromFirmware && payload.type === 'reply')
      && (payload.type !== 'encoder_request' || payload.axes?.length))) {
    event('bridge_payload', { payload });
  }
  const replies = await controller.handlePayload(payload);
  const refused = replies.find(message => FAULT_REPLIES.has(message.type)
    || (message.type === 'encoder_response' && message.sessionError));
  if (refused) throw new Error(`hp-sim refused ${payload.type} (${refused.reason ?? refused.sessionError})`);
  return replies;
}

async function dispatchPayload(payload) {
  if (payload.type === 'encoder_request' && payload.axes.length) await advance(0, true);
  const replies = await applyPayload(payload);
  if (payload.type !== 'encoder_request') return replies;
  const response = replies.find(message => message.type === 'encoder_response' && message.requestId === payload.requestId);
  if (response.anglesDeg.some(value => !Number.isFinite(value))) throw new Error('Non-finite encoder observation');
  if (fullEventsLog || payload.axes.length) {
    event('encoder_response', { request_id: payload.requestId, axes: payload.axes, angles_deg: response.anglesDeg });
  }
  return response;
}

// Firmware output arrives synchronously while RRF replies; a refusal fails the service.
function dispatchFirmwareOutput(payload) {
  applyPayload(payload, true).catch(error => { failure ??= error.message; });
}

const rrfBridge = new RrfHttpBridge({
  baseUrl: rrfUrl.replace(/\/$/, ''),
  remoteSpoolSystem: {
    addCommand(command, { gcode } = {}) {
      if (!command) return;
      dispatchFirmwareOutput({ type: 'command', command, gcode });
    },
  },
  encoderResolver: async ({ axes }) => {
    const res = await dispatchPayload({ type: 'encoder_request', requestId: encoderRequestSeq++, axes });
    return res;
  },
});

async function sendGcodeLine(line, options = {}) {
  const trimmed = line?.trim?.();
  if (!trimmed) return null;
  const result = await rrfBridge.sendGCode(trimmed, { ...options, context: { gcode: trimmed } });
  dispatchFirmwareOutput({ type: 'reply', gcode: trimmed, reply: result.reply });
  return result;
}

let pending = Promise.resolve();
const server = http.createServer(async (request, reply) => {
  reply.setHeader('Content-Type', 'application/json');
  // A collector can disconnect on Ctrl-C while its last advance is still
  // running. Serialize the following application behind that operation;
  // rejecting it as busy loses the selected calibration, and retrying a
  // mutating G-code request would leave its outcome ambiguous.
  const previous = pending;
  let release;
  pending = new Promise(resolve => { release = resolve; });
  await previous;
  try {
    let text = '';
    for await (const chunk of request) text += chunk;
    const args = text ? JSON.parse(text) : {};
    let result;
    let replies;
    if (failure) throw new Error(failure);
    if (recorder && (!recorder.socket || recorder.socket.readyState !== 1)) disableRecorder(recorder.error || 'Flight recorder disconnected');
    if (request.url === '/gcode') {
      const commandId = `${process.pid}:${totalSteps}:${Date.now()}`;
      event('gcode_send', { command_id: commandId, line: args.line });
      recorder?.recordEvent('service_gcode_send', { commandId, line: args.line });
      // Drain outside RRF's short encoder resolver timeout before its M569.3 query.
      if (/^M569\.3\b/i.test(args.line)) await advance(0, true);
      result = await sendGcodeLine(args.line, { timeout: 120000 });
      event('gcode_reply', fullEventsLog ? { command_id: commandId, result } : { command_id: commandId, reply: result?.reply });
      if (/^Error:/im.test(result?.reply ?? '')) throw new Error(result.reply);
      recorder?.recordEvent('service_gcode_reply', { commandId, result });
    } else if (request.url === '/advance') {
      await advance(args.seconds);
    } else if (request.url === '/effector') {
      result = captureFlightRecorderSnapshot(world, { geometryDetail: 'compact' }).frames
        .filter(frame => frame.kind === 'effector');
    } else if (request.url === '/payload') {
      replies = await dispatchPayload(args.payload);
      result = await dispatchPayload({ type: 'encoder_request', requestId: encoderRequestSeq++, axes: [] });
    } else if (request.url !== '/status') throw new Error('Unknown operation');
    if (failure) throw new Error(failure);
    const state = status({ includeArtifact: request.url === '/status' });
    writeClock(request.url === '/status' ? null : state);
    reply.end(JSON.stringify({ ...state, result, replies }));
  } catch (error) {
    reply.writeHead(500).end(JSON.stringify({ error: error.message }));
  } finally { release(); }
});
server.listen(Number(apiPort), '127.0.0.1');
async function close() {
  if (stopped) return;
  stopped = true;
  try {
    // Export only after collection. The scorer runs in a separate process and
    // consumes this file only for a verified, permanently applied calibration.
    if (process.env.HP_SIM5_SAVE_PRINT_START === '1' && !failure && physicsBackend.world) {
      const start = { ...status(), checkpoint: physicsBackend.exportCheckpoint() };
      fs.writeFileSync(`${directory}/print-start.json`, JSON.stringify(start));
    }
    if (recorder) {
      try {
        recorder.recordEvent('service_stopped', status());
        await recorder.drain(10000, { wallTimeoutMs: 10000 });
        recordingDrained = true;
        recorder.disconnect();
      } catch (error) { disableRecorder(error); }
    }
  } catch (error) { failure = error.message; }
  writeClock(status({ includeArtifact: false }), { force: true });
  event('service_stopped', failure ? { error: failure } : {});
  flushEvents();
  fs.closeSync(events);
  server.close();
  process.exit(failure ? 1 : 0);
}
process.once('SIGTERM', close);
process.once('SIGINT', close);
