import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import fs from 'node:fs/promises';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import test from 'node:test';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { compareCheckpoints, loadWorkload, runTrajectory } from '../../scripts/profile_headless.mjs';
import { preparePhysicsArtifacts } from './physics_artifacts.mjs';

preparePhysicsArtifacts('native');
const scene = new URL('../../public/usd_scenes/hp3.usda', import.meta.url);
const service = new URL('../../scripts/autocal_headless.mjs', import.meta.url);

async function listen(server) {
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  return server.address().port;
}

async function startService(t, { preload, firmwareReply = 'ok', layering = true } = {}) {
  const directory = await fs.mkdtemp(path.join(os.tmpdir(), 'autocal-headless-'));
  const firmware = http.createServer((_request, reply) => reply.end(firmwareReply));
  const firmwarePort = await listen(firmware);
  t.after(() => { firmware.close(); firmware.closeAllConnections(); });
  const reservation = http.createServer();
  const port = await listen(reservation);
  await new Promise(resolve => reservation.close(resolve));

  const child = spawn(process.execPath, [
    ...(preload ? ['--import', `data:text/javascript,${encodeURIComponent(preload)}`] : []),
    fileURLToPath(service), fileURLToPath(scene), `http://127.0.0.1:${firmwarePort}`,
    '0', String(port), directory, String(layering), 'none',
  ], {
    env: { ...process.env, AUTOCAL_REFERENCE_WS: '', HP_SIM5_KEEP_EVENTS_LOG: '0',
      HP_SIM5_AUTOCAL_MAX_PHYSICS_STEPS: '', HP_SIM5_PHYSICS_SOLVER: 'native' },
    stdio: ['ignore', 'ignore', 'pipe'],
  });
  let stderr = '';
  child.stderr.setEncoding('utf8').on('data', chunk => { stderr += chunk; });
  const exited = once(child, 'exit');
  const stop = async () => {
    if (child.exitCode === null && child.signalCode === null) child.kill();
    const [exitCode] = await exited;
    return exitCode;
  };
  t.after(async () => {
    await stop();
    await fs.rm(directory, { recursive: true, force: true });
  });

  const request = async (endpoint, args = {}) => {
    const response = await fetch(`http://127.0.0.1:${port}/${endpoint}`, {
      method: 'POST', body: JSON.stringify(args), signal: AbortSignal.timeout(3000),
    });
    return { status: response.status, body: await response.json() };
  };
  const ok = async (endpoint, args) => {
    const { status, body } = await request(endpoint, args);
    assert.equal(status, 200, JSON.stringify(body));
    return body;
  };
  for (let attempt = 0; attempt < 150 && child.exitCode === null; attempt++) {
    const ready = await request('status').catch(() => null);
    if (ready?.status === 200) return { request, ok, directory, stop };
    await delay(20);
  }
  assert.fail(`Headless service failed to start: ${stderr}`);
}

test('default autocal trace replays queued firmware motion and idle batches with single steps', async t => {
  const firmwareReply = [
    'ok', '---MOTION---', 'D,40.0,1,0',
    '0,40,0,3000,0,0,10,0,0', '1,40,12000,3000,0,0,10,0,0',
  ].join('\n');
  const { ok, directory, stop } = await startService(t, { firmwareReply, layering: false });
  const settings = { type: 'simulation_settings', lineLayeringEnabled: false, physicsSubsteps: 3,
    closedLoopMotorsEnabled: true };
  const { dt_s: dt, settings: applied } = await ok('payload', { payload: settings });
  assert.equal(applied.physicsSubsteps, 3);
  const queued = await ok('gcode', { line: 'G1 A1' });
  assert.ok(queued.queue_length > 3);
  const first = await ok('advance', { seconds: dt * 3 });
  assert.equal(first.queue_length, queued.queue_length - 3);
  const read = requestId => ok('payload', { payload: { type: 'encoder_request', axes: ['A'], requestId } });
  const drained = await read(20);
  assert.equal(drained.queue_length, 0);
  assert.equal(drained.step, queued.queue_length);
  const idle = await ok('advance', { seconds: dt * 1003 });
  assert.equal(idle.step, drained.step + 1003);
  assert.equal(idle.total_steps, idle.step);
  assert.ok(Math.abs(idle.collector_time_s - idle.step * dt) < 1e-12);
  await read(21);
  const effector = await ok('effector');
  assert.equal(await stop(), 0);

  const trace = await fs.readFile(path.join(directory, 'events.jsonl'), 'utf8');
  const events = trace.trim().split('\n').map(JSON.parse);
  const [motion] = events.filter(event => event.payload?.commands);
  assert.equal(motion.step, 0);
  assert.ok(motion.payload.commands.some(command => command.type === 'Move'));
  assert.ok(motion.payload.commands.some(command => command.type === 'Idle'));
  assert.ok(events.some(event => event.payload?.physicsSubsteps === 3));
  assert.ok(!events.some(event => event.payload?.type === 'reply' || event.result?.rawMotionLines));

  const workload = loadWorkload(trace, true, { lineLayeringEnabled: false });
  const reference = createHeadlessWorld(await fs.readFile(scene, 'utf8'), { lineLayeringEnabled: false });
  t.after(() => reference.world.getResource('cableSolverBackend').dispose());
  const replay = runTrajectory(reference, workload, workload.steps, workload.steps);
  assert.equal(replay.encoderReads, 2);
  assert.equal(reference.world.getResource('cableHybridTransitionStep'), idle.step * 3);
  assert.ok(replay.maxEncoderErrorDeg < 1e-9);
  compareCheckpoints(effector.result, replay.checkpoints.findLast(checkpoint => checkpoint.snapshot).snapshot.frames
    .filter(frame => frame.kind === 'effector'), { atol: 1e-10, rtol: 1e-10 });

  const replayOutput = path.join(directory, 'replay');
  execFileSync(fileURLToPath(new URL('../../.venv/bin/python', import.meta.url)), [
    fileURLToPath(new URL('../../scripts/replay_collection.py', import.meta.url)),
    fileURLToPath(scene), path.join(directory, 'events.jsonl'), '--output', replayOutput, '--no-record',
  ]);
  const pythonReplay = JSON.parse(await fs.readFile(path.join(replayOutput, 'replay.json'), 'utf8'));
  assert.equal(pythonReplay.encoder_reads, 2);
  assert.ok(pythonReplay.max_encoder_error_deg < 1e-9);
});

test('a numerical error after advancing part of an idle batch permanently fails the service', async t => {
  const nativeEngine = new URL('../../src/js/cable_joints_3d/native_physics_engine.js', import.meta.url);
  const ecs = new URL('../../src/js/cable_joints_3d/ecs.js', import.meta.url);
  const { request, ok, directory, stop } = await startService(t, { preload: `
    import { NativePhysicsEngine } from ${JSON.stringify(nativeEngine.href)};
    import { PositionComponent } from ${JSON.stringify(ecs.href)};
    const batch = NativePhysicsEngine.prototype.stepBatch;
    NativePhysicsEngine.prototype.stepBatch = function (world, dt, count) {
      // Let the real solver advance, then make the rest of the batch fail in Rust.
      if (count < 2) throw new Error('Expected consecutive idle steps');
      batch.call(this, world, dt, 1);
      world.getComponent(this.ids[0], PositionComponent).pos.x = NaN;
      return batch.call(this, world, dt, count - 1);
    };
  ` });
  const queued = await ok('payload', { payload: { type: 'commands', commands: [
    { type: 'Move', A: .0001 }, { type: 'Idle', steps: 8 },
  ] } });
  const failed = await request('advance', { seconds: queued.queue_length * queued.dt_s });
  assert.equal(failed.status, 500);
  assert.match(failed.body.error, /Physics batch failed: Non-finite physics position/);

  const clock = JSON.parse(await fs.readFile(path.join(directory, 'clock.json'), 'utf8'));
  assert.equal(clock.error, failed.body.error);
  assert.equal(clock.step, 1);
  assert.equal(clock.total_steps, 1);
  assert.equal(clock.queue_length, 0);
  for (const [endpoint, args] of [
    ['status'], ['advance', { seconds: queued.dt_s }], ['effector'],
    ['payload', { payload: { type: 'reset' } }], ['gcode', { line: 'M569.3 P40.0' }],
  ]) {
    assert.deepEqual(await request(endpoint, args), failed);
  }
  assert.equal(await stop(), 1);
});
