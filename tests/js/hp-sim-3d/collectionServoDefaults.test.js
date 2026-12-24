// Every collection world runs the same servos by default, the scenes' ODrive
// drives (servo-tracking.js COLLECTION_SERVO_SPEEDUP), and each path's explicit
// override reaches its simulator: Autocal's headless simulator, the native
// collector's physics worker and browser collections (collect_sweep_data.mjs).
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import http from 'node:http';
import os from 'node:os';
import path from 'node:path';
import readline from 'node:readline';
import { COLLECTION_SERVO_SPEEDUP, collectionServoSpeedup, normalizeServoSpeedup, reportedServoSpeedup }
  from '../../../hp-sim-3d/app/servo-tracking.js';
import { parseBridgeArgs, simulatorMotorSettings } from '../../../autocal/control/cli/collect_sweep_data.mjs';

jest.setTimeout(60000);
const SCENE = path.resolve('public/usd_scenes/hp3.usda');
const DEFAULT = reportedServoSpeedup(COLLECTION_SERVO_SPEEDUP);
const children = [], directories = [];
afterAll(() => {
  children.forEach(child => child.kill());
  directories.forEach(directory => fs.rmSync(directory, { recursive: true, force: true }));
});

function listen(server) {
  return new Promise(resolve => server.listen(0, '127.0.0.1', () => resolve(server.address().port)));
}

// The native collector's world (NativeSession → research_physics.mjs).
async function nativeWorkerSettings(initial) {
  const child = spawn(process.execPath, ['scripts/research_physics.mjs', SCENE, 'false', '',
    ...(initial ? [JSON.stringify(initial)] : [])], { stdio: ['pipe', 'pipe', 'ignore'] });
  children.push(child);
  const replies = readline.createInterface({ input: child.stdout })[Symbol.asyncIterator]();
  const request = async body => {
    child.stdin.write(`${JSON.stringify(body)}\n`);
    const reply = JSON.parse((await replies.next()).value);
    if (reply.error) throw new Error(reply.error);
    return reply.simulation_settings;
  };
  try {
    return { started: await request({}), request };
  } finally {
    setImmediate(() => child.stdin.end());
  }
}

// Autocal's headless simulator, with a stand-in firmware server.
async function headlessService() {
  const firmware = http.createServer((_request, reply) => reply.end('ok'));
  const firmwarePort = await listen(firmware);
  const reservation = http.createServer();
  const port = await listen(reservation);
  await new Promise(resolve => reservation.close(resolve));
  const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'collection-servo-'));
  directories.push(directory);
  const child = spawn(process.execPath, ['scripts/autocal_headless.mjs', SCENE, `http://127.0.0.1:${firmwarePort}`,
    '0', String(port), directory, 'false', 'none'], {
    env: { ...process.env, AUTOCAL_REFERENCE_WS: '', HP_SIM5_KEEP_EVENTS_LOG: '0' }, stdio: 'ignore',
  });
  children.push(child);
  const exited = new Promise(resolve => child.once('exit', resolve));
  const request = async (endpoint, body = {}) => {
    const response = await fetch(`http://127.0.0.1:${port}/${endpoint}`, { method: 'POST', body: JSON.stringify(body) });
    const reply = await response.json();
    if (!response.ok) throw new Error(reply.error);
    return reply;
  };
  for (let attempt = 0; attempt < 500; attempt++) {
    const status = await request('status').catch(() => null);
    if (status) {
      return {
        status, request, directory,
        // Stopping flushes its trace (events.jsonl).
        close: async () => { child.kill(); firmware.close(); firmware.closeAllConnections(); await exited; },
      };
    }
    await new Promise(resolve => setTimeout(resolve, 20));
  }
  throw new Error('Headless service did not start');
}

test('every collection path starts on the same servos, the ODrive', async () => {
  expect(COLLECTION_SERVO_SPEEDUP).toBe(1);
  expect(collectionServoSpeedup()).toBe(COLLECTION_SERVO_SPEEDUP);
  expect(collectionServoSpeedup(null)).toBe(COLLECTION_SERVO_SPEEDUP);
  // Browser collections, and the settings collect_sweep_data.mjs sends the headless simulator.
  expect(simulatorMotorSettings(parseBridgeArgs(['--sim'])))
    .toEqual({ closedLoopMotorsEnabled: true, closedLoopServoSpeedup: DEFAULT });
  // The native collector's world.
  const native = await nativeWorkerSettings();
  expect(native.started).toEqual({ closedLoopMotorsEnabled: true, closedLoopServoSpeedup: DEFAULT, physicsSubsteps: 1 });
  // Autocal's headless simulator, before any client settings.
  const headless = await headlessService();
  try {
    expect(headless.status.settings.closedLoopServoSpeedup).toBe(DEFAULT);
  } finally {
    await headless.close();
  }
  const trace = fs.readFileSync(path.join(headless.directory, 'events.jsonl'), 'utf8')
    .trim().split('\n').map(line => JSON.parse(line));
  expect(trace.find(event => event.type === 'service_settings'))
    .toMatchObject({ step: 0, closedLoopMotorsEnabled: false, closedLoopServoSpeedup: DEFAULT });
});

test('the servo option accepts odrive, perfect or a speed-up of at least 1', () => {
  expect(normalizeServoSpeedup('odrive')).toBe(1);
  expect(normalizeServoSpeedup('perfect')).toBe(Infinity);
  expect(normalizeServoSpeedup('31.6')).toBe(31.6);
  for (const bad of ['', 'fast', '0.5', 0, true]) expect(() => normalizeServoSpeedup(bad)).toThrow(RangeError);
  expect(() => parseBridgeArgs(['--servo-speedup', 'fast'])).toThrow(RangeError);
  expect(() => parseBridgeArgs(['--servo-speedup'])).toThrow(RangeError);
});

test('collect_sweep_data.mjs --servo-speedup reaches the simulator settings', () => {
  for (const [option, sent] of [['perfect', 'perfect'], ['odrive', 1], ['10', 10]]) {
    expect(simulatorMotorSettings(parseBridgeArgs(['--sim', '--servo-speedup', option])))
      .toEqual({ closedLoopMotorsEnabled: true, closedLoopServoSpeedup: sent });
  }
  expect(simulatorMotorSettings(parseBridgeArgs(['--sim', '--open-loop-motors', '--servo-speedup', 'perfect'])))
    .toEqual({ closedLoopMotorsEnabled: false, closedLoopServoSpeedup: 'perfect' });
});

test("the headless simulator applies a collector's servo setting, also after a reset", async () => {
  const headless = await headlessService();
  try {
    const applied = await headless.request('payload', { payload: {
      type: 'simulation_settings', closedLoopMotorsEnabled: true, closedLoopServoSpeedup: 'perfect' } });
    expect(applied.result.simulationSettings.closedLoopServoSpeedup).toBe('perfect');
    expect(applied.settings).toMatchObject({ closedLoopMotorsEnabled: true, closedLoopServoSpeedup: 'perfect' });
    await headless.request('payload', { payload: { type: 'reset' } });
    expect((await headless.request('status')).settings.closedLoopServoSpeedup).toBe('perfect');
  } finally {
    await headless.close();
  }
});

test("the native collector's world takes its servo setting from the world configuration", async () => {
  const perfect = await nativeWorkerSettings({ closedLoopServoSpeedup: 'perfect' });
  expect(perfect.started).toMatchObject({ closedLoopMotorsEnabled: true, closedLoopServoSpeedup: 'perfect' });
  const openLoop = await nativeWorkerSettings({ closedLoopMotorsEnabled: false, closedLoopServoSpeedup: 10 });
  expect(openLoop.started).toMatchObject({ closedLoopMotorsEnabled: false, closedLoopServoSpeedup: 10 });
});
