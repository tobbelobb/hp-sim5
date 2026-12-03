import { execFileSync } from 'node:child_process';
import { EventEmitter } from 'node:events';
import { createServer } from 'node:net';
import { mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import path from 'node:path';
import { resolvePresetStreams } from '../../../hp-sim-3d/app/commandPresetResolver.js';
import { RemoteSpoolSystem } from '../../../hp-sim-3d/app/remoteSpoolSystem.js';
import { createWorkerController } from '../../../hp-sim-3d/app/workerController.js';
import { createCommandJobController } from '../../../hp-sim-3d/app/commandJobController.js';
import { createInspectionToolsController } from '../../../hp-sim-3d/app/inspectionToolsController.js';
import { DEFAULT_UPLOAD_PRESET_EXTENSIONS, DEFAULT_UPLOAD_PRESET_MATCHES } from '../../../hp-sim-3d/app/uploadPresetConfig.js';
import { createExternalCommandController } from '../../../hp-sim-3d/app/externalCommandSocket.js';
import { SpoolStateComponent, SpoolTagComponent } from '../../../hp-sim-3d/app/hangprinter_spools.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { MachineTagComponent, World } from '../../../src/js/cable_joints_3d/ecs.js';
import { createKlipperRawBridge } from '../../../integrations/klipper/klipperSimulatorBridge.js';
import { createKlipperTerminalBridge } from '../../../integrations/klipper/klipperTerminalBridge.js';
import { KlipperBucketedMotionCore } from '../../../integrations/klipper/klipperMotionCore.js';
import { STEP_ANGLE_RAD } from '../../../integrations/klipper/klipperFirmwareModel.js';
import { scheduleFirmwareRecording } from '../../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledPrefix, scheduledStepCount } from '../../../integrations/shared/scheduledCommands.js';
import { createResearchControls } from '../../../hp-sim-3d/app/researchControls.js';
import { RrfCanPlayer } from '../../../integrations/rrf/rrfCanPlayer.js';
import { workerSink } from '../../../integrations/shared/firmwarePlayerWorker.js';

jest.mock('../../../integrations/klipper/klipperSimulatorBridge.js', () => ({ createKlipperRawBridge: jest.fn() }));
jest.mock('../../../integrations/klipper/klipperMcuCommandPlayer.js?worker&url', () => '', { virtual: true });
jest.mock('../../../integrations/rrf/rrfCanPlayer.js?worker&url', () => '', { virtual: true });
jest.mock('../../../hp-sim-3d/app/workers/simulationClock.js?worker&url', () => '', { virtual: true });
jest.mock('../../../hp-sim-3d/app/machineCatalog.js', () => ({ buildRepositoryFileUrl: (path) => path }));

const nodeFetch = globalThis.fetch;

afterEach(() => {
  jest.restoreAllMocks();
  globalThis.fetch = nodeFetch;
});

test('machines share a preset stream only when they play the same file and config', () => {
  const streams = resolvePresetStreams('straightMoves', false, [
    { id: 'hp4', sourceKey: 'hp4.usda' },
    { id: 'hp3', sourceKey: 'hp3.usda' },
    { id: 'worn', sourceKey: 'hp4_worn_bearings.usda' },
    { id: 'slide', sourceKey: 'slideprinter.usda' },
    { id: 'uploaded', sourceKey: null },
  ]);
  expect(streams.map(({ path, machineIds }) => [path.split('/').at(-1), machineIds])).toEqual([
    ['draw_squares_bigger_hp4_no_buildup.can', ['hp4', 'worn']],
    ['draw_squares_bigger_hp3_no_buildup.can', ['hp3']],
    ['draw_squares_bigger_slideprinter_no_buildup.can', ['slide', 'uploaded']],
  ]);
  expect(streams[1].rrfConfig).toBe('RRF/run/vsd/sys/config_hp3.g');
});

function setupTwoStreams(machines = {}, { worldDt = 0.002, stateDt = worldDt, onReset, controllerOptions = () => ({}) } = {}) {
  const world = new World();
  world.setResource('dt', worldDt);
  const steppers = {};
  for (const machineId of ['m1', 'm2']) {
    const spool = world.createEntity();
    world.addComponent(spool, new SpoolTagComponent());
    world.addComponent(spool, new SpoolStateComponent('A'));
    world.addComponent(spool, new MachineTagComponent(machineId));
    steppers[machineId] = new StepperMotorComponent();
    world.addComponent(spool, steppers[machineId]);
  }
  const remote = new RemoteSpoolSystem();
  world.registerSystem(remote);
  const onWorkerDrained = jest.fn();
  jest.spyOn(console, 'log').mockImplementation(() => {});
  let commands;
  const createdWorkers = [];
  const state = { currentTimeScale: 1, jobSequenceCounter: 0, printActive: true, simDtSec: stateDt };
  const workers = createWorkerController({
    state,
    getDtSec: () => world.getResource('dt') ?? state.simDtSec,
    getRemoteSystem: () => remote,
    onWorkerDrained,
    onWorkerError: () => commands.handleWorkerError(),
    WorkerCtor: class {
      messages = [];
      constructor() { createdWorkers.push(this); }
      postMessage(message) { this.messages.push(message); }
      terminate() { this.terminated = true; }
      receive(data) { this.onmessage({ data }); }
    },
  });
  const gameControls = onReset ? { reset: onReset } : null;
  commands = createCommandJobController({
    world,
    state,
    dom: {},
    machines,
    workers,
    runtime: {
      resume() {},
      reset: (opts) => onReset?.(opts),
      setTimeScale() {},
      isStageReady: () => true,
      getGameControls: () => gameControls,
    },
    ...controllerOptions({ state, world }),
  });
  const [w1, w2] = workers.ensureRrfWorkers(2);
  workers.resetRemoteQueue([{ worker: w1, machineIds: ['m1'] }, { worker: w2, machineIds: ['m2'] }]);
  const step = () => {
    if (!remote.readyForStep(world)) return false;
    remote.update(world);
    remote.afterPhysicsStep();
    return true;
  };
  const angles = () => [steppers.m1.commandedAngle, steppers.m2.commandedAngle];
  return { world, remote, workers, commands, state, onWorkerDrained, w1, w2, step, angles, steppers, createdWorkers };
}

test('each stream drives only its own machines and the job ends when all have drained', () => {
  const { onWorkerDrained, w1, w2, step, angles } = setupTwoStreams();
  w1.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
  w2.receive({ action: 'gcode', command: { type: 'Move', A: 2 } });
  expect(step()).toBe(true);
  expect(angles()).toEqual([1, 2]);

  w1.receive({ type: 'done' });
  expect(step()).toBe(false);
  expect(onWorkerDrained).not.toHaveBeenCalled();
  w2.receive({ type: 'done' });
  expect(step()).toBe(true);
  expect(onWorkerDrained).toHaveBeenCalledTimes(1);
});

test('streams stay step-locked across skewed startup, idle gaps and unequal lengths', () => {
  const run = (skewed) => {
    const { w1, w2, step, angles, onWorkerDrained } = setupTwoStreams();
    const s1 = [
      { action: 'gcode', command: { type: 'Move', A: 1 } },
      { action: 'idle', steps: 2 },
      { action: 'gcode', command: { type: 'Move', A: 4 } },
      { type: 'done' },
    ];
    const s2 = [
      ...Array.from({ length: 6 }, (_, i) => ({ action: 'gcode', command: { type: 'Move', A: (i + 1) * 10 } })),
      { type: 'done' },
    ];
    const log = [];
    const runAvailable = () => {
      while (!onWorkerDrained.mock.calls.length && step()) log.push(angles());
    };
    if (!skewed) {
      s1.forEach((m) => w1.receive(m));
      s2.forEach((m) => w2.receive(m));
      runAvailable();
    } else {
      s2.slice(0, 2).forEach((m) => w2.receive(m));
      expect(step()).toBe(false);
      expect(angles()).toEqual([0, 0]);
      s1.slice(0, 3).forEach((m) => w1.receive(m));
      runAvailable();
      expect(log).toHaveLength(2);
      s2.slice(2).forEach((m) => w2.receive(m));
      runAvailable();
      expect(log).toHaveLength(4);
      expect(onWorkerDrained).not.toHaveBeenCalled();
      w1.receive({ type: 'done' });
      runAvailable();
    }
    expect(onWorkerDrained).toHaveBeenCalledTimes(1);
    return log;
  };

  const eager = run(false);
  const skewed = run(true);
  expect(skewed).toEqual(eager);
  expect(eager).toEqual([[1, 10], [1, 20], [1, 30], [4, 40], [4, 50], [4, 60]]);
});

test('Frame executes ordered controls before a single physics step', () => {
  const { w1, w2, step, steppers } = setupTwoStreams();
  w1.receive({
    action: 'gcode',
    command: {
      type: 'Frame',
      commands: [
        { type: 'SetTorqueMode', axis: 'A', torqueNm: 0.05 },
        { type: 'Move', A: 10 },
      ],
    },
  });
  w2.receive({
    action: 'gcode',
    command: {
      type: 'Frame',
      commands: [
        { type: 'Add to reference', A: 100 },
        { type: 'Move', A: 102 },
      ],
    },
  });
  expect(step()).toBe(true);
  expect(steppers.m1.torqueMode).toBe(true);
  expect(steppers.m1.commandedAngle).toBe(0);
  expect(steppers.m2.deltaAngle).toBe(100);
  expect(steppers.m2.commandedAngle).toBe(102);
});

test('Idle coalescing bounds memory and waiting streams still pause fast producers and resume them', () => {
  const { remote, w1, w2, step } = setupTwoStreams();
  const [s1] = remote.streams;
  for (let i = 0; i < 1000; i += 1) {
    w1.receive({ action: 'idle', steps: 100 });
  }
  expect(s1.commands).toHaveLength(1);
  expect(s1.getQueueLength()).toBe(100000);
  expect(step()).toBe(false);
  expect(w1.messages.some((m) => m.type === 'pause')).toBe(true);
  expect(w2.messages.some((m) => m.type === 'set_fast_mode' && m.enable === true)).toBe(true);
  expect(s1.history).toHaveLength(0);

  // Draining stream 1 below lowWaterMark resumes it.
  s1.commands = [{ type: 'Idle', steps: 10 }];
  w2.receive({ action: 'idle', steps: 10 });
  expect(step()).toBe(true);
  expect(w1.messages.some((m) => m.type === 'resume')).toBe(true);
});

test('replacing a paused or fast-mode worker sends the replacement the pacing state required by its own queue', () => {
  const { world, remote, w1 } = setupTwoStreams();
  const [s1] = remote.streams;

  // Put s1 into paused + fast-mode-changed state on w1.
  w1.receive({ action: 'idle', steps: 500 });
  s1.syncWorkers(world);
  expect(s1.wasPaused).toBe(true);

  // Replacement worker on the same over-high-water queue must receive 'pause' too.
  const replacementFull = { messages: [], postMessage(m) { this.messages.push(m); } };
  s1.worker = replacementFull;
  s1.syncWorkers(world);
  expect(replacementFull.messages).toContainEqual({ type: 'pause' });

  // Replacement worker on an empty queue must receive 'set_fast_mode: true', not inherit fastModeActive/wasPaused.
  s1.clearCommandQueue();
  const replacementEmpty = { messages: [], postMessage(m) { this.messages.push(m); } };
  s1.worker = replacementEmpty;
  s1.syncWorkers(world);
  expect(replacementEmpty.messages).toContainEqual({ type: 'set_fast_mode', enable: true });
  expect(replacementEmpty.messages.some((m) => m.type === 'pause')).toBe(false);
});

test('a failed worker fails the whole job and restores one stream for all machines', () => {
  jest.spyOn(console, 'error').mockImplementation(() => {});
  const { remote, state, onWorkerDrained, w1, w2, step } = setupTwoStreams();
  w1.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
  w2.receive({ action: 'gcode', command: { type: 'Move', A: 2 } });
  w1.receive({ type: 'error', message: 'bad file' });
  expect(state.printActive).toBe(false);
  expect(w2.terminated).toBe(true);
  expect(remote.streams).toHaveLength(1);
  expect(remote.machineIds).toBeNull();
  expect(remote.getQueueLength()).toBe(0);
  w2.receive({ type: 'done' });
  expect(step()).toBe(true);
  expect(onWorkerDrained).not.toHaveBeenCalled();
});

test('external live traffic cannot fill or replace a waiting single-stream or split file job, while live sessions step freely', async () => {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  const fakeBridge = { postMessage: jest.fn(), terminate: jest.fn() };
  createKlipperRawBridge.mockReturnValue(fakeBridge);

  // 1. Split-stream preset drops external commands and refuses Klipper API bridge; dropped commands are not replayed.
  const { world, remote, workers, commands, step, angles } = setupTwoStreams();
  const socket = createExternalCommandController({ world, commands, logger: { info() {}, log() {}, warn() {} } });
  socket.handlePayload({ type: 'command', command: { type: 'Move', A: 1 } });
  expect(commands.ensureExternalKlipperApiBridge()).toBeNull();
  workers.resetRemoteQueue();
  expect(remote.getQueueLength()).toBe(0);

  // 2. Single-stream file upload waiting on step 0 also blocks pushExternalCommands and ensureExternalKlipperApiBridge.
  await commands.queueCommandFile({ name: 'upload.txt' });
  const fileWorker = remote.worker;
  expect(commands.pushExternalCommands([{ type: 'Move', A: 99 }])).toBe('rejected');
  expect(commands.ensureExternalKlipperApiBridge()).toBeNull();
  expect(remote.worker).toBe(fileWorker);
  expect(remote.getQueueLength()).toBe(0);
  expect(step()).toBe(false);
  expect(angles()).toEqual([0, 0]);

  // Once the file job drains, live traffic works and steps freely with empty queues.
  fileWorker.receive({ type: 'done' });
  expect(remote.isDrained()).toBe(true);
  expect(commands.ensureExternalKlipperApiBridge()).toBe(fakeBridge);
  expect(step()).toBe(true);
  expect(commands.pushExternalCommands([{ type: 'Move', A: 7 }])).toBe('accepted');
  expect(step()).toBe(true);
  expect(angles()).toEqual([7, 7]);
});

test('file uploads and presets send the world dt after reset, even when state.simDtSec differs', async () => {
  jest.spyOn(console, 'info').mockImplementation(() => {});
  global.fetch = jest.fn(async (path) => ({ ok: true, text: async () => readFileSync(path, 'utf8') }));
  try {
    let worldRef;
    const h = setupTwoStreams(
      {
        getMachines: () => [{ id: 'm1', sourceKey: 'hp4.usda' }],
        getActiveSourceKeys: () => ['hp4.usda'],
      },
      {
        worldDt: 0.002,
        stateDt: 0.002,
        onReset: () => {
          // Simulate scene rebuild after removing an earlier 500 Hz machine: world dt becomes 250 Hz (0.004s).
          worldRef.setResource('dt', 0.004);
        },
      },
    );
    worldRef = h.world;
    h.state.printActive = false;

    await h.commands.queueCommandFile({ name: 'test.can' });
    const uploadDtMsgs = h.remote.worker.messages.filter((m) => m.type === 'set_dt');
    expect(uploadDtMsgs.at(-1)).toEqual({ type: 'set_dt', dt: 0.004 });

    h.state.printActive = false;
    await h.commands.runPreset('straightMoves');
    const presetDtMsgs = h.remote.worker.messages.filter((m) => m.type === 'set_dt');
    expect(presetDtMsgs.at(-1)).toEqual({ type: 'set_dt', dt: 0.004 });
  } finally {
    delete global.fetch;
  }
});

test('a preset whose firmware config cannot be loaded stops before playing', async () => {
  jest.spyOn(console, 'error').mockImplementation(() => {});
  jest.spyOn(console, 'info').mockImplementation(() => {});
  global.fetch = jest.fn(async (path) => (path.includes('hp3')
    ? { ok: false, status: 404 }
    : { ok: true, text: async () => readFileSync(path, 'utf8') }));
  try {
    const { remote, commands, state, w2 } = setupTwoStreams({
      getMachines: () => [{ id: 'm1', sourceKey: 'hp4.usda' }, { id: 'm2', sourceKey: 'hp3.usda' }],
    });
    await commands.runPreset('straightMoves');
    expect(state.printActive).toBe(false);
    expect(remote.streams).toHaveLength(1);
    expect(w2.messages.map((message) => message.type)).not.toContain('filename_fetch');
  } finally {
    delete global.fetch;
  }
});

test('exported headless commands feed RemoteSpoolSystem the same per-step inputs as browser worker messages, including idle gaps and Frames', async () => {
  // A position-mode control row joins move 1 in one Frame; then a 6-step gap, move 2 and a 3-step hold.
  const csv = [
    'T,40.0,0.0',
    '0,40,0,3000,0,0,10,0,0',
    '1,40,12000,3000,0,0,10,0,0',
    '2,40,15000,4500,0,0,0,0,0',
  ].join('\n');
  const dir = mkdtempSync(path.join(tmpdir(), 'headless-commands-'));
  try {
    writeFileSync(path.join(dir, 'gap.csv'), csv);
    execFileSync(process.execPath, ['scripts/headless_commands.mjs', path.join(dir, 'gap.csv'), path.join(dir, 'out.json'), '0.002'],
      { stdio: 'pipe' });
    const nativeCommands = JSON.parse(readFileSync(path.join(dir, 'out.json'), 'utf8'));

    // The browser worker protocol, as the RRF worker posts it.
    const browserMessages = [];
    const player = new RrfCanPlayer({ sink: workerSink({ postMessage: (message) => browserMessages.push(structuredClone(message)) }) });
    player.setDt(0.002);
    player.pacer.setAsapMode(true);
    await player.run(new Blob([csv]).stream(), 'rrf-can');

    // Stream 1 takes the browser worker protocol; stream 2 takes the native JSON as profile_headless does.
    const { remote, w1, w2, step, steppers, onWorkerDrained } = setupTwoStreams();
    browserMessages.forEach((message) => w1.receive(message));
    nativeCommands.forEach((command) => remote.streams[1].addCommand(command));
    w2.receive({ type: 'done' });
    const timeline = [];
    while (!onWorkerDrained.mock.calls.length && step()) {
      timeline.push(['m1', 'm2'].map((id) => steppers[id].commandedAngle));
    }
    expect(nativeCommands.some((command) => command.type === 'Frame')).toBe(true);
    expect(nativeCommands.some((command) => command.type === 'Idle')).toBe(true);
    expect(timeline).toHaveLength(13);
    for (const [browser, native] of timeline) {
      expect(native).toBe(browser);
    }
    expect(timeline[2][0]).toBe(timeline[7][0]);
    expect(timeline[8][0]).toBeGreaterThan(timeline[7][0]);

    // Benchmarks schedule through the same contract and cut prefixes by physics steps.
    expect(await scheduleFirmwareRecording(new Blob([csv]).stream(), 'rrf-can', { dt: 0.002 })).toEqual(nativeCommands);
    const prefix = await scheduleFirmwareRecording(new Blob([csv]).stream(), 'rrf-can', { dt: 0.002, maxSteps: 5 });
    expect(prefix).toEqual(scheduledPrefix(nativeCommands, 5));
    expect(scheduledStepCount(prefix)).toBe(5);
    expect(prefix.at(-1)).toEqual({ type: 'Idle', steps: 3 });

    // Concurrent decodes write to their own sinks.
    const decodes = await Promise.all([1, 2, 3].map(() => scheduleFirmwareRecording(new Blob([csv]).stream(), 'rrf-can', { dt: 0.002 })));
    decodes.forEach((decoded) => expect(decoded).toEqual(nativeCommands));
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
});

class BridgeSocket extends EventTarget {
  static OPEN = 1;
  readyState = 0;
  sent = [];
  constructor(url) { super(); this.url = url; BridgeSocket.last = this; }
  // Records replies without the page's greeting and receiver id (see motionSessionProtocol.test.js).
  send(value) {
    const { receiver, ...payload } = JSON.parse(value);
    if (payload.type !== 'hello') this.sent.push(payload);
  }
  close() { this.readyState = 3; this.dispatchEvent(new Event('close')); }
  open() { this.readyState = 1; this.dispatchEvent(new Event('open')); }
}

test('a bridge that reconnects during file playback may not take over the world, never resumes the job, and keeps its own origin after a reset', async () => {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  jest.useFakeTimers();
  try {
    const { world, remote, workers, commands, step, steppers } = setupTwoStreams();
    workers.resetRemoteQueue();
    const resume = jest.fn();
    const socket = createExternalCommandController({ world, commands, url: 'ws://bridge', WebSocketCtor: BridgeSocket,
      runtime: { resume }, logger: { info() {}, log() {}, warn() {} } });
    const target = () => steppers.m1.commandedAngle - steppers.m1.deltaAngle;
    const drain = () => { while (remote.getQueueLength() > 0 && step()); };

    // An earlier bridge session moves the motor away from its sender's zero.
    socket.connect();
    BridgeSocket.last.open();
    socket.handlePayload({ type: 'command', command: { type: 'Move', A: 50 }, session: 'a:1' });
    drain();
    expect(target()).toBe(50);
    expect(resume).toHaveBeenCalledTimes(1);

    await commands.queueCommandFile({ name: 'upload.txt' });
    const fileWorker = remote.worker;
    BridgeSocket.last.close();
    jest.runOnlyPendingTimers();
    BridgeSocket.last.open();
    // A new collector connects while the file job plays; a claimed world needs a reset.
    socket.handlePayload({ type: 'command', command: { type: 'Move', A: 3 }, session: 'b:1' });
    expect(BridgeSocket.last.sent).toContainEqual({ type: 'motion_session_invalidated', reason: 'session_not_established', session: 'b:1' });
    expect(resume).toHaveBeenCalledTimes(1);

    fileWorker.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
    fileWorker.receive({ type: 'done' });
    drain();
    expect(remote.isDrained()).toBe(true);
    const afterFile = target();

    // Its refused session stays refused once the file job ends.
    socket.handlePayload({ type: 'command', command: { type: 'Move', A: 9 }, session: 'b:1' });
    drain();
    expect(target()).toBe(afterFile);

    // After a reset the bridge counts from its own zero: no jump to an older origin.
    socket.handlePayload({ type: 'reset', session: 'b:2' });
    expect(BridgeSocket.last.sent.at(-1)).toMatchObject({ type: 'reset_ack', session: 'b:2' });
    socket.handlePayload({ type: 'command', command: { type: 'Move', A: 0 }, session: 'b:2' });
    drain();
    expect(target()).toBe(afterFile);
    socket.handlePayload({ type: 'command', command: { type: 'Move', A: 2 }, session: 'b:2' });
    drain();
    expect(target()).toBe(afterFile + 2);
    expect(resume).toHaveBeenCalledTimes(3);
  } finally {
    jest.useRealTimers();
  }
});

const quietLogger = { info() {}, log() {}, warn() {} };

function connectBridge(world, commands) {
  const socket = createExternalCommandController({ world, commands, url: 'ws://bridge', WebSocketCtor: BridgeSocket, logger: quietLogger });
  socket.connect();
  BridgeSocket.last.open();
  return socket;
}

test('a Klipper API session refused during a file job stays refused through its end, and the sender is told once', async () => {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  const fakeBridge = { postMessage: jest.fn(), terminate: jest.fn() };
  createKlipperRawBridge.mockReturnValue(fakeBridge);
  const { world, remote, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, commands);
  const apiMessages = () => fakeBridge.postMessage.mock.calls.map(([message]) => message.type).filter((type) => type.startsWith('api_'));
  const rejections = () => BridgeSocket.last.sent.filter((message) => ['commands_rejected', 'motion_session_invalidated'].includes(message.type));
  const batch = { name: 'stepper_a', data: [[1, 1, 0]] };

  await commands.queueCommandFile({ name: 'upload.txt' });
  const fileWorker = remote.worker;
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session: 'k7:1' });
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 'k7:1' });
  fileWorker.receive({ type: 'done' });
  expect(remote.hasActiveFileJob()).toBe(false);
  // Ownership is free again, but the rest of the refused session must not run as a suffix.
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 'k7:1' });
  socket.handlePayload({ type: 'klipper_api_session_end', session: 'k7:1' });
  expect(apiMessages()).toEqual([]);
  expect(rejections()).toEqual([{ type: 'commands_rejected', reason: 'file_job_owns_playback', session: 'k7:1', kind: 'klipper_api_session' }]);

  // A batch whose session start never arrived is refused too. Each new sender resets first.
  socket.handlePayload({ type: 'reset', session: 'k8:1' });
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 'k8:1' });
  socket.handlePayload({ type: 'klipper_api_session_end', session: 'k8:1' });
  expect(rejections().at(-1)).toMatchObject({ reason: 'klipper_api_session_not_started', session: 'k8:1' });
  expect(apiMessages()).toEqual([]);

  socket.handlePayload({ type: 'reset', session: 'k9:1' });
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session: 'k9:1' });
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 'k9:1' });
  socket.handlePayload({ type: 'klipper_api_session_end', session: 'k9:1' });
  expect(apiMessages()).toEqual(['api_motion_start', 'api_motion_batch', 'api_motion_finish']);
  expect(rejections()).toHaveLength(2);

  // A file job that starts and drains between two batches of an accepted session ends that session.
  fakeBridge.postMessage.mockClear();
  socket.handlePayload({ type: 'reset', session: 'k10:1' });
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session: 'k10:1' });
  await commands.queueCommandFile({ name: 'upload.txt' });
  remote.worker.receive({ type: 'done' });
  expect(remote.hasActiveFileJob()).toBe(false);
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 'k10:1' });
  socket.handlePayload({ type: 'klipper_api_session_end', session: 'k10:1' });
  expect(apiMessages()).toEqual(['api_motion_start']);
  expect(rejections().at(-1)).toEqual({ type: 'motion_session_invalidated', reason: 'world_or_ownership_changed', session: 'k10:1' });
  expect(rejections()).toHaveLength(3);
});

test('an accepted Klipper API session is bound to the worker that started it, and never continues on a replacement', async () => {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  jest.spyOn(console, 'error').mockImplementation(() => {});
  const first = { postMessage: jest.fn(), terminate: jest.fn() };
  const replacement = { postMessage: jest.fn(), terminate: jest.fn() };
  createKlipperRawBridge.mockReturnValueOnce(first).mockReturnValue(replacement);
  const { world, remote, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, commands);
  const batch = { name: 'stepper_a', data: [[1, 1, 0]] };
  const types = (worker) => worker.postMessage.mock.calls.map(([message]) => message.type).filter((type) => type.startsWith('api_'));

  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session: 's:1' });
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 's:1' });
  // The playing worker fails; ownership is free again, with no file job involved.
  createKlipperRawBridge.mock.calls.at(-1)[1].onWorkerError('worker crashed');
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 's:1' });
  socket.handlePayload({ type: 'klipper_api_session_end', session: 's:1' });
  expect(types(first)).toEqual(['api_motion_start', 'api_motion_batch']);
  expect(types(replacement)).toEqual([]);
  expect(BridgeSocket.last.sent.filter((message) => message.type !== 'encoder_response')).toEqual([
    { type: 'motion_session_invalidated', reason: 'world_or_ownership_changed', session: 's:1' },
  ]);

  // Handing playback to another worker without any reset invalidates the session too.
  socket.handlePayload({ type: 'reset', session: 's:2' });
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session: 's:2' });
  expect(types(replacement)).toEqual(['api_motion_start']);
  remote.worker = first;
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch, session: 's:2' });
  expect(types(replacement)).toEqual(['api_motion_start']);
  expect(types(first)).toEqual(['api_motion_start', 'api_motion_batch']);
  expect(BridgeSocket.last.sent.at(-1)).toEqual({ type: 'motion_session_invalidated', reason: 'world_or_ownership_changed', session: 's:2' });
});

test('a session invalidated by a world change it did not request moves and observes nothing until an acknowledged reset', async () => {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  const { world, remote, workers, commands, step, steppers } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, { ...commands, handleUserReset: () => workers.stopAndClearWorkers() });
  const target = () => steppers.m1.commandedAngle - steppers.m1.deltaAngle;
  let session = 's:1';
  const move = (A) => {
    socket.handlePayload({ type: 'command', command: { type: 'Move', A }, session });
    while (remote.getQueueLength() > 0 && step());
  };
  const clock = () => {
    socket.handlePayload({ type: 'encoder_request', requestId: 1, axes: [], session });
    return BridgeSocket.last.sent.at(-1);
  };
  const notices = () => BridgeSocket.last.sent.filter((message) => message.type !== 'encoder_response');

  move(50);
  move(52);
  expect(target()).toBe(52);
  expect(clock().sessionError).toBeUndefined();
  await commands.queueCommandFile({ name: 'upload.txt' });
  const fileWorker = remote.worker;
  fileWorker.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
  move(53);
  fileWorker.receive({ type: 'done' });
  while (remote.getQueueLength() > 0 && step());
  const afterFile = target();
  // The file job took ownership: the session is invalidated, told once, and moves no more.
  expect(notices()).toEqual([{ type: 'motion_session_invalidated', reason: 'world_or_ownership_changed', session: 's:1' }]);
  move(54);
  expect(target()).toBe(afterFile);
  expect(clock()).toMatchObject({ session: 's:1', sessionError: 'world_or_ownership_changed' });
  // Settings cannot revive it.
  socket.handlePayload({ type: 'simulation_settings', session });
  move(55);
  expect(target()).toBe(afterFile);

  // A reset the simulator applies starts the next session, from a new origin.
  session = 's:2';
  socket.handlePayload({ type: 'reset', session });
  expect(notices().at(-1)).toEqual({ type: 'reset_ack', session: 's:2', generation: 0 });
  expect(clock().sessionError).toBeUndefined();
  move(3);
  expect(target()).toBe(afterFile + 3);
  move(4);
  expect(target()).toBe(afterFile + 4);
  // The earlier session cannot act in the new one.
  socket.handlePayload({ type: 'command', command: { type: 'Move', A: 99 }, session: 's:1' });
  expect(notices().at(-1)).toEqual({ type: 'motion_session_invalidated', reason: 'session_superseded', session: 's:1' });
  expect(remote.getQueueLength()).toBe(0);

  // Settings that change nothing do not excuse an earlier, unrequested ownership change.
  workers.resetRemoteQueue();
  expect(clock()).toMatchObject({ sessionError: 'world_or_ownership_changed' });
  socket.handlePayload({ type: 'simulation_settings', session });
  move(90);
  expect(target()).toBe(afterFile + 4);
  expect(notices().at(-1)).toEqual({ type: 'motion_session_invalidated', reason: 'world_or_ownership_changed', session: 's:2' });
});

test('Klipper streams separated by a normal tail drain keep their session; a swap before the tail drains ends it', async () => {
  jest.spyOn(console, 'log').mockImplementation(() => {});
  const bridges = [];
  createKlipperRawBridge.mockImplementation(() => {
    const bridge = { postMessage: jest.fn(), terminate: jest.fn() };
    bridges.push(bridge);
    return bridge;
  });
  const { world, remote, workers, commands, step } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, commands);
  const session = 'k:1';
  const stream = (A) => {
    socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
    socket.handlePayload({ type: 'klipper_api_stepper_batch', batch: { name: 'stepper_a', data: [] }, session });
    socket.handlePayload({ type: 'klipper_api_session_end', session });
    // The bridge worker plays its tail, then reports done, as in production.
    const [emit, { onDone }] = createKlipperRawBridge.mock.calls.at(-1);
    emit({ type: 'Move', A });
    onDone();
  };
  const clock = () => {
    socket.handlePayload({ type: 'encoder_request', requestId: 1, axes: [], session });
    return BridgeSocket.last.sent.at(-1);
  };

  stream(1);
  while (remote.getQueueLength() > 0 && step());
  commands.finishJob();
  expect(clock().sessionError).toBeUndefined();
  stream(2);
  expect(bridges).toHaveLength(2);
  expect(bridges[1].postMessage.mock.calls.map(([message]) => message.type).filter((type) => type.startsWith('api_')))
    .toEqual(['api_motion_start', 'api_motion_batch', 'api_motion_finish']);
  expect(clock().sessionError).toBeUndefined();

  // Another worker takes over before the tail has drained.
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
  socket.handlePayload({ type: 'klipper_api_session_end', session });
  remote.worker = { postMessage() {} };
  expect(clock().sessionError).toBe('world_or_ownership_changed');
});

test('a Klipper stream that starts while the previous one still plays its tail waits for it', async () => {
  jest.spyOn(console, 'log').mockImplementation(() => {});
  const bridges = [];
  createKlipperRawBridge.mockImplementation(() => {
    const bridge = { postMessage: jest.fn(), terminate: jest.fn() };
    bridges.push(bridge);
    return bridge;
  });
  const { world, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, commands);
  const types = (bridge) => bridge.postMessage.mock.calls.map(([message]) => message.type).filter((type) => type.startsWith('api_'));
  const session = 'q:1';
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
  socket.handlePayload({ type: 'klipper_api_session_end', session });
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
  socket.handlePayload({ type: 'klipper_api_stepper_batch', batch: { name: 'stepper_a', data: [] }, session });
  // Reads, pacing and resets stay answerable while the stream waits.
  const read = await socket.handlePayload({ type: 'encoder_request', requestId: 1, axes: [], session });
  expect(read).toEqual([expect.objectContaining({ type: 'encoder_response' })]);
  expect(read[0].sessionError).toBeUndefined();
  await new Promise((resolve) => setTimeout(resolve, 0));
  expect(bridges).toHaveLength(1);
  expect(types(bridges[0])).toEqual(['api_motion_start', 'api_motion_finish']);
  // The first worker plays its tail and reports done; only then does the next stream start, in order.
  createKlipperRawBridge.mock.calls.at(-1)[1].onDone();
  await new Promise((resolve) => setTimeout(resolve, 0));
  expect(types(bridges[1])).toEqual(['api_motion_start', 'api_motion_batch']);

  // A third stream queued behind the second waits for the second's worker in turn.
  socket.handlePayload({ type: 'klipper_api_session_end', session });
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
  socket.handlePayload({ type: 'klipper_api_session_end', session });
  socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
  await new Promise((resolve) => setTimeout(resolve, 0));
  expect(bridges).toHaveLength(2);
  createKlipperRawBridge.mock.calls.at(-1)[1].onDone();
  await new Promise((resolve) => setTimeout(resolve, 0));
  expect(bridges).toHaveLength(3);
  expect(types(bridges[2])).toEqual(['api_motion_start', 'api_motion_finish']);
  createKlipperRawBridge.mock.calls.at(-1)[1].onDone();
  await new Promise((resolve) => setTimeout(resolve, 0));
  expect(types(bridges[3])).toEqual(['api_motion_start']);
});

test('a socket payload with a null session is not anonymous', async () => {
  const { world, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  connectBridge(world, commands);
  BridgeSocket.last.dispatchEvent(new MessageEvent('message', { data: JSON.stringify({ type: 'command', command: { type: 'Move', A: 1 }, session: null }) }));
  await new Promise((resolve) => setTimeout(resolve, 0));
  expect(BridgeSocket.last.sent.at(-1)).toEqual({ type: 'motion_session_invalidated', reason: 'session_required', session: '' });
});

test('a machine load that ends on another remote system does not continue the session', async () => {
  const { world, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  let finishLoad;
  let remote = commands.getRemoteSystem();
  const machines = {
    getMachines: () => [],
    removeAllMachines: async () => {},
    addCatalogMachine: () => new Promise((resolve) => { finishLoad = resolve; }),
  };
  const controller = createExternalCommandController({ world, commands: { ...commands, getRemoteSystem: () => remote }, machines, logger: quietLogger });
  const settings = controller.handlePayload({ type: 'simulation_settings', machineType: 'hangprinter_4', session: 'n:1' });
  await new Promise((resolve) => setTimeout(resolve, 0));
  remote = new RemoteSpoolSystem();
  finishLoad(true);
  expect(await settings).toEqual([expect.objectContaining({ type: 'motion_session_invalidated', reason: 'world_or_ownership_changed' })]);
});

test('a sender starts later sessions only through resets, which are answered once each', async () => {
  const { world, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  const handleUserReset = jest.fn(() => true);
  const socket = connectBridge(world, { ...commands, handleUserReset });
  const clock = (session) => {
    socket.handlePayload({ type: 'encoder_request', requestId: 1, axes: [], session });
    return BridgeSocket.last.sent.at(-1).sessionError;
  };
  expect(clock('s:1')).toBeUndefined();
  // No session after the first starts implicitly, nor one without an id.
  expect(clock('s:2')).toBe('session_not_established');
  expect(clock('')).toBe('session_required');

  const replies = await socket.handlePayload({ type: 'reset', session: 's:2' });
  expect(replies).toEqual([expect.objectContaining({ type: 'reset_ack', session: 's:2' })]);
  // A repeated reset is acknowledged again without resetting the world again.
  expect(await socket.handlePayload({ type: 'reset', session: 's:2' })).toEqual([expect.objectContaining({ type: 'reset_ack' })]);
  expect(handleUserReset).toHaveBeenCalledTimes(1);
  expect(clock('s:2')).toBeUndefined();
  // A reset proposing an earlier session, seen or not, neither resets nor ends the current one.
  expect(await socket.handlePayload({ type: 'reset', session: 's:4' })).toEqual([expect.objectContaining({ type: 'reset_ack' })]);
  expect(await socket.handlePayload({ type: 'reset', session: 's:3' }))
    .toEqual([expect.objectContaining({ type: 'reset_rejected', reason: 'session_superseded', session: 's:3' })]);
  expect(handleUserReset).toHaveBeenCalledTimes(2);
  expect(await socket.handlePayload({ type: 'reset', session: 's:1' }))
    .toEqual([expect.objectContaining({ type: 'reset_rejected', reason: 'session_superseded', session: 's:1' })]);
  expect(handleUserReset).toHaveBeenCalledTimes(2);
  expect(clock('s:4')).toBeUndefined();

  // A simulator that cannot reset says so instead of acknowledging.
  const { reset, ...noReset } = { ...commands, reset: null };
  delete noReset.handleUserReset;
  const unsupported = createExternalCommandController({ world, commands: noReset, logger: quietLogger });
  expect(await unsupported.handlePayload({ type: 'reset', session: 'r:2' }))
    .toEqual([expect.objectContaining({ type: 'reset_rejected', reason: 'reset_unsupported' })]);
});

test('a machine load that something else takes over does not continue the session', async () => {
  const { world, remote, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  let finishLoad;
  const machines = {
    getMachines: () => [],
    removeAllMachines: async () => {},
    addCatalogMachine: () => new Promise((resolve) => { finishLoad = resolve; }),
  };
  const controller = createExternalCommandController({ world, commands, machines, logger: quietLogger });
  const settings = controller.handlePayload({ type: 'simulation_settings', machineType: 'hangprinter_4', session: 'm:1' });
  const read = controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [], session: 'm:1' });
  await new Promise((resolve) => setTimeout(resolve, 0));
  // A file job claims the world while the load is in flight.
  await commands.queueCommandFile({ name: 'upload.txt' });
  finishLoad(true);
  expect(await settings).toEqual([
    expect.objectContaining({ type: 'motion_session_invalidated', reason: 'world_or_ownership_changed', session: 'm:1' }),
  ]);
  expect(await read).toEqual([
    expect.objectContaining({ type: 'encoder_response', requestId: 1, sessionError: 'world_or_ownership_changed' }),
  ]);
  expect(remote.worker).not.toBeNull();
});

test('a reset still queued behind a world transition when its sender stopped waiting is refused', async () => {
  const { world, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  let finishLoad;
  const machines = {
    getMachines: () => [],
    removeAllMachines: async () => {},
    addCatalogMachine: () => new Promise((resolve) => { finishLoad = resolve; }),
  };
  const handleUserReset = jest.fn(() => true);
  const controller = createExternalCommandController({ world, commands: { ...commands, handleUserReset }, machines, logger: quietLogger });
  void controller.handlePayload({ type: 'simulation_settings', machineType: 'hangprinter_4', session: 'e:1' });
  const reset = controller.handlePayload({ type: 'reset', session: 'e:2', expiresInMs: 5 });
  await new Promise((resolve) => setTimeout(resolve, 20));
  finishLoad(true);
  expect(await reset).toEqual([expect.objectContaining({ type: 'reset_rejected', reason: 'reset_expired', session: 'e:2' })]);
  expect(handleUserReset).not.toHaveBeenCalled();
});

test('a batch of any length is admitted as one batch', async () => {
  const { world, remote, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  const controller = createExternalCommandController({ world, commands, runtime: { resume() {} }, logger: quietLogger });
  const replies = await controller.handlePayload({ commands: Array.from({ length: 140000 }, () => ({ type: 'Idle', steps: 1 })) });
  expect(replies).toEqual([]);
  expect(remote.getQueueLength()).toBe(140000);
});

test('a reset the simulator refuses keeps the session failed and tells the sender', () => {
  const { world, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, { ...commands, handleUserReset: () => false });
  socket.handlePayload({ type: 'reset', session: 's:2' });
  expect(BridgeSocket.last.sent.at(-1)).toEqual({ type: 'reset_rejected', reason: 'finish_asap_active', session: 's:2' });
  socket.handlePayload({ type: 'encoder_request', requestId: 1, axes: [], session: 's:2' });
  expect(BridgeSocket.last.sent.at(-1)).toMatchObject({ sessionError: 'reset_refused' });
});

test('replaying a frozen schedule in independent worlds gives identical per-step inputs and leaves it unchanged', () => {
  const deepFreeze = (value) => {
    Object.values(value).forEach((child) => child && typeof child === 'object' && deepFreeze(child));
    return Object.freeze(value);
  };
  const schedule = deepFreeze([
    { type: 'Move', A: 1 },
    { type: 'Idle', steps: 6 },
    { type: 'Frame', commands: [{ type: 'Move', A: 2 }] },
    { type: 'Idle', steps: 3 },
  ]);
  const original = structuredClone(schedule);
  const replay = (load) => {
    const { remote, step, steppers } = setupTwoStreams();
    remote.setStreams();
    load(remote);
    const inputs = [];
    while (remote.getQueueLength() > 0 && step()) inputs.push(steppers.m1.commandedAngle);
    return inputs;
  };
  const expected = [1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2];
  expect(replay((remote) => { remote.commands = schedule; })).toEqual(expected);
  expect(replay((remote) => { remote.commands = schedule; })).toEqual(expected);
  // Entries enqueued one by one, with adjacent Idle runs merged, replay the same way.
  expect(replay((remote) => {
    schedule.forEach((command) => remote.addCommand(command));
    remote.addCommand(schedule[3]);
  })).toEqual([...expected, 2, 2, 2]);
  expect(schedule).toEqual(original);
});

test('a paused cursor reports the remaining part of a partly run Idle entry', () => {
  const { remote, step } = setupTwoStreams();
  remote.setStreams();
  remote.commands = [{ type: 'Idle', steps: 4 }, { type: 'Move', A: 1 }];
  step();
  step();
  expect(remote.getQueueLength()).toBe(3);
  expect(remote.getPlaybackState().queue).toEqual([{ type: 'Idle', steps: 2 }, { type: 'Move', A: 1 }]);
});

test('an empty Frame still occupies one physics step', () => {
  const remote = new RemoteSpoolSystem();
  remote.addCommand({ type: 'Frame', commands: [null] });
  remote.addCommand({ type: 'Move', A: 1 });
  expect(remote.getQueueLength()).toBe(2);
  expect(scheduledStepCount([{ type: 'Frame', commands: [] }, { type: 'Move', A: 1 }])).toBe(2);
});

test('research commands and bounded steps wait for a file job to finish its tail drain', async () => {
  const { world, remote, workers, commands } = setupTwoStreams();
  workers.resetRemoteQueue();
  await commands.queueCommandFile({ name: 'upload.txt' });
  const fileWorker = remote.worker;
  fileWorker.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
  fileWorker.receive({ type: 'done' });
  expect(remote.worker).toBeNull();
  expect(remote.getQueueLength()).toBe(1);
  expect(remote.hasMotionProducer()).toBe(true);

  world.setResource('pauseState', { paused: true });
  const api = createResearchControls({ world, runtime: { getGameControls: () => ({}) }, commands,
    machines: { getActiveSourceKeys: () => [] }, recorder: {}, inspection: { getState: () => ({}) } });
  await expect(api.execute('commands', { commands: [{ type: 'Move', A: 5 }] })).rejects.toThrow('Pause and finish the active worker');
  expect(remote.getQueueLength()).toBe(1);
});

test('a Klipper session\'s first move after a reset reaches its full target, also behind a torque-mode reply', () => {
  const fakeBridge = { postMessage: jest.fn(), terminate: jest.fn() };
  createKlipperRawBridge.mockReturnValue(fakeBridge);
  const { world, remote, workers, commands, step, steppers } = setupTwoStreams();
  workers.resetRemoteQueue();
  const socket = connectBridge(world, commands);
  const target = () => steppers.m1.commandedAngle - steppers.m1.deltaAngle;
  // The pacer worker plays each bucket as a Move in the bridge's count since the reset.
  const play = (A, session) => {
    socket.handlePayload({ type: 'klipper_api_session_start', clock_hz: 1e6, session });
    createKlipperRawBridge.mock.calls.at(-1)[0]({ type: 'Move', A });
    while (remote.getQueueLength() > 0 && step());
  };

  play(50, 'k:1');
  expect(target()).toBe(50);
  socket.handlePayload({ type: 'reset', session: 'k:2' });
  play(3, 'k:2');
  expect(target()).toBe(53);
  // A torque-mode reply may carry the session's origin before its first move.
  socket.handlePayload({ type: 'reset', session: 'k:3' });
  socket.handlePayload({ type: 'command', command: { type: 'SetPositionMode', axis: 'A' }, session: 'k:3' });
  play(2, 'k:3');
  expect(target()).toBe(55);
});

test('Klipper bridge to page: each command moves by its own steps, across commands moving different axes and a reset', async () => {
  // The pacer worker's decoder, without its real-time pacing: it plays a stream when it ends.
  createKlipperRawBridge.mockImplementation((onCommand, { onDone }) => {
    const core = new KlipperBucketedMotionCore();
    return {
      terminate() {},
      postMessage({ type, batch }) {
        if (type === 'api_motion_start') core.reset();
        if (type === 'api_motion_batch') {
          core.consumeStepperBatch({ stepperName: batch.name, firstClock: batch.first_clock, startMcuPosition: batch.start_mcu_position, data: batch.data });
        }
        if (type === 'api_motion_finish') {
          core.flushCommands({ force: true }).forEach(onCommand);
          onDone();
        }
      },
    };
  });
  const { world, remote, workers, commands, step, steppers } = setupTwoStreams();
  const spoolB = world.createEntity();
  world.addComponent(spoolB, new SpoolTagComponent());
  world.addComponent(spoolB, new SpoolStateComponent('B'));
  world.addComponent(spoolB, new MachineTagComponent('m1'));
  const stepperB = new StepperMotorComponent();
  world.addComponent(spoolB, stepperB);
  workers.resetRemoteQueue();
  remote.resetAxisMapping();
  const page = connectBridge(world, commands);
  const steps = (stepper) => (stepper.commandedAngle - stepper.deltaAngle) / STEP_ANGLE_RAD;

  const client = { subscribe: jest.fn(async () => ({ header: ['interval', 'count', 'add'] })), unsubscribe: jest.fn() };
  const klippyState = Object.assign(new EventEmitter(), { getSnapshot: () => ({ motionSources: { steppers: [] } }) });
  const wsPort = await new Promise((resolve) => {
    const server = createServer().listen(0, '127.0.0.1', () => {
      const { port } = server.address();
      server.close(() => resolve(port));
    });
  });
  const delivered = [];
  const klipper = createKlipperTerminalBridge({
    client, klippyState, wsPort, quiet: true, motionIdleMs: 5,
    onBroadcast: (payload) => delivered.push(page.handlePayload(payload)),
  });
  try {
    klippyState.emit('motion-sources-changed', { steppers: ['stepper_a', 'stepper_b'] });
    await new Promise((resolve) => setTimeout(resolve, 0));
    const handlers = new Map(client.subscribe.mock.calls.map((call) => [call[1].name, call[2]]));
    // Klipper's MCU positions are absolute since its own start: two steps per command.
    const command = async (name, startMcuPosition) => {
      await klipper.runGcodeCommand(`G1 ${name}`, async () => {
        handlers.get(name)({ first_clock: 0, start_mcu_position: startMcuPosition, data: [[60000, 2, 0]] });
        klipper.handleGcodeOutput('ok\n');
      });
      await Promise.all(delivered);
      while (remote.getQueueLength() > 0 && step());
      return [steps(steppers.m1), steps(stepperB)];
    };

    expect(await command('stepper_a', 500)).toEqual([2, 0]);
    expect(await command('stepper_b', -70)).toEqual([2, 2]);
    expect(await command('stepper_a', 502)).toEqual([4, 2]);
    const reset = klipper.resetSimulation({ timeoutMs: 1000 });
    await Promise.all(delivered);
    klipper.motionGuard.observe(BridgeSocket.last.sent.find((reply) => reply.type === 'reset_ack'));
    await reset;
    expect(await command('stepper_b', -68)).toEqual([4, 4]);
    expect(await command('stepper_a', 504)).toEqual([6, 4]);
  } finally {
    klipper.close();
  }
});

test('G-code and model uploads never start playback; they point to the compile script', async () => {
  const warn = jest.spyOn(console, 'warn').mockImplementation(() => {});
  const { remote, commands, state, w1, w2 } = setupTwoStreams({ getActiveSourceKeys: () => ['hp4.usda'] });
  for (const name of ['benchy.gcode', 'part.stl']) {
    await commands.handleUpload({ name });
    expect(warn).toHaveBeenLastCalledWith(`hp-sim-3d: ${name} must be compiled with scripts/compile_gcode.py before upload.`);
  }
  await commands.queueCommandFile({ name: 'direct.gcode' });
  expect(warn).toHaveBeenLastCalledWith('hp-sim-3d: unsupported upload format', 'direct.gcode');
  // The running job keeps its streams: nothing was reset or replaced.
  expect(state.printActive).toBe(true);
  expect(remote.streams.map((stream) => stream.worker)).toEqual([w1, w2]);
});

// Print jobs with a real reference-path controller. Uploaded G-code text and every fetch, of
// preset G-code or firmware configs, arrive only when release() lets them, optionally only
// those whose name or URL matches. fetchFails(part) makes fetches of matching URLs fail.
// The default machine list is one uploaded scene, so a running job really resets.
function setupReferenceUploads(machines = { getMachines: () => [{ id: 'm1', sourceKey: null }], getActiveSourceKeys: () => [] }) {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  jest.spyOn(console, 'info').mockImplementation(() => {});
  const pending = [];
  const gated = (name, value) => new Promise((resolve) => pending.push({ name, resolve: () => resolve(value()) }));
  const gcode = (name, text) => ({ name, size: text.length, lastModified: 0, text: () => gated(name, () => text) });
  const failing = [];
  const fetchFails = (part) => failing.push(part);
  globalThis.fetch = jest.fn((url) => gated(url, () => (failing.some((part) => url.includes(part))
    ? { ok: false, status: 404 }
    : { ok: true, text: async () => readFileSync(url.startsWith('file:') ? new URL(url) : url, 'utf8') })));
  const release = async (matches = () => true) => {
    for (const entry of pending.filter(({ name }) => matches(name))) {
      pending.splice(pending.indexOf(entry), 1);
      entry.resolve();
    }
    await new Promise((resolve) => setTimeout(resolve, 0));
  };
  const isConfig = (name) => name.includes('RRF/run/vsd/sys/');
  let inspectionTools;
  const onReset = jest.fn();
  const setup = setupTwoStreams(machines, {
    onReset,
    controllerOptions: ({ state, world }) => {
      state.referenceOverlay = { visible: false, segments: null };
      inspectionTools = createInspectionToolsController({ state, dom: {}, world });
      return {
        inspectionTools,
        uploadPresetConfig: {
          presets: DEFAULT_UPLOAD_PRESET_MATCHES,
          extensionSet: new Set(DEFAULT_UPLOAD_PRESET_EXTENSIONS),
        },
      };
    },
  });
  const reference = () => setup.state.referenceOverlay.metadata?.label ?? null;
  // Names of the files whose firmware commands were sent for playback, uploads and presets, in order.
  const played = () => setup.createdWorkers.flatMap((worker) => worker.messages
    .filter((message) => message.type === 'filename_upload' || message.type === 'filename_fetch')
    .map(({ filename }) => filename.name ?? path.basename(filename)));
  const play = async (file) => {
    const upload = setup.commands.handleUpload(file);
    await release();
    await upload;
  };
  return { ...setup, inspectionTools, gcode, release, isConfig, fetchFails, reference, onReset, played, play };
}

test('a compiled upload plays only once its G-code reference is ready, also when that outlasts the reset', async () => {
  const { commands, state, gcode, release, reference, onReset, played } = setupReferenceUploads();
  // A print is running, so the G-code is remembered but not activated yet.
  await commands.handleUpload(gcode('bracket.gcode', 'G1 X0 Y0\nG1 X10 E1\n'));
  expect(state.printActive).toBe(true);
  const upload = commands.handleUpload({ name: 'bracket.can' });
  await new Promise((resolve) => setTimeout(resolve, 0));
  // The running job was reset, and nothing plays while the reference loads.
  expect(onReset).toHaveBeenCalledWith({ autoPause: true });
  expect(state.printActive).toBe(false);
  expect(played()).toEqual([]);
  await release();
  await upload;
  expect(reference()).toBe('bracket.gcode');
  expect(state.referenceOverlay.segments).toHaveLength(1);
  expect(played()).toEqual(['bracket.can']);
  expect(state.printActive).toBe(true);
});

test('an upload without a matching reference drops the previous one, and a later match brings it back', async () => {
  const { commands, state, gcode, reference, play, played } = setupReferenceUploads();
  await commands.handleUpload(gcode('benchy.gcode', 'G1 X0 Y0\nG1 X10 E1\nG1 Y10 E2\n'));
  await play({ name: 'benchy_v2.can' });
  expect(reference()).toBe('benchy.gcode');

  await play({ name: 'bracket.can' });
  expect(reference()).toBeNull();
  expect(state.referenceOverlay).toMatchObject({ segments: null, visible: false });

  await play({ name: 'benchy.serial' });
  expect(reference()).toBe('benchy.gcode');
  expect(state.referenceOverlay.segments).toHaveLength(2);
  expect(played()).toEqual(['benchy_v2.can', 'bracket.can', 'benchy.serial']);
});

test('a failed reference load leaves no previous reference behind, and the upload still plays', async () => {
  const error = jest.spyOn(console, 'error').mockImplementation(() => {});
  const { commands, gcode, reference, play, played } = setupReferenceUploads();
  await commands.handleUpload(gcode('benchy.gcode', 'G1 X0 Y0\nG1 X10 E1\n'));
  await play({ name: 'benchy.can' });
  expect(reference()).toBe('benchy.gcode');

  await commands.handleUpload({ name: 'bracket.gcode', size: 1, lastModified: 0, text: () => Promise.reject(new Error('unreadable')) });
  await play({ name: 'bracket.can' });
  expect(error).toHaveBeenCalled();
  expect(reference()).toBeNull();
  expect(played()).toEqual(['benchy.can', 'bracket.can']);
});

test('a reset or a newer upload while the reference loads cancels the waiting upload', async () => {
  const { commands, state, gcode, release, reference, played } = setupReferenceUploads();
  await commands.handleUpload(gcode('bracket.gcode', 'G1 X0 Y0\nG1 X10 E1\n'));
  const reset = commands.handleUpload({ name: 'bracket.can' });
  commands.handleUserReset();
  await release();
  await reset;
  expect(played()).toEqual([]);
  expect(state.printActive).toBe(false);

  const replaced = commands.handleUpload({ name: 'bracket.can' });
  const newer = commands.handleUpload({ name: 'other.can' });
  await release();
  await Promise.all([replaced, newer]);
  expect(played()).toEqual(['other.can']);
  expect(reference()).toBeNull();
});

test('the upload guide names selected machines whose firmware configs differ from the first one', () => {
  const machineList = [
    { id: 'a', sourceKey: 'hp4.usda' },
    { id: 'b', sourceKey: 'hp4_worn_bearings.usda' },
    { id: 'c', sourceKey: 'hp3.usda' },
    { id: 'd', sourceKey: null, name: 'My scene' },
  ];
  const machines = {
    getMachines: () => machineList,
    getActiveSourceKeys: () => machineList.map((machine) => machine.sourceKey).filter(Boolean),
    getMachineDisplayName: (machine) => machine.name ?? machine.id,
  };
  const { commands } = setupTwoStreams(machines);
  // Worn bearings share HP4's firmware configs; HP3 and an uploaded scene don't.
  expect(commands.resolveGuideMachines()).toEqual({
    machine: expect.objectContaining({ nickname: 'hp4' }),
    conflicts: ['Hangprinter version 3', 'My scene'],
  });
  machineList.splice(2);
  expect(commands.resolveGuideMachines().conflicts).toEqual([]);
});

const catalogMachines = (...sourceKeys) => ({
  getMachines: () => sourceKeys.map((sourceKey, index) => ({ id: `m${index + 1}`, sourceKey })),
  getActiveSourceKeys: () => sourceKeys,
});

test('a preset plays on every stream only once its reference path is ready, each stream with its own firmware config', async () => {
  const { commands, state, remote, release, isConfig, reference, onReset, played } = setupReferenceUploads(
    catalogMachines('hp4.usda', 'hp3.usda'));
  const run = commands.runPreset('straightMoves');
  await new Promise((resolve) => setTimeout(resolve, 0));
  // The running job was reset, and the firmware configs alone don't start playback.
  expect(onReset).toHaveBeenCalledWith({ autoPause: true });
  expect(state.printActive).toBe(false);
  await release(isConfig);
  expect(played()).toEqual([]);
  expect(reference()).toBeNull();

  await release();
  await run;
  expect(reference()).toBe('Draw Bigger Squares (G-code)');
  expect(state.printActive).toBe(true);
  expect(played()).toEqual(['draw_squares_bigger_hp4_no_buildup.can', 'draw_squares_bigger_hp3_no_buildup.can']);
  expect(remote.streams.map((stream) => stream.machineIds)).toEqual([['m1'], ['m2']]);
  for (const { worker } of remote.streams) {
    expect(worker.messages.slice(-3).map((message) => message.type)).toEqual(['set_dt', 'set_driver_to_axis', 'filename_fetch']);
  }
  expect(globalThis.fetch.mock.calls.map(([url]) => url).filter(isConfig))
    .toEqual(['RRF/run/vsd/sys/config_hp4.g', 'RRF/run/vsd/sys/config_hp3.g']);
});

test('a COPacabana replay whose reference fails to load drops the previous job\'s reference and still plays', async () => {
  jest.spyOn(console, 'error').mockImplementation(() => {});
  const { commands, state, gcode, release, fetchFails, reference, play, played } = setupReferenceUploads(
    catalogMachines('copacabana.usda'));
  await commands.handleUpload(gcode('benchy.gcode', 'G1 X0 Y0\nG1 X10 E1\n'));
  await play({ name: 'benchy.can' });
  expect(reference()).toBe('benchy.gcode');

  fetchFails('copacabana_planeA_tracker.gcode');
  const replay = commands.runPreset('planeATargets');
  await release();
  await replay;
  expect(console.error).toHaveBeenCalledWith('hp-sim-3d: failed to load preset G-code reference', 'copacabanaPlaneATracker', expect.any(Error));
  expect(reference()).toBeNull();
  expect(state.referenceOverlay).toMatchObject({ segments: null, visible: false });
  expect(played()).toEqual(['benchy.can', 'copacabana_planeA_targets.can']);
  expect(state.printActive).toBe(true);
});

test('a preset or upload replaced while its firmware config loads never starts', async () => {
  const machines = catalogMachines('hp4.usda');
  const { commands, state, release, isConfig, reference, played } = setupReferenceUploads(machines);
  const preset = commands.runPreset('straightMoves');
  await release((name) => !isConfig(name));
  expect(reference()).toBe('Draw Bigger Squares (G-code)');
  commands.handleUserReset();
  await release();
  await preset;
  expect(played()).toEqual([]);
  expect(state.printActive).toBe(false);

  const upload = commands.handleUpload({ name: 'part.can' });
  await release((name) => !isConfig(name));
  const logo = commands.runPreset('hangprinterLogo');
  await release();
  await Promise.all([upload, logo]);
  expect(played()).toEqual(['Hangprinter_logo6_hp4_no_buildup.can']);
  expect(reference()).toBe('Hangprinter Logo (G-code)');
  expect(state.printActive).toBe(true);
});
