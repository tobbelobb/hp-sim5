import { readFileSync } from 'node:fs';
import { resolvePresetStreams } from '../../../hp-sim-3d/app/commandPresetResolver.js';
import { RemoteSpoolSystem } from '../../../hp-sim-3d/app/remoteSpoolSystem.js';
import { createWorkerController } from '../../../hp-sim-3d/app/workerController.js';
import { createCommandJobController } from '../../../hp-sim-3d/app/commandJobController.js';
import { createExternalCommandController } from '../../../hp-sim-3d/app/externalCommandSocket.js';
import { createQualityController } from '../../../hp-sim-3d/app/qualityController.js';
import { QualityMonitor } from '../../../hp-sim-3d/app/quality-monitor.js';
import { runGame } from '../../../hp-sim-3d/app/runner.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { SpoolStateComponent, SpoolTagComponent } from '../../../hp-sim-3d/app/hangprinter_spools.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { MachineTagComponent, World } from '../../../src/js/cable_joints_3d/ecs.js';
import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { createKlipperRawBridge } from '../../../integrations/klipper/klipperSimulatorBridge.js';

jest.mock('../../../integrations/klipper/klipperSimulatorBridge.js', () => ({ createKlipperRawBridge: jest.fn() }));
jest.mock('../../../integrations/klipper/klipperMcuCommandPlayer.js?worker&url', () => '', { virtual: true });
jest.mock('../../../integrations/rrf/rrfCanPlayer.js?worker&url', () => '', { virtual: true });
jest.mock('../../../hp-sim-3d/app/workers/moveCommander.js?worker&url', () => '', { virtual: true });
jest.mock('../../../hp-sim-3d/app/workers/simulationClock.js?worker&url', () => '', { virtual: true });
jest.mock('../../../hp-sim-3d/app/machineCatalog.js', () => ({ buildRepositoryFileUrl: (path) => path }));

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

function setupTwoStreams(machines = {}) {
  const world = new World();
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
  const workers = createWorkerController({
    state: { currentTimeScale: 1 },
    getRemoteSystem: () => remote,
    onWorkerDrained,
    onWorkerError: () => commands.handleWorkerError(),
    WorkerCtor: class {
      messages = [];
      postMessage(message) { this.messages.push(message); }
      terminate() { this.terminated = true; }
      receive(data) { this.onmessage({ data }); }
    },
  });
  const state = { jobSequenceCounter: 0, printActive: true };
  commands = createCommandJobController({ world, state, dom: {}, machines, workers,
    runtime: { resume() {}, isStageReady: () => true, getGameControls: () => null } });
  const [w1, w2] = workers.ensureRrfWorkers(2);
  workers.resetRemoteQueue([{ worker: w1, machineIds: ['m1'] }, { worker: w2, machineIds: ['m2'] }]);
  const step = () => { remote.update(world); remote.afterPhysicsStep(); };
  const angles = () => [steppers.m1.commandedAngle, steppers.m2.commandedAngle];
  return { world, remote, commands, state, onWorkerDrained, w1, w2, step, angles };
}

test('each stream drives only its own machines and the job ends when all have drained', () => {
  const { onWorkerDrained, w1, w2, step, angles } = setupTwoStreams();
  w1.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
  w2.receive({ action: 'gcode', command: { type: 'Move', A: 2 } });
  step();
  expect(angles()).toEqual([1, 2]);

  w1.receive({ type: 'done' });
  step();
  expect(onWorkerDrained).not.toHaveBeenCalled();
  w2.receive({ type: 'done' });
  step();
  expect(onWorkerDrained).toHaveBeenCalledTimes(1);
});

test('streams start on the same step however late their first command arrives', () => {
  const { w1, w2, step, angles } = setupTwoStreams();
  w1.receive({ action: 'gcode', command: { type: 'Move', A: 1 } });
  w1.receive({ action: 'gcode', command: { type: 'Move', A: 3 } });
  step();
  step();
  expect(angles()).toEqual([0, 0]);
  w2.receive({ action: 'gcode', command: { type: 'Move', A: 2 } });
  step();
  expect(angles()).toEqual([1, 2]);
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
  step();
  expect(onWorkerDrained).not.toHaveBeenCalled();
});

test('dropped external commands are not replayed once the split ends', () => {
  jest.spyOn(console, 'warn').mockImplementation(() => {});
  const { world, remote, commands } = setupTwoStreams();
  const socket = createExternalCommandController({ world, commands, logger: { info() {}, log() {}, warn() {} } });
  socket.handlePayload({ type: 'command', command: { type: 'Move', A: 1 } });
  expect(commands.ensureExternalKlipperApiBridge()).toBeNull();
  remote.setStreams();
  socket.flushQueue();
  expect(remote.getQueueLength()).toBe(0);
  socket.handlePayload({ type: 'command', command: { type: 'Move', A: 1 } });
  expect(remote.getQueueLength()).toBe(1);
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

describe('deterministic file-job command playback', () => {
  const originalGlobals = Object.fromEntries(
    ['document', 'requestAnimationFrame', 'cancelAnimationFrame', 'MessageChannel', 'fetch', 'self', 'postMessage']
      .map((key) => [key, global[key]]),
  );
  let activeControls = [];

  beforeEach(() => {
    activeControls = [];
    jest.useFakeTimers();
    jest.spyOn(console, 'log').mockImplementation(() => {});
    jest.spyOn(console, 'info').mockImplementation(() => {});
    jest.spyOn(console, 'warn').mockImplementation(() => {});
    jest.spyOn(console, 'error').mockImplementation(() => {});
    global.requestAnimationFrame = jest.fn(() => 1);
    global.cancelAnimationFrame = jest.fn();
  });

  afterEach(() => {
    for (const controls of activeControls) {
      controls.pause();
    }
    jest.restoreAllMocks();
    jest.useRealTimers();
    Object.assign(global, originalGlobals);
  });

  async function captureRrfCsvMessages(csvText) {
    const messages = [];
    global.self = { addEventListener() {} };
    global.postMessage = (message) => { messages.push(structuredClone(message)); };
    const { RrfCanPlayer } = await import('../../../integrations/rrf/rrfCanPlayer.js');
    const player = new RrfCanPlayer();
    player.setDt(0.002);
    player.setAsapMode(true);
    const stream = new Blob([csvText]).stream();
    await player.run(stream, FileFormat.RRF_CAN);
    return messages;
  }

  async function captureKlipperMessages(lines) {
    const messages = [];
    global.self = { addEventListener() {} };
    global.postMessage = (message) => { messages.push(structuredClone(message)); };
    const { KlipperMcuCommandPlayer } = await import('../../../integrations/klipper/klipperMcuCommandPlayer.js');
    const player = new KlipperMcuCommandPlayer();
    player.setDt(0.002);
    player.setAsapMode(true);
    const stream = new Blob([lines.join('\n')]).stream();
    await player.run(stream, FileFormat.MCU_TEXT);
    return messages;
  }

  function createPlaybackHarness(machineSpecs = [{ id: 'm1', sourceKey: 'hp4.usda' }]) {
    const now = { value: 1000 };
    jest.spyOn(performance, 'now').mockImplementation(() => now.value);
    const channels = [];
    global.MessageChannel = class {
      port1 = {};
      port2 = { postMessage: jest.fn() };
      constructor() { channels.push(this); }
    };
    global.document = {
      hidden: true,
      getElementById: () => null,
      addEventListener() {},
    };

    const world = new World();
    world.setResource('dt', 0.002);
    world.setResource('pauseState', { paused: false });
    world.setResource('renderSystem', { update() {}, requestRender() {} });

    const steppers = {};
    for (const spec of machineSpecs) {
      const spool = world.createEntity();
      world.addComponent(spool, new SpoolTagComponent());
      world.addComponent(spool, new SpoolStateComponent('A'));
      world.addComponent(spool, new MachineTagComponent(spec.id));
      steppers[spec.id] = new StepperMotorComponent();
      world.addComponent(spool, steppers[spec.id]);
    }
    const extruder = new ExtruderComponent();
    for (const spec of machineSpecs) {
      extruder.machineTips[spec.id] = { x: 0.001, y: 0, z: 0 };
    }
    world.addComponent(world.createEntity(), extruder);

    const remote = new RemoteSpoolSystem();
    world.registerSystem(remote);

    const stepLog = [];
    let lastExtrusionCount = 0;
    world.registerSystem({
      update: () => {
        // Let ASAP playback reach its wall-clock deadline under fake timers.
        now.value += 0.01;
        const newExtrusions = extruder.extrusions.slice(lastExtrusionCount).map((e) => ({
          machineId: e.machineId,
          length: Number(e.length.toFixed(9)),
        }));
        lastExtrusionCount = extruder.extrusions.length;
        const angles = Object.fromEntries(
          machineSpecs.map((spec) => [spec.id, Number(steppers[spec.id].commandedAngle.toFixed(9))]),
        );
        stepLog.push({ step: stepLog.length, angles, extrusions: newExtrusions });
      },
    });

    const clocks = [];
    const controls = runGame(world, () => {
      for (const spec of machineSpecs) {
        steppers[spec.id].commandedAngle = 0;
        steppers[spec.id].deltaAngle = 0;
      }
      extruder.extrusions.length = 0;
      lastExtrusionCount = 0;
      stepLog.length = 0;
    }, {
      startClock: (tick, fail) => {
        const clock = { tick, fail, stop: jest.fn() };
        clocks.push(clock);
        return clock.stop;
      },
    });
    activeControls.push(controls);

    const state = { currentTimeScale: 1, jobSequenceCounter: 0, lineLayeringEnabled: false, simDtSec: 0.002 };
    const machines = {
      getMachines: () => machineSpecs,
      getActiveSourceKeys: () => machineSpecs.map((spec) => spec.sourceKey).filter(Boolean),
    };
    const quality = createQualityController({
      world, state, ...machines, getMachineDisplayName: (m) => m?.id || 'Machine',
    });
    for (const spec of machineSpecs) {
      const monitor = new QualityMonitor();
      monitor.setMachineContext({ id: spec.id });
      monitor.setReferenceSegments([{ start: [0, 0, 0], end: [0.001, 0, 0], extrusion: 0.01 }]);
      quality.monitors.set(spec.id, { monitor });
    }
    quality.attachToRemoteSystem(remote);

    let commands;
    let completionStep = null;
    const workers = createWorkerController({
      state,
      getRemoteSystem: () => commands.getRemoteSystem(),
      onWorkerDrained: () => {
        completionStep = world.getResource('researchClock')?.step ?? null;
        commands.finishJob();
      },
      onWorkerError: () => commands.handleWorkerError(),
      WorkerCtor: class {
        messages = [];
        postMessage(message) { this.messages.push(message); }
        terminate() { this.terminated = true; }
        receive(data) { this.onmessage({ data }); }
      },
    });
    const finishAsapBtn = {
      addEventListener: (_event, handler) => { finishAsapBtn.click = () => handler({ preventDefault() {} }); },
    };
    commands = createCommandJobController({
      world,
      state,
      dom: { finishAsapBtn },
      machines,
      workers,
      quality,
      runtime: {
        ...controls,
        isStageReady: () => true,
        getGameControls: () => controls,
        setTimeScale: (scale) => { controls.setTimeScale(scale); return scale; },
      },
    });
    commands.bindUi();

    const tickLinear = (ms = 16) => {
      now.value += ms;
      clocks.at(-1).tick(now.value);
    };
    const pumpAsap = async () => {
      const runnerChannel = channels[0];
      const pollChannel = channels[1];
      runnerChannel.port1.onmessage?.({ data: runnerChannel.port2.postMessage.mock.calls.at(-1)?.[0] });
      now.value += 30;
      pollChannel?.port1.onmessage?.();
      await Promise.resolve();
      await Promise.resolve();
    };

    return {
      world, remote, controls, state, workers, commands, quality, steppers,
      stepLog, finishAsapBtn, tickLinear, pumpAsap, getCompletionStep: () => completionStep,
    };
  }

  test('RRF CAN file with timestamp gap and trailing hold matches across linear, delayed and ASAP delivery', async () => {
    // Move 1 on buckets 0..1 (with extrusion), intentional 6-step idle gap on buckets 2..7,
    // Move 2 on buckets 8..9 (with extrusion), trailing zero-step hold on buckets 10..12.
    const csv = [
      '0,40,0,3000,0,0,10,0,0',
      '0,48,0,3000,0,0,1,0,0',
      '12000,40,0,3000,0,0,10,0,0',
      '12000,48,0,3000,0,0,1,0,0',
      '15000,40,0,4500,0,0,0,0,0',
    ].join('\n');
    const messages = await captureRrfCsvMessages(csv);
    expect(messages.some((m) => m.action === 'idle')).toBe(true);

    const runWithSchedule = async (schedule) => {
      global.fetch = jest.fn(async (path) => ({ ok: true, text: async () => readFileSync(path, 'utf8') }));
      const h = createPlaybackHarness([{ id: 'm1', sourceKey: 'hp4.usda' }]);
      await h.commands.queueCommandFile({ name: 'gap_and_hold.csv' });
      const worker = h.remote.worker;

      if (schedule === 'linear-eager') {
        for (const msg of messages) worker.receive(msg);
        for (let i = 0; i < 10 && h.state.printActive; i += 1) h.tickLinear(16);
      } else if (schedule === 'linear-delayed') {
        // Late startup: 5 linear ticks before the worker delivers anything.
        for (let i = 0; i < 5; i += 1) h.tickLinear(16);
        expect(h.stepLog).toHaveLength(0);
        // Stutter mid-job: 1 message at a time separated by multiple empty ticks.
        for (const msg of messages) {
          if (msg.type === 'done') {
            for (let i = 0; i < 4; i += 1) h.tickLinear(16);
            worker.receive(msg);
          } else {
            worker.receive(msg);
            h.tickLinear(16);
            h.tickLinear(16);
          }
        }
        for (let i = 0; i < 5 && h.state.printActive; i += 1) h.tickLinear(16);
      } else if (schedule === 'asap-delayed') {
        // Trigger Finish ASAP through the normal UI entry point with delayed worker delivery.
        h.finishAsapBtn.click();
        expect(h.commands.isFinishAsapActive()).toBe(true);
        await h.pumpAsap();
        expect(h.stepLog).toHaveLength(0);
        for (let i = 0; i < messages.length; i += 2) {
          worker.receive(messages[i]);
          if (i + 1 < messages.length) worker.receive(messages[i + 1]);
          await h.pumpAsap();
          await h.pumpAsap();
        }
        await h.pumpAsap();
        expect(h.commands.isFinishAsapActive()).toBe(false);
      }

      expect(h.state.printActive).toBe(false);
      expect(h.quality.historyRecords).toHaveLength(1);
      return {
        completionStep: h.getCompletionStep(),
        steps: h.stepLog.slice(0, h.getCompletionStep()),
      };
    };

    const linearEager = await runWithSchedule('linear-eager');
    const linearDelayed = await runWithSchedule('linear-delayed');
    const asapDelayed = await runWithSchedule('asap-delayed');

    // 13 total physics steps: moves on 0..1, idle on 2..7, moves on 8..9, trailing hold on 10..12.
    expect(linearEager.completionStep).toBe(13);
    expect(linearDelayed).toEqual(linearEager);
    expect(asapDelayed).toEqual(linearEager);
    // Verify the intentional 6-step idle gap really held motor A constant on steps 2..7 before step 8 moved.
    const angleAfterFirstMove = linearEager.steps[1].angles.m1;
    expect(angleAfterFirstMove).toBeGreaterThan(0);
    for (let s = 2; s <= 7; s += 1) {
      expect(linearEager.steps[s].angles.m1).toBe(angleAfterFirstMove);
      expect(linearEager.steps[s].extrusions).toEqual([]);
    }
    expect(linearEager.steps[8].angles.m1).toBeGreaterThan(angleAfterFirstMove);
    expect(linearEager.steps[12].angles.m1).toBe(linearEager.steps[9].angles.m1);
  });

  test('Klipper MCU upload with an intentional idle gap applies later steps on the same physics step across schedules', async () => {
    const lines = [
      'config_stepper oid=0 step_pin=gpiochip1/gpio0',
      'config_stepper oid=3 step_pin=gpiochip1/gpio24',
      // A moves across buckets 0..2 (300,000 ticks at 50 MHz = 6 ms = 3 steps).
      'queue_step oid=0 interval=100000 count=3 add=0',
      // E fires at tick 850,000 (bucket 8), leaving buckets 3..7 intentionally idle (5 steps).
      'queue_step oid=3 interval=850000 count=1 add=0',
    ];
    const messages = await captureKlipperMessages(lines);
    expect(messages.some((m) => m.action === 'idle' && m.steps === 5)).toBe(true);

    const runSchedule = async (delayed) => {
      const h = createPlaybackHarness([{ id: 'm1', sourceKey: 'hp4.usda' }]);
      await h.commands.queueCommandFile({ name: 'gap.txt' });
      const worker = h.remote.worker;
      if (delayed) {
        h.tickLinear(16);
        h.tickLinear(16);
        expect(h.stepLog).toHaveLength(0);
        for (const msg of messages) {
          worker.receive(msg);
          h.tickLinear(4);
          h.tickLinear(4);
        }
      } else {
        for (const msg of messages) worker.receive(msg);
        h.controls.setAsapPlayback(true);
        await h.pumpAsap();
      }
      expect(h.state.printActive).toBe(false);
      return {
        completionStep: h.getCompletionStep(),
        steps: h.stepLog.slice(0, h.getCompletionStep()),
      };
    };

    const asapRun = await runSchedule(false);
    const delayedRun = await runSchedule(true);
    expect(asapRun.completionStep).toBe(9);
    expect(delayedRun).toEqual(asapRun);
    // Extrusion lands on exact physics step 8 after the 5-step idle gap on steps 3..7.
    for (let s = 0; s < 8; s += 1) {
      expect(asapRun.steps[s].extrusions).toEqual([]);
    }
    expect(asapRun.steps[8].extrusions).toHaveLength(1);
  });

  test('mixed-machine preset playback stays step-locked across skewed delivery, intentional idle gaps, unequal lengths and backpressure', async () => {
    const stream1Messages = [
      { action: 'gcode', command: { type: 'Move', A: 1 } },
      { action: 'gcode', command: { type: 'Move', A: 2 } },
      { action: 'idle', steps: 4 },
      { action: 'gcode', command: { type: 'Move', A: 5 } },
      { type: 'done' },
    ];
    const stream2Messages = [
      ...Array.from({ length: 10 }, (_, idx) => ({ action: 'gcode', command: { type: 'Move', A: (idx + 1) * 10 } })),
      { type: 'done' },
    ];

    const runMixed = async (skewed) => {
      global.fetch = jest.fn(async (path) => ({ ok: true, text: async () => readFileSync(path, 'utf8') }));
      const h = createPlaybackHarness([
        { id: 'm1', sourceKey: 'hp4.usda' },
        { id: 'm2', sourceKey: 'hp3.usda' },
      ]);
      await h.commands.runPreset('straightMoves');
      expect(h.remote.streams).toHaveLength(2);
      const [w1, w2] = h.remote.streams.map((stream) => stream.worker);

      if (!skewed) {
        for (const msg of stream1Messages) w1.receive(msg);
        for (const msg of stream2Messages) w2.receive(msg);
        for (let i = 0; i < 10 && h.state.printActive; i += 1) h.tickLinear(16);
      } else {
        // Worker 2 delivers early while Worker 1 has not started yet -> 0 steps run.
        for (const msg of stream2Messages.slice(0, 3)) w2.receive(msg);
        h.tickLinear(16);
        h.tickLinear(16);
        expect(h.stepLog).toHaveLength(0);

        // Worker 1 delivers Move 1, Move 2, Idle(4), Move 5 (7 steps total), while Worker 2 stalls after step 2.
        for (const msg of stream1Messages.slice(0, 4)) w1.receive(msg);
        h.tickLinear(16);
        // Only steps 0..2 can run because Worker 2 has not delivered step 3 yet.
        expect(h.stepLog).toHaveLength(3);

        // Worker 2 delivers steps 3..9, while Worker 1 delays 'done'.
        for (const msg of stream2Messages.slice(3)) w2.receive(msg);
        h.tickLinear(16);
        // Only steps 3..6 can run; step 7 waits for Worker 1's 'done'.
        expect(h.stepLog).toHaveLength(7);
        expect(h.state.printActive).toBe(true);

        // Worker 1 finishes; remaining steps 7..9 for m2 now run with m1 holding angle 5.
        w1.receive({ type: 'done' });
        for (let i = 0; i < 5 && h.state.printActive; i += 1) h.tickLinear(16);
      }

      expect(h.state.printActive).toBe(false);
      return {
        completionStep: h.getCompletionStep(),
        steps: h.stepLog.slice(0, h.getCompletionStep()),
      };
    };

    const eager = await runMixed(false);
    const skewed = await runMixed(true);
    expect(eager.completionStep).toBe(10);
    expect(skewed).toEqual(eager);
    expect(eager.steps.map((s) => [s.angles.m1, s.angles.m2])).toEqual([
      [1, 10], [2, 20], [2, 30], [2, 40], [2, 50], [2, 60], [5, 70], [5, 80], [5, 90], [5, 100],
    ]);
  });

  test('bounded memory: large idle intervals coalesce and waiting streams still pause fast producers', async () => {
    global.fetch = jest.fn(async (path) => ({ ok: true, text: async () => readFileSync(path, 'utf8') }));
    const h = createPlaybackHarness([
      { id: 'm1', sourceKey: 'hp4.usda' },
      { id: 'm2', sourceKey: 'hp3.usda' },
    ]);
    await h.commands.runPreset('straightMoves');
    const [s1, s2] = h.remote.streams;
    const [w1, w2] = [s1.worker, s2.worker];

    // Flood 100,000 idle steps onto stream 1 while stream 2 is still empty.
    for (let i = 0; i < 1000; i += 1) {
      w1.receive({ action: 'idle', steps: 100 });
    }
    expect(s1.commands).toHaveLength(1);
    expect(s1.getQueueLength()).toBe(100000);

    h.tickLinear(16);
    expect(h.stepLog).toHaveLength(0);
    // Stream 1 is paused to bound memory, while stream 2 is asked for fast mode.
    expect(w1.messages.some((m) => m.type === 'pause')).toBe(true);
    expect(w2.messages.some((m) => m.type === 'set_fast_mode' && m.enable === true)).toBe(true);
    expect(s1.history).toHaveLength(0);
  });

  test('preserves live external/interactive stepping, resets and failures while waiting on a file worker', async () => {
    // 1. Live external commands & idle physics step freely with empty queue.
    const h = createPlaybackHarness([{ id: 'm1', sourceKey: 'hp4.usda' }]);
    h.tickLinear(16);
    expect(h.stepLog.length).toBeGreaterThanOrEqual(8);

    // 2. Live external Klipper API bridge is not gated as a file job.
    const fakeBridge = { postMessage: jest.fn(), terminate: jest.fn() };
    createKlipperRawBridge.mockReturnValue(fakeBridge);
    expect(h.commands.ensureExternalKlipperApiBridge()).toBe(fakeBridge);
    const stepsBeforeBridge = h.stepLog.length;
    h.tickLinear(16);
    expect(h.stepLog.length).toBeGreaterThan(stepsBeforeBridge);

    // 3. Reset while waiting on a stalled file worker restores idle stepping cleanly.
    global.fetch = jest.fn(async (path) => ({ ok: true, text: async () => readFileSync(path, 'utf8') }));
    await h.commands.queueCommandFile({ name: 'stalled.can' });
    h.tickLinear(16);
    expect(h.stepLog).toHaveLength(0);
    h.commands.handleUserReset();
    h.controls.resume();
    h.tickLinear(16);
    expect(h.stepLog.length).toBeGreaterThanOrEqual(8);
    expect(h.quality.historyRecords).toHaveLength(0);

    // 4. Worker failure while waiting clears the gate and records no unfinished job.
    await h.commands.queueCommandFile({ name: 'failing.can' });
    const failingWorker = h.remote.worker;
    h.tickLinear(16);
    expect(h.stepLog).toHaveLength(0);
    failingWorker.receive({ type: 'error', message: 'corrupt file' });
    expect(h.state.printActive).toBe(false);
    expect(h.quality.historyRecords).toHaveLength(0);
    h.tickLinear(16);
    expect(h.stepLog.length).toBeGreaterThanOrEqual(8);
  });
});
