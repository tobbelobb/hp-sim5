import { World } from '../../../src/js/cable_joints_3d/ecs.js';
import { readFileSync } from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { createExternalCommandController } from '../../../hp-sim-3d/app/externalCommandSocket.js';
import { createFeatureFlagsController } from '../../../hp-sim-3d/app/featureFlagsController.js';
import { FlightRecorder } from '../../../hp-sim-3d/app/flightRecorder.js';

jest.mock('three/addons/controls/OrbitControls.js', () => ({ OrbitControls: class {} }));
const cryptoDescriptor = Object.getOwnPropertyDescriptor(globalThis, 'crypto');
beforeAll(() => Object.defineProperty(globalThis, 'crypto', {
  configurable: true, value: { randomUUID: () => 'test-session' },
}));
afterAll(() => {
  if (cryptoDescriptor) Object.defineProperty(globalThis, 'crypto', cryptoDescriptor);
  else delete globalThis.crypto;
});

class Socket extends EventTarget {
  static OPEN = 1;
  readyState = 0;
  samples = [];
  constructor(url) { super(); this.url = url; Socket.last = this; }
  // Every simulator page greets its bridge on connection; these tests watch replies.
  send(value) { const payload = JSON.parse(value); if (payload.type !== 'hello') this.samples.push(payload); }
  close() { this.readyState = 3; this.dispatchEvent(new Event('close')); }
  open() { this.readyState = 1; this.dispatchEvent(new Event('open')); }
  deliver(payload) { this.dispatchEvent(new MessageEvent('message', { data: JSON.stringify(payload) })); }
}

test('solver iteration menu and remote settings update a live backend and restore machine defaults', () => {
  const { world, dt } = createHeadlessWorld(readFileSync('public/usd_scenes/hp4.usda', 'utf8'));
  try {
    world.update(dt); // Exercise edits after native numeric fields have been bound.
    const listeners = {};
    const select = {
      options: [{ value: '' }, { value: '8' }, { value: '10' }], value: '',
      ownerDocument: { createElement: () => ({}) },
      add(option) { this.options.push(option); },
      addEventListener(type, handler) { listeners[type] = handler; },
    };
    const flags = createFeatureFlagsController({ world, state: {}, toggles: { solverIterations: select } });
    flags.bindUi();
    expect(select.options[0].textContent).toBe('Machine default (10)');
    select.value = '8';
    listeners.change();
    world.update(dt);
    const counts = () => world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent).solverIterations);
    expect(counts().every(count => count === 8)).toBe(true);
    expect(select.options[0].textContent).toBe('Machine default (10)');
    const controller = createExternalCommandController({ world, featureFlags: flags, url: 'ws://test', WebSocketCtor: Socket });
    controller.connect();
    Socket.last.open();
    controller.handlePayload({ type: 'simulation_settings', solverIterations: 3 });
    expect(select.value).toBe('3');
    for (const count of [0, -1, 1.5, 65, '8']) {
      controller.handlePayload({ type: 'simulation_settings', solverIterations: count });
      controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [] });
      expect(Socket.last.samples.at(-1).simulationSettings.settingsError).toMatch('integer');
      expect(counts().every(value => value === 3)).toBe(true);
    }
    controller.handlePayload({ type: 'simulation_settings', solverIterations: null });
    controller.handlePayload({ type: 'encoder_request', requestId: 2, axes: [] });
    expect(Socket.last.samples.at(-1).simulationSettings.solverIterations).toBe(10);
    expect(select.value).toBe('');
    expect(counts().every(count => count === 10)).toBe(true);
  } finally {
    world.getResource('cableSolverBackend')?.dispose();
  }
});

test('autocal settings update physics resources and visible feature toggles', () => {
  const world = new World();
  const toggles = { closedLoopMotorsToggle: { checked: false }, lineLayeringToggle: { checked: false } };
  const featureFlags = createFeatureFlagsController({ world, state: {}, toggles });
  const commands = { handleUserReset: jest.fn(() => {
    world.setResource('closedLoopMotorsEnabled', false);
    world.setResource('physicsSubsteps', 1);
  }) };
  const controller = createExternalCommandController({ world, featureFlags, commands });
  controller.handlePayload({ type: 'simulation_settings', closedLoopMotorsEnabled: true, lineLayeringEnabled: true });
  expect(toggles.closedLoopMotorsToggle.checked).toBe(true);
  expect(toggles.lineLayeringToggle.checked).toBe(true);
  for (const key of ['closedLoopMotorsEnabled', 'enableLayering', 'layeringFrictionEffectiveRadius', 'layeringRenderWraps']) {
    expect(world.getResource(key)).toBe(true);
  }
  expect(commands.handleUserReset).toHaveBeenCalledTimes(1);
  controller.handlePayload({ type: 'simulation_settings', lineLayeringEnabled: true });
  expect(commands.handleUserReset).toHaveBeenCalledTimes(1);
  controller.handlePayload({ type: 'simulation_settings', closedLoopMotorsEnabled: false, lineLayeringEnabled: false });
  expect(toggles.closedLoopMotorsToggle.checked).toBe(false);
  expect(toggles.lineLayeringToggle.checked).toBe(false);
  expect(world.getResource('enableLayering')).toBe(false);
  expect(world.getResource('closedLoopMotorsEnabled')).toBe(false);
});

test('settings barrier waits for Rerun connection and preserves an existing recording', async () => {
  const world = new World();
  const recorder = new FlightRecorder({ world, WebSocketClass: Socket });
  world.setResource('flightRecorder', recorder);
  const controller = createExternalCommandController({ world, url: 'ws://bridge', WebSocketCtor: Socket });
  controller.connect();
  const bridge = Socket.last;
  bridge.open();
  controller.handlePayload({ type: 'simulation_settings', recordingUrl: 'ws://recording' });
  controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [] });
  await Promise.resolve();
  const recording = recorder.socket;
  expect(bridge.samples).toHaveLength(0);
  recording.open();
  expect(bridge.samples).toHaveLength(0);
  recording.dispatchEvent(new MessageEvent('message', { data: JSON.stringify({ type: 'ack' }) }));
  await new Promise(resolve => setTimeout(resolve, 0));
  expect(bridge.samples.at(-1)).toMatchObject({ requestId: 1, simulationSettings: { recording: true } });
  expect(recorder.extendedReference).toBe(true);
  const session = recorder.session;
  await recorder.ensureConnected('ws://recording');
  expect(recorder.socket).toBe(recording);
  expect(recorder.session).toBe(session);
  recorder.disconnect();
});

test('failed recorder connection releases physics backpressure', async () => {
  const recorder = new FlightRecorder({ world: new World(), WebSocketClass: Socket });
  const pending = recorder.ensureConnected('ws://unavailable', 10);
  await expect(pending).rejects.toThrow('timed out');
  expect(recorder.socket).toBeNull();
  expect(recorder.readyForStep()).toBe(true);
});

test('bridge commands, encoders and clock survive the optional Rerun receiver stopping or failing to open', async () => {
  const world = new World();
  const recorder = new FlightRecorder({ world, WebSocketClass: Socket, recordPhysics: false, nonFatal: true });
  recorder.extendedReference = true;
  world.setResource('flightRecorder', recorder);
  const pushExternalCommands = jest.fn(() => true);
  const controller = createExternalCommandController({ world, url: 'ws://bridge', WebSocketCtor: Socket,
    commands: { pushExternalCommands }, logger: { log: jest.fn(), warn: jest.fn() } });
  controller.connect();
  const bridge = Socket.last;
  bridge.open();

  const expectBridgeTraffic = requestId => {
    const command = { type: 'Move', B: 0.02 };
    const clockRequestId = requestId + 100;
    pushExternalCommands.mockClear();
    bridge.deliver({ type: 'command', command, session: 'bridge:1' });
    bridge.deliver({ type: 'encoder_request', requestId, axes: ['B'], session: 'bridge:1' });
    bridge.deliver({ type: 'encoder_request', requestId: clockRequestId, axes: [], session: 'bridge:1' });
    expect(pushExternalCommands).toHaveBeenCalledTimes(1);
    // The connection's origin travels with its first batch.
    expect(pushExternalCommands).toHaveBeenCalledWith(requestId === 1 ? [{ type: 'Rebase reference' }, command] : [command]);
    expect(bridge.samples.slice(-2)).toMatchObject([
      { type: 'encoder_response', requestId, axes: ['B'] },
      { type: 'encoder_response', requestId: clockRequestId, axes: [] },
    ]);
  };

  expectBridgeTraffic(1);
  recorder.connect();
  const receiver = Socket.last;
  receiver.open();
  receiver.deliver({ type: 'ack' });
  expectBridgeTraffic(2);
  recorder.flushEvents();
  expect(receiver.samples.at(-1).events.map(event => event.kind)).toEqual([
    'scene_context', 'external_payload_received', 'external_payload_received', 'encoder_response_sent',
  ]);

  receiver.close();
  expect(recorder.error).toBe('Flight recorder disconnected');
  expect(recorder.readyForStep()).toBe(true);
  expectBridgeTraffic(3);

  recorder.extendedReference = false;
  recorder.connect();
  expect(recorder.readyForStep()).toBe(false);
  Socket.last.dispatchEvent(new Event('error'));
  expect(recorder.error).toBe('Flight recorder connection error');
  expect(recorder.readyForStep()).toBe(true);
  await expect(recorder.drain()).rejects.toThrow('Flight recorder connection error');
  expectBridgeTraffic(4);
  Socket.last.close();
  expectBridgeTraffic(5);
});

test.each([
  ['hangprinter_3', 'hp3.usda'],
  ['hangprinter_4', 'hp4.usda'],
  ['skycam', 'four_high_anchors.usda'],
  ['cubecorners', 'cubecorners.usda'],
  ['slideprinter', 'slideprinter.usda'],
])('machine %s replaces other scenes before acknowledging settings', async (machineType, sourceKey) => {
  const world = new World();
  let finishLoading;
  let loadedKey = 'old-machine.usda';
  const machines = {
    getMachines: () => [{ sourceKey: loadedKey }],
    removeAllMachines: jest.fn(async () => {}),
    addCatalogMachine: jest.fn(() => new Promise(resolve => { finishLoading = resolve; })),
  };
  const controller = createExternalCommandController({ world, machines, url: 'ws://bridge', WebSocketCtor: Socket });
  controller.connect();
  const bridge = Socket.last;
  bridge.open();
  controller.handlePayload({ type: 'simulation_settings', machineType,
    closedLoopMotorsEnabled: true, lineLayeringEnabled: false, physicsSubsteps: 4 });
  controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [] });
  await new Promise(resolve => setTimeout(resolve, 0));
  expect(machines.removeAllMachines).toHaveBeenCalledTimes(1);
  expect(machines.addCatalogMachine).toHaveBeenCalledWith(sourceKey, { resetView: true });
  expect(bridge.samples).toHaveLength(0);
  loadedKey = sourceKey;
  world.clear(); // Loading a scene restores its default physics resources.
  world.setResource('closedLoopMotorsEnabled', false);
  finishLoading({});
  await new Promise(resolve => setTimeout(resolve, 0));
  expect(bridge.samples.at(-1).simulationSettings).toMatchObject({ machineType, settingsError: null,
    closedLoopMotorsEnabled: true, lineLayeringEnabled: false, physicsSubsteps: 4 });
  world.clear(); // Scene resets discard world resources, but preserve the selected machine list.
  controller.handlePayload({ type: 'encoder_request', requestId: 2, axes: [] });
  await new Promise(resolve => setTimeout(resolve, 0));
  expect(bridge.samples.at(-1).simulationSettings.machineType).toBe(machineType);
});

test('recorder shutdown drains pending events before disconnecting', async () => {
  const world = new World();
  const recorder = new FlightRecorder({ world, WebSocketClass: Socket });
  recorder.extendedReference = true;
  recorder.recordPhysics = false;
  recorder.connect();
  const socket = recorder.socket;
  socket.open();
  socket.dispatchEvent(new MessageEvent('message', { data: JSON.stringify({ type: 'ack' }) }));
  recorder.recordEvent('last_event', {});
  socket.dispatchEvent(new MessageEvent('message', { data: JSON.stringify({ type: 'recording_stop' }) }));
  expect(recorder.socket).toBe(socket);
  recorder.recordEvent('after_stop', {});
  const batch = socket.samples.find(sample => sample.type === 'autocal_event_batch');
  expect(batch.events.map(event => event.kind)).toEqual(['scene_context', 'last_event']);
  socket.dispatchEvent(new MessageEvent('message', { data: JSON.stringify({ type: 'event_ack', count: batch.events.length }) }));
  await new Promise(resolve => setTimeout(resolve, 15));
  expect(recorder.socket).toBeNull();
  expect(recorder.error).toBeNull();
});

test('browser substep menu and remote settings agree, reject invalid counts, and survive resets', () => {
  const world = new World();
  const listeners = {};
  const select = {
    options: [{ value: '1' }, { value: '4' }], value: '1',
    ownerDocument: { createElement: () => ({}) },
    add(option) { this.options.push(option); },
    addEventListener(type, handler) { listeners[type] = handler; },
  };
  const state = {};
  const flags = createFeatureFlagsController({ world, state, toggles: { physicsSubsteps: select } });
  flags.bindUi();
  expect(world.getResource('physicsSubsteps')).toBe(1);
  select.value = '4';
  listeners.change();
  expect(world.getResource('physicsSubsteps')).toBe(4);
  const controller = createExternalCommandController({ world, featureFlags: flags, url: 'ws://test', WebSocketCtor: Socket });
  controller.connect();
  Socket.last.open();
  controller.handlePayload({ type: 'simulation_settings', physicsSubsteps: 3 });
  expect(select.value).toBe('3');
  world.clear();
  controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [] });
  expect(Socket.last.samples.at(-1).simulationSettings.physicsSubsteps).toBe(3);
  for (const count of [0, -1, 1.5, 17, '4', null]) {
    controller.handlePayload({ type: 'simulation_settings', physicsSubsteps: count });
    controller.handlePayload({ type: 'encoder_request', requestId: 2, axes: [] });
    expect(Socket.last.samples.at(-1).simulationSettings.settingsError).toMatch('integer');
    expect(world.getResource('physicsSubsteps')).toBe(3);
  }
  controller.handlePayload({ type: 'simulation_settings', physicsSubsteps: 1 });
  expect(select.value).toBe('1');
});

test('a disconnected recorder cannot prevent the next collection from enabling closed loop', async () => {
  const world = new World();
  const recorder = new FlightRecorder({ world, WebSocketClass: Socket });
  recorder.extendedReference = true;
  world.setResource('flightRecorder', recorder);
  recorder.connect();
  recorder.socket.close();
  expect(recorder.error).toBe('Flight recorder disconnected');
  const controller = createExternalCommandController({ world, url: 'ws://bridge', WebSocketCtor: Socket,
    logger: { log: jest.fn(), warn: jest.fn() } });
  controller.connect();
  const bridge = Socket.last;
  bridge.open();
  controller.handlePayload({ type: 'simulation_settings', closedLoopMotorsEnabled: true });
  controller.handlePayload({ type: 'encoder_request', requestId: 1, axes: [] });
  expect(bridge.samples.at(-1).simulationSettings.closedLoopMotorsEnabled).toBe(true);
  expect(recorder.readyForStep()).toBe(true);

  // A requested new recording still waits for a real receiver acknowledgement.
  recorder.connect();
  recorder.socket.close();
  controller.handlePayload({ type: 'simulation_settings', closedLoopMotorsEnabled: true,
    recordingUrl: 'ws://new-recording' });
  controller.handlePayload({ type: 'encoder_request', requestId: 2, axes: [] });
  await Promise.resolve();
  recorder.socket.open();
  recorder.socket.dispatchEvent(new MessageEvent('message', { data: JSON.stringify({ type: 'ack' }) }));
  await new Promise(resolve => setTimeout(resolve, 0));
  expect(bridge.samples.at(-1)).toMatchObject({ requestId: 2,
    simulationSettings: { closedLoopMotorsEnabled: true, recording: true, recordingError: null } });
  recorder.disconnect();
});

test('layering edits during Finish ASAP leave flags and the UI unchanged', () => {
  const world = new World();
  let finishing = false;
  const toggle = { checked: true, addEventListener: jest.fn() };
  const rebake = jest.fn();
  const flags = createFeatureFlagsController({
    world, state: {}, toggles: { lineLayeringToggle: toggle },
    canChangeLineLayering: () => !finishing,
    onLineLayeringChanged: rebake,
  });
  const invalidate = jest.fn();
  world.setResource('cableSolverBackend', { invalidate });
  finishing = true;
  toggle.checked = false;
  expect(flags.setLineLayeringEnabledState(false, { fromToggle: true })).toBe(false);
  expect(toggle.checked).toBe(true);
  expect(flags.lineLayeringEnabled).toBe(true);
  expect(world.getResource('enableLayering')).toBe(true);
  expect(invalidate).not.toHaveBeenCalled();
  expect(rebake).not.toHaveBeenCalled();

  const commands = { handleUserReset: jest.fn() };
  const controller = createExternalCommandController({ world, featureFlags: flags, commands, url: 'ws://test', WebSocketCtor: Socket });
  controller.connect();
  Socket.last.open();
  controller.handlePayload({ type: 'simulation_settings', lineLayeringEnabled: false });
  controller.handlePayload({ type: 'encoder_request', requestId: 42, axes: [] });
  expect(Socket.last.samples.at(-1).simulationSettings.settingsError).toMatch('Finish ASAP');
  expect(world.getResource('enableLayering')).toBe(true);
  expect(commands.handleUserReset).not.toHaveBeenCalled();

  finishing = false;
  flags.setLineLayeringEnabledState(false, { fromToggle: true });
  expect(world.getResource('enableLayering')).toBe(false);
  expect(rebake).toHaveBeenCalledTimes(1);
});

test('the external command fallback resumes only for nonempty command batches', () => {
  const world = new World();
  const resume = jest.fn();
  const commands = { pushExternalCommands: jest.fn(() => true) };
  const controller = createExternalCommandController({
    world, commands, runtime: { resume }, logger: { info: jest.fn() },
  });

  for (const payload of [
    { type: 'reply', gcode: 'M105', reply: 'ok T:20.0 /0.0 B:20.0' },
    { type: 'reply', gcode: 'M114', reply: 'X:0.000 Y:0.000 Z:0.000' },
    { type: 'reply', reply: '' },
    { type: 'heartbeat', seq: 4 },
    {},
    [1, 2, 3],
    { type: 'command', command: null },
    { commands: [] },
    { commands: [null, false] },
    { type: 'position_trace_mode', enabled: true },
  ]) {
    controller.handlePayload(payload);
  }

  expect(resume).not.toHaveBeenCalled();
  expect(commands.pushExternalCommands).not.toHaveBeenCalled();

  controller.handlePayload({ type: 'command', command: { type: 'Move', B: 0.02 } });
  controller.handlePayload({ commands: [null, { type: 'Move', B: 0.04 }] });
  expect(commands.pushExternalCommands.mock.calls).toEqual([
    [[{ type: 'Move', B: 0.02 }]],
    [[{ type: 'Move', B: 0.04 }]],
  ]);
  expect(resume).toHaveBeenCalledTimes(2);
});
