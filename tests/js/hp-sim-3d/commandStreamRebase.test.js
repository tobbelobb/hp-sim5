import { readFileSync } from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { createExternalCommandController } from '../../../hp-sim-3d/app/externalCommandSocket.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';

jest.mock('three/addons/controls/OrbitControls.js', () => ({ OrbitControls: class {} }));

class Socket extends EventTarget {
  static OPEN = 1;
  readyState = 0;
  constructor(url) { super(); this.url = url; Socket.last = this; }
  send() {}
  close() { this.readyState = 3; this.dispatchEvent(new Event('close')); }
  open() { this.readyState = 1; this.dispatchEvent(new Event('open')); }
}

test('only a reset starts the next collector session, whose first move counts from the current targets', () => {
  jest.useFakeTimers();
  try {
    const { world, remote, dt } = createHeadlessWorld(readFileSync('public/usd_scenes/hp3.usda', 'utf8'));
    const sent = [];
    class RecordingSocket extends Socket {
      send(value) { sent.push(JSON.parse(value)); }
    }
    const controller = createExternalCommandController({
      world, url: 'ws://bridge', WebSocketCtor: RecordingSocket, logger: { info() {}, log() {}, warn() {} },
      commands: {
        getRemoteSystem: () => remote,
        pushExternalCommands(batch) { batch.forEach(c => remote.addCommand(c)); return true; },
        handleUserReset() { remote.clearPlaybackState(); return true; },
      },
    });
    const drain = () => { while (remote.getQueueLength() > 0) world.update(dt); };
    remote._ensureAxisMapping(world);
    const stepper = world.getComponent(remote.axisToEntity.B[0], StepperMotorComponent);
    const other = world.getComponent(remote.axisToEntity.A[0], StepperMotorComponent);
    const target = () => stepper.commandedAngle - stepper.deltaAngle;
    const otherTarget = () => other.commandedAngle - other.deltaAngle;
    const start = target();
    const otherStart = otherTarget();

    controller.connect();
    Socket.last.open();
    controller.handlePayload({ type: 'command', command: { type: 'Move', B: 25 }, session: 'first:1' });
    drain();
    expect(target()).toBeCloseTo(start + 25, 12);

    // The next collector's bridge may not take over the world without a reset.
    Socket.last.close();
    jest.runOnlyPendingTimers();
    Socket.last.open();
    controller.handlePayload({ type: 'command', command: { type: 'Move', B: -3 }, session: 'next:1' });
    drain();
    expect(target()).toBeCloseTo(start + 25, 12);
    expect(sent.at(-1)).toEqual(expect.objectContaining({ type: 'motion_session_invalidated', reason: 'session_not_established' }));

    // After its reset it counts from zero again, and its first move reaches its full
    // target: no jump back by 25 rad.
    controller.handlePayload({ type: 'reset', session: 'next:1' });
    expect(sent.at(-1)).toEqual(expect.objectContaining({ type: 'reset_ack', session: 'next:1' }));
    controller.handlePayload({ type: 'command', command: { type: 'Move', B: -3 }, session: 'next:1' });
    drain();
    expect(target()).toBeCloseTo(start + 22, 12);
    expect(otherTarget()).toBeCloseTo(otherStart, 12);
    // An axis that first moves later moves by its full amount too.
    controller.handlePayload({ type: 'command', command: { type: 'Move', A: 0.5 }, session: 'next:1' });
    drain();
    expect(otherTarget()).toBeCloseTo(otherStart + 0.5, 12);
  } finally {
    jest.useRealTimers();
  }
});

test('a world change the session requests keeps its sender\'s count, queued motion included: the next move moves by its own amount', async () => {
  const { world, remote, dt } = createHeadlessWorld(readFileSync('public/usd_scenes/hp4.usda', 'utf8'));
  try {
    remote._ensureAxisMapping(world);
    const steppers = remote.axisToEntity.B.map(entity => world.getComponent(entity, StepperMotorComponent));
    const target = () => steppers[0].commandedAngle - steppers[0].deltaAngle;
    const drain = () => { while (remote.getQueueLength() > 0) world.update(dt); };
    // Toggling layering rebuilds the scene: fresh motors at their initial targets.
    const rebuild = () => {
      remote.clearPlaybackState();
      for (const stepper of steppers) Object.assign(stepper, { commandedAngle: 0, deltaAngle: 0 });
      remote.resetAxisMapping();
    };
    const featureFlags = { lineLayeringEnabled: false, setLineLayeringEnabledState(on) { this.lineLayeringEnabled = on; } };
    const controller = createExternalCommandController({
      world, featureFlags, url: 'ws://bridge', WebSocketCtor: Socket, logger: { info() {}, log() {}, warn() {} },
      commands: {
        getRemoteSystem: () => remote,
        pushExternalCommands(batch) { batch.forEach(c => remote.addCommand(c)); return true; },
        handleUserReset: rebuild,
      },
    });
    controller.connect();
    Socket.last.open();
    const start = target();

    await controller.handlePayload({ type: 'command', command: { type: 'Move', B: 20 }, session: 's:1' });
    drain();
    expect(target()).toBeCloseTo(start + 20, 12);
    // Sent but still queued when the world changes.
    await controller.handlePayload({ type: 'command', command: { type: 'Move', B: 25 }, session: 's:1' });
    expect(target()).toBeCloseTo(start + 20, 12);
    await controller.handlePayload({ type: 'simulation_settings', lineLayeringEnabled: true, session: 's:1' });
    expect(target()).toBe(0);
    await controller.handlePayload({ type: 'command', command: { type: 'Move', B: 27 }, session: 's:1' });
    drain();
    expect(target()).toBeCloseTo(2, 12);
  } finally {
    world.getResource('cableSolverBackend')?.dispose();
  }
});
