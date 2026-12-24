import fs from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { createFeatureFlagsController } from '../../../hp-sim-3d/app/featureFlagsController.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { servoSpeedupFromSlider, sliderFromServoSpeedup, normalizeServoSpeedup, servoTrackingLabel }
  from '../../../hp-sim-3d/app/servo-tracking.js';

const hp4 = () => fs.readFileSync('public/usd_scenes/hp4.usda', 'utf8');
const optionSlot = world => {
  const backend = world.getResource('cableSolverBackend');
  backend.syncPaths?.(world);
  return backend.optionsRegion.data[20];
};

test('the servo tracking slider runs from the ODrive to perfect, monotonically', () => {
  const positions = [0, 0.25, 1, 2, 3, 3.25, 3.5];
  const speedups = positions.map(servoSpeedupFromSlider);
  expect(speedups[0]).toBe(1);
  expect(speedups.at(-1)).toBe(Infinity);
  for (let i = 1; i < speedups.length; i++) expect(speedups[i]).toBeGreaterThan(speedups[i - 1]);
  for (const s of speedups) expect(servoSpeedupFromSlider(sliderFromServoSpeedup(s))).toBeCloseTo(s, 9);
  expect(positions.map(p => servoTrackingLabel(servoSpeedupFromSlider(p))))
    .toEqual(['ODrive', '1.8× ODrive', '10× ODrive', '100× ODrive', '1000× ODrive', '1800× ODrive', 'Perfect']);
  expect(normalizeServoSpeedup('perfect')).toBe(Infinity);
  expect(() => normalizeServoSpeedup(0.5)).toThrow(RangeError);
});

test('closed-loop servos track perfectly unless asked otherwise, and the setting reaches the engine', () => {
  const perfect = createHeadlessWorld(hp4(), { closedLoopMotorsEnabled: true });
  const odrive = createHeadlessWorld(hp4(), { closedLoopMotorsEnabled: true, closedLoopServoSpeedup: 1 });
  try {
    expect(perfect.world.getResource('closedLoopServoSpeedup')).toBe(Infinity);
    for (let i = 0; i < 5; i++) { perfect.world.update(perfect.dt); odrive.world.update(odrive.dt); }
    expect(optionSlot(perfect.world)).toBe(Infinity);
    expect(optionSlot(odrive.world)).toBe(1);
    // The scene's servo drives reach the motors.
    const motor = odrive.world.getComponent(odrive.world.query([StepperMotorComponent])[0], StepperMotorComponent);
    expect(motor.servoTorqueConstant).toBeCloseTo(8.27 / 330, 5);
    expect(motor.servoVelocityLimit).toBeCloseTo(58 * 2 * Math.PI, 1);
  } finally {
    perfect.world.getResource('cableSolverBackend')?.dispose();
    odrive.world.getResource('cableSolverBackend')?.dispose();
  }
});

test('the Settings slider sets, labels and remembers servo tracking', () => {
  const { world } = createHeadlessWorld(hp4());
  const stored = new Map();
  const saved = globalThis.localStorage;
  globalThis.localStorage = { getItem: key => stored.get(key) ?? null, setItem: (key, value) => stored.set(key, value) };
  try {
    const listeners = {};
    const slider = { value: '3.5', addEventListener: (type, listener) => { listeners[type] = listener; }, setAttribute() {} };
    const label = { textContent: '' };
    const flags = createFeatureFlagsController({ world, state: {}, toggles: { servoTracking: slider, servoTrackingValue: label } });
    expect(label.textContent).toBe('Perfect');
    flags.bindUi();
    slider.value = '0';
    listeners.input();
    expect(world.getResource('closedLoopServoSpeedup')).toBe(1);
    expect(label.textContent).toBe('ODrive');
    expect(stored.get('hp-sim-3d.servoTracking')).toBe('1');
    // A new page starts where the last one left off.
    const next = createHeadlessWorld(hp4());
    try {
      const again = { value: '3.5', addEventListener() {}, setAttribute() {} };
      createFeatureFlagsController({ world: next.world, state: {}, toggles: { servoTracking: again, servoTrackingValue: { textContent: '' } } }).bindUi();
      expect(next.world.getResource('closedLoopServoSpeedup')).toBe(1);
      expect(again.value).toBe('0');
    } finally {
      next.world.getResource('cableSolverBackend')?.dispose();
    }
    slider.value = '3.5';
    listeners.input();
    expect(stored.get('hp-sim-3d.servoTracking')).toBe('perfect');
  } finally {
    globalThis.localStorage = saved;
    world.getResource('cableSolverBackend')?.dispose();
  }
});
