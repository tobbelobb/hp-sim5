import { jest } from '@jest/globals';
import { PerspectiveCamera, Vector3 } from 'three';
import { FIELDS, MotorMixer } from '../../../hp-sim-3d/app/sound/motorMixer.js';
import { createMotorSound, hearFrom } from '../../../hp-sim-3d/app/sound/motorSound.js';
import { StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { World, PositionComponent } from '../../../src/js/cable_joints_3d/ecs.js';

const RATE = 48000, BLOCK = 128, DT = .002;

function seeded(seed = 1) {
  return () => {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    return seed / 2 ** 32;
  };
}

// Plays `motion(step)`, an array of [rev/s, load, slips] per motor, sent 60 times a second.
function play(motion, seconds, { motors = 1, pace = 1, places = null, push = 6 } = {}) {
  const mixer = new MotorMixer(RATE, seeded());
  mixer.configure(Array(motors).fill(50));
  const blocks = Math.floor(seconds * RATE / BLOCK);
  const left = new Float32Array(blocks * BLOCK), right = new Float32Array(blocks * BLOCK);
  let sent = 0;
  for (let b = 0; b < blocks; ++b) {
    if (b % push === 0) {
      const values = [];
      for (; sent * DT < b * BLOCK / RATE * pace; ++sent) values.push(...motion(sent).flat());
      if (values.length) mixer.push(Float32Array.from(values));
      if (places) mixer.place(places);
    }
    mixer.render(left.subarray(b * BLOCK, (b + 1) * BLOCK), right.subarray(b * BLOCK, (b + 1) * BLOCK));
  }
  return { left, right, mixer };
}

const level = (x, from = 0, to = x.length / RATE) => {
  const part = x.subarray(from * RATE, to * RATE);
  return Math.sqrt(part.reduce((sum, v) => sum + v * v, 0) / part.length);
};

// Strength of one frequency.
function tone(x, frequency, from, to) {
  let re = 0, im = 0;
  for (let i = from * RATE; i < to * RATE; ++i) {
    const w = .5 - .5 * Math.cos(2 * Math.PI * (i - from * RATE) / ((to - from) * RATE));
    re += w * x[i] * Math.cos(2 * Math.PI * frequency * i / RATE);
    im += w * x[i] * Math.sin(2 * Math.PI * frequency * i / RATE);
  }
  return Math.hypot(re, im) / ((to - from) * RATE);
}

test('the pitch is the electrical frequency of the shaft, in either direction and at any playback speed', () => {
  for (const [speed, pace] of [[1.2, 1], [-1.2, 1], [1.2, 4], [1.2, .25]]) {
    const { left } = play(() => [[speed, .3, 0]], 1.4, { pace });
    // 50 electrical cycles a turn. The fourth harmonic is a step motor's full-step rate.
    expect(tone(left, 240, .4, 1.4)).toBeGreaterThan(20 * tone(left, 270, .4, 1.4));
  }
});

test('steady motion repeats each shaft turn without a bed of noise', () => {
  const { left } = play(() => [[1, .5, 0]], 1.8);
  const turn = left.slice(.5 * RATE, .75 * RATE);
  const residual = turn.map((sample, i) => sample - left[1.5 * RATE + i]);
  expect(level(residual)).toBeLessThan(.001 * level(turn));
});

test('a motor at rest is silent, and sound stops soon after the steps do', () => {
  expect(level(play(() => [[0, .5, 0]], .5).left)).toBeLessThan(1e-6);
  const { left, mixer } = play(() => [[1, .3, 0]], .6);
  expect(level(left, .4, .6)).toBeGreaterThan(.02);
  const l = new Float32Array(BLOCK), r = new Float32Array(BLOCK);
  let more = 0;
  while (mixer.render(l, r)) more += BLOCK / RATE;
  expect(more).toBeLessThan(.3);
});

test('a slip is heard over running motors, and also from a motor that stands still', () => {
  const at = Math.round(.7 / DT);
  const { left } = play(step => [[1, .3, 0], [0, .9, step === at ? 1 : 0]], 1.2, { motors: 2 });
  expect(level(left, .73, .78)).toBeGreaterThan(1.3 * level(left, .55, .7));
  const alone = play(step => [[0, .9, step === at ? 1 : 0]], 1.2).left;
  expect(level(alone, .3, .7)).toBeLessThan(1e-6);
  expect(level(alone, .73, .78)).toBeGreaterThan(.02);
});

test('extreme input stays finite and inside full scale', () => {
  const random = seeded(7);
  const { left, right } = play(() => Array.from({ length: 5 }, () => [80 * (random() - .5), 2 * random(), 6 * random()]), 1, { motors: 5 });
  for (const channel of [left, right]) expect(channel.every(v => Math.abs(v) <= 1)).toBe(true);
});

test('each motor is heard from where it is in the picture', () => {
  const camera = new PerspectiveCamera(45, 1.6, .01, 100);
  camera.position.set(0, 0, 5);
  camera.updateMatrixWorld();
  const scratch = new Vector3();
  const edge = 5 * Math.tan(22.5 * Math.PI / 180) * 1.6;
  const hear = (x, z = 0) => hearFrom(camera, { x, y: 0, z }, scratch);
  expect(hear(0)).toEqual({ gain: 1, pan: 0 });
  expect(hear(-edge).pan).toBeCloseTo(-.85);
  expect(hear(edge).pan).toBeCloseTo(.85);
  expect(hear(0, 4.5).gain).toBeGreaterThan(1.8);

  const { left, right } = play(() => [[1, .3, 0]], .8, { places: Float32Array.from([1, -.85]) });
  expect(level(left, .4)).toBeGreaterThan(2.5 * level(right, .4));
});

test('the page reads commanded speed, load and new slips, and is idle while off', async () => {
  const posts = [];
  const context = {
    state: 'suspended', currentTime: 0, destination: {}, audioWorklet: { addModule: async () => {} },
    resume: jest.fn(async () => { context.state = 'running'; }), suspend: jest.fn(async () => { context.state = 'suspended'; }),
  };
  const gain = { connect() {}, gain: { setTargetAtTime: jest.fn() } };
  const window = {
    AudioContext: function () { return context; },
    GainNode: function () { return gain; },
    AudioWorkletNode: function () { return { connect: to => to, port: { postMessage: message => posts.push(message) } }; },
    localStorage: { getItem: () => null, setItem: jest.fn() },
  };
  const slider = { value: 0, addEventListener(name, fn) { this[name] = fn; } }, readout = {};
  const world = new World();
  const id = world.createEntity(), stepper = new StepperMotorComponent();
  world.addComponent(id, stepper);
  world.addComponent(id, new PositionComponent(0, 0, 0));
  const sound = createMotorSound({
    document: { addEventListener() {} }, window, world, slider, readout, loadWorklet: async () => 'worklet.js',
  });
  sound.bindUi();
  sound.sample(world, DT);
  expect(readout.textContent).toBe('Off');
  slider.value = '50';
  slider.input();
  await new Promise(resolve => setTimeout(resolve));
  expect(context.state).toBe('running');
  expect(window.localStorage.setItem).toHaveBeenCalledWith('hp-sim-3d.motorVolume', 50);
  expect(readout.textContent).toBe('50%');

  sound.sample(world, DT); // Only sets the starting point.
  stepper.commandedAngle = 2 * Math.PI * DT;
  stepper.driveTorque = -.25;
  stepper.missedSteps = 2;
  sound.sample(world, DT);
  // Rebasing the reference moves both angles. The motor stands still.
  stepper.commandedAngle += 5;
  stepper.deltaAngle += 5;
  sound.sample(world, DT);
  await Promise.resolve();
  expect(posts[0]).toEqual({ polePairs: [50] });
  const { steps } = posts[1];
  expect(steps).toHaveLength(2 * FIELDS);
  [1, .5, 2, 0, .5, 0].forEach((value, i) => expect(steps[i]).toBeCloseTo(value, 5));

  slider.value = '0';
  slider.input();
  expect(gain.gain.setTargetAtTime.mock.lastCall[0]).toBe(0);
  sound.sample(world, DT);
  await Promise.resolve();
  expect(posts).toHaveLength(2);
});
