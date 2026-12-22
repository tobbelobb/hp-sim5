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

// Plays `motion(step)`, an array of [rev/s, load] per motor, sent 60 times a second.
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
    const { left } = play(() => [[speed, .3]], 1.4, { pace });
    // 50 electrical cycles a turn. The fourth harmonic is a step motor's full-step rate.
    expect(tone(left, 240, .4, 1.4)).toBeGreaterThan(20 * tone(left, 270, .4, 1.4));
  }
});

test('steady motion repeats each shaft turn without a bed of noise', () => {
  const { left } = play(() => [[1, .5]], 1.8);
  const turn = left.slice(.5 * RATE, .75 * RATE);
  const residual = turn.map((sample, i) => sample - left[1.5 * RATE + i]);
  expect(level(residual)).toBeLessThan(.001 * level(turn));
});

test('a motor at rest is silent, and sound stops soon after the steps do', () => {
  expect(level(play(() => [[0, .5]], .5).left)).toBeLessThan(1e-6);
  const { left, mixer } = play(() => [[1, .3]], .6);
  expect(level(left, .4, .6)).toBeGreaterThan(.02);
  const l = new Float32Array(BLOCK), r = new Float32Array(BLOCK);
  let more = 0;
  while (mixer.render(l, r)) more += BLOCK / RATE;
  expect(more).toBeLessThan(.3);
});

test('extreme input stays finite and inside full scale', () => {
  const random = seeded(7);
  const { left, right } = play(() => Array.from({ length: 5 }, () => [80 * (random() - .5), 2 * random()]), 1, { motors: 5 });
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

  const { left, right } = play(() => [[1, .3]], .8, { places: Float32Array.from([1, -.85]) });
  expect(level(left, .4)).toBeGreaterThan(2.5 * level(right, .4));
});

// A page with one motor and a stand-in for the browser's audio.
async function openPage({ hidden = false } = {}) {
  const posts = [], spoken = [], pans = [];
  const context = {
    state: 'suspended', currentTime: 0, destination: {}, audioWorklet: { addModule: async () => {} },
    decodeAudioData: async () => ({ duration: .8 }),
    resume: jest.fn(async () => { context.state = 'running'; }), suspend: jest.fn(async () => { context.state = 'suspended'; }),
  };
  const gains = [];
  const node = fields => ({ connect: to => to, ...fields });
  const window = {
    AudioContext: function () { return context; },
    GainNode: function () { gains.push(node({ gain: { setTargetAtTime: jest.fn() } })); return gains.at(-1); },
    StereoPannerNode: function (_, { pan }) { return node({ pan }); },
    AudioBufferSourceNode: function () {
      return node({ connect: to => { pans.push(to.pan); return to; }, start: at => spoken.push(at) });
    },
    AudioWorkletNode: function () { return node({ port: { postMessage: message => posts.push(message) } }); },
    fetch: async () => ({ arrayBuffer: async () => new ArrayBuffer(8) }),
    localStorage: { getItem: () => null, setItem: jest.fn() },
  };
  const slider = { value: 0, addEventListener(name, fn) { this[name] = fn; } }, readout = {};
  const document = { hidden, addEventListener(name, fn) { this[name] = fn; } };
  const world = new World();
  const id = world.createEntity(), stepper = new StepperMotorComponent();
  world.addComponent(id, stepper);
  world.addComponent(id, new PositionComponent(1, 0, 0));
  const sound = createMotorSound({
    document, window, world, slider, readout, loadWorklet: async () => 'worklet.js', loadSpeech: async () => 'speech.wav',
  });
  sound.bindUi();
  const turnTo = async volume => {
    slider.value = volume;
    slider.input();
    await new Promise(resolve => setTimeout(resolve));
  };
  return { posts, spoken, pans, context, gains, window, slider, readout, document, world, stepper, sound, turnTo };
}

test('the page reads commanded speed and load, and is idle while off', async () => {
  const { posts, context, gains, window, readout, world, stepper, sound, turnTo } = await openPage();
  sound.sample(world, DT);
  expect(readout.textContent).toBe('Off');
  await turnTo('50');
  expect(context.state).toBe('running');
  expect(window.localStorage.setItem).toHaveBeenCalledWith('hp-sim-3d.motorVolume', 50);
  expect(readout.textContent).toBe('50%');

  sound.sample(world, DT); // Only sets the starting point.
  stepper.commandedAngle = 2 * Math.PI * DT;
  stepper.driveTorque = -.25;
  sound.sample(world, DT);
  // Rebasing the reference moves both angles. The motor stands still.
  stepper.commandedAngle += 5;
  stepper.deltaAngle += 5;
  sound.sample(world, DT);
  await Promise.resolve();
  expect(posts[0]).toEqual({ polePairs: [50] });
  const { steps } = posts[1];
  expect(steps).toHaveLength(2 * FIELDS);
  [1, .5, 0, .5].forEach((value, i) => expect(steps[i]).toBeCloseTo(value, 5));

  await turnTo('0');
  expect(gains[0].gain.setTargetAtTime.mock.lastCall[0]).toBe(0);
  sound.sample(world, DT);
  await Promise.resolve();
  expect(posts).toHaveLength(2);
});

test('the voice reports slips at the pace of the listener, also when the motors are silent', async () => {
  const { posts, spoken, pans, context, world, stepper, sound, turnTo } = await openPage();
  const camera = new PerspectiveCamera(45, 1.6, .01, 100);
  camera.position.set(0, 0, 5);
  camera.updateMatrixWorld();
  world.setResource('renderSystem', { camera });
  stepper.missedSteps = 3; // From before anyone listened.
  await turnTo('50');
  sound.sample(world, DT);
  expect(spoken).toEqual([]);

  // Ten seconds of a stalled motor, however many simulated steps go into them.
  for (let frame = 0; frame < 600; ++frame) {
    context.currentTime = frame / 60;
    for (let step = 0; step < 20; ++step) {
      stepper.missedSteps += 1;
      sound.sample(world, DT, { hum: false });
    }
  }
  expect(spoken).toHaveLength(4);
  spoken.slice(1).forEach((at, i) => expect(at - spoken[i]).toBeGreaterThan(2.7));
  expect(pans[0]).toBeGreaterThan(.1);
  await Promise.resolve();
  expect(posts).toEqual([{ polePairs: [50] }]);

  // A reset counter is not a slip.
  context.currentTime = 20;
  stepper.missedSteps = 0;
  sound.sample(world, DT);
  expect(spoken).toHaveLength(4);
});

test('sound starts and goes on in a hidden tab', async () => {
  const { context, document, turnTo } = await openPage({ hidden: true });
  await turnTo('50');
  expect(context.state).toBe('running');
  document.visibilitychange();
  expect(context.suspend).not.toHaveBeenCalled();
});
