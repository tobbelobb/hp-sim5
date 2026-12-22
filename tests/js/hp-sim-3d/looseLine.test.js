import { MAX_DRAPE_POINTS } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { MovingLines } from '../../../src/js/cable_joints_3d/loose_line.js';
import { depth, distance, surfaces, v } from './lineSurfaces.js';

const FRAME = 1 / 60;

// A line from a carriage above the bed to a low guide outside it.
function machine({ carriage = v(.25, -.15, .1), guide = v(2.1, .6, -.09), slack = .3, start = 5, on = surfaces } = {}) {
  const lines = new MovingLines();
  const joint = { entityA: 3, entityB: 4, attachmentPointA_world: carriage, attachmentPointB_world: guide, restLength: distance(carriage, guide) + slack };
  const state = { joint, start, time: 0 };
  const xyz = new Float32Array(MAX_DRAPE_POINTS * 3), lengths = new Float32Array(MAX_DRAPE_POINTS);
  state.frame = (elapsed = FRAME) => {
    state.time += elapsed;
    lines.advance(joint, state.start, state.time, on, 20000, state.force ?? 0);
    const line = lines.get(joint);
    if (!line) return null;
    const count = line.write(xyz, lengths, on);
    expect(count).toBeLessThanOrEqual(MAX_DRAPE_POINTS);
    const points = Array.from({ length: count }, (_, i) => v(xyz[i*3], xyz[i*3+1], xyz[i*3+2]));
    return { points, lengths: Array.from(lengths.subarray(0, count)), drawn: points.slice(1).reduce((sum, p, i) => sum + distance(p, points[i]), 0) };
  };
  return state;
}

// The point a given length of line before the far end, which stays in place.
function fromGuide({ points, lengths }, back) {
  const at = lengths.at(-1) - back, i = Math.max(1, lengths.findIndex(l => l >= at));
  const t = (at - lengths[i-1]) / (lengths[i] - lengths[i-1] || 1);
  return v(...['x', 'y', 'z'].map(c => points[i-1][c] + (points[i][c] - points[i-1][c]) * t));
}

test.each([.02, .1, .3, 1, 3])('with %s m of slack a line keeps its length and stays out of the bed and the floor, still or dragged', slack => {
  const m = machine({ slack });
  for (let i = 0; i < 90; ++i) {
    const t = Math.max(0, i - 20) * FRAME;
    m.joint.attachmentPointA_world = v(.25 - .2 * Math.sin(3 * t), -.15 + .15 * Math.sin(5 * t), .1);
    m.joint.restLength = Math.max(m.joint.restLength, distance(m.joint.attachmentPointA_world, m.joint.attachmentPointB_world) + .02);
    const now = m.frame();
    expect(distance(now.points[0], m.joint.attachmentPointA_world)).toBeLessThan(1e-4);
    expect(distance(now.points.at(-1), m.joint.attachmentPointB_world)).toBeLessThan(1e-4);
    expect(depth(now.points)).toBeLessThan(.0005);
    expect(Math.abs(now.drawn / m.joint.restLength - 1)).toBeLessThan(.015);
  }
});

test('a line at rest does not move at all, and a paused one is drawn the same', () => {
  const m = machine();
  for (let i = 0; i < 180; ++i) m.frame();
  const before = m.frame();
  for (let i = 0; i < 30; ++i) m.frame();
  expect(m.frame()).toEqual(before);
  m.joint.attachmentPointA_world = v(.1, -.15, .1);
  const moving = m.frame();
  expect(m.frame(0)).toEqual(moving);
  // Moving an end by hand while paused takes the line along.
  m.joint.attachmentPointA_world = v(.12, -.15, .1);
  expect(distance(m.frame(0).points[0], v(.12, -.15, .1))).toBeLessThan(1e-4);
});

test('a line stays smooth while it grows to many times its length', () => {
  const m = machine({ slack: .05 }), length = m.joint.restLength;
  let before = null;
  for (let i = 0; i < 600; ++i) {
    m.start = 5 - i * .01;
    m.joint.restLength = length + i * .01;
    const now = m.frame();
    expect(Math.abs(now.drawn / m.joint.restLength - 1)).toBeLessThan(.05);
    expect(depth(now.points)).toBeLessThan(.0005);
    if (before) expect(distance(fromGuide(now, .5), fromGuide(before, .5))).toBeLessThan(.02);
    before = now;
  }
});

test('what lies on the floor stays there while the carriage moves about above the bed', () => {
  const m = machine();
  for (let i = 0; i < 180; ++i) m.frame();
  const before = m.frame(), near = v(.25, -.15, .1);
  let carriageMoved = 0, floorMoved = 0;
  for (let i = 0; i < 240; ++i) {
    m.joint.attachmentPointA_world = v(near.x + .08 * Math.sin(i * .05), near.y + .08 * Math.sin(i * .08), near.z);
    const now = m.frame();
    carriageMoved = Math.max(carriageMoved, distance(now.points[0], near));
    for (const back of [.2, .4, .6, .8]) floorMoved = Math.max(floorMoved, distance(fromGuide(now, back), fromGuide(before, back)));
  }
  expect(carriageMoved).toBeGreaterThan(.08);
  expect(floorMoved).toBeLessThan(.001);
});

test('a line moves smoothly while it is paid out and wound in, whatever the frame rate', () => {
  for (const frames of [[1/60], [1/144], [.01, .033, .016, .05]]) {
    const m = machine({ slack: .1 }), length = m.joint.restLength;
    let before = null;
    for (let i = 0; m.time < 4; ++i) {
      const elapsed = frames[i % frames.length], paid = .25 * Math.sin(m.time * 1.5) ** 2;
      m.start = 5 - paid;
      m.joint.restLength = length + paid;
      const now = m.frame(elapsed);
      // Nothing is thrown around: the winch runs at up to .4 m/s here.
      for (let back = .1; before && back < 2; back += .1) {
        expect(distance(fromGuide(now, back), fromGuide(before, back))).toBeLessThan(.004 + 1.2 * elapsed);
      }
      before = now;
    }
  }
});

test('a loose line that is drawn tight and let out again never jumps', () => {
  const m = machine({ slack: .1 }), { attachmentPointA_world: a, attachmentPointB_world: b } = m.joint, taut = distance(a, b);
  let before = m.frame(), drop = 0;
  for (let i = 0; i < 240; ++i) {
    const tight = i > 30 && i < 120;
    m.joint.restLength = taut + (tight ? 0 : .1);
    m.force = tight ? 5 : 0;
    const now = m.frame();
    // A falling line reaches about 1 m/s here, which is 17 mm per picture.
    for (const share of [.25, .5, .75]) {
      const at = line => fromGuide(line, line.lengths.at(-1) * share);
      expect(distance(at(now), at(before))).toBeLessThan(.025);
      if (i === 119) drop = Math.max(drop, distance(at(now), v(...['x', 'y', 'z'].map(c => b[c] + (a[c] - b[c]) * share))));
    }
    // It may cut the edge of the bed a little while one shape gives way to the other.
    expect(depth(now.points)).toBeLessThan(.006);
    before = now;
  }
  expect(drop).toBeLessThan(.002);
});

test('a line between ends above each other hangs in a loop, then piles up on the bed', () => {
  const loop = machine({ carriage: v(.1, .1, 2), guide: v(.1, .1, 1), slack: .6 }).frame();
  const lowest = Math.min(...loop.points.map(p => p.z));
  expect(lowest).toBeGreaterThan(.68);
  expect(lowest).toBeLessThan(.78);
  const piled = machine({ carriage: v(.1, .1, 2), guide: v(.1, .1, 1), slack: 3.5 }).frame();
  expect(depth(piled.points)).toBeLessThan(1e-6);
  expect(piled.points.every(p => Math.hypot(p.x - .1, p.y - .1) < .8)).toBe(true);
});

test('jumping about in a recording keeps the line whole', () => {
  const m = machine();
  m.frame();
  for (const [elapsed, x] of [[600, -.3], [-500, .5], [2, 0], [-1, .3]]) {
    m.joint.attachmentPointA_world = v(x, -.15, .1);
    m.joint.restLength = distance(m.joint.attachmentPointA_world, m.joint.attachmentPointB_world) + .2;
    const now = m.frame(elapsed);
    expect(depth(now.points)).toBeLessThan(.0005);
    for (let i = 0; i < 60; ++i) m.frame();
    expect(Math.abs(m.frame().drawn - m.joint.restLength)).toBeLessThan(.03);
  }
});
