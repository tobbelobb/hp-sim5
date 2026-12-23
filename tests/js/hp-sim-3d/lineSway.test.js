import { MAX_DRAPE_POINTS } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { MovingLines } from '../../../src/js/cable_joints_3d/loose_line.js';
import { hangingTension } from '../../../src/js/cable_joints_3d/line_sway.js';
import { distance, surfaces, v } from './lineSurfaces.js';

const EA = 20000, WEIGHT = .00062 * 9.81; // N/m

// Where the middle of a line is drawn, seen from halfway between its ends, in
// each picture. `at` gives { slack, force, a } at a time.
function middles(span, at, { seconds = 1, fps = 60 } = {}) {
  const lines = new MovingLines(), xyz = new Float32Array(3 * MAX_DRAPE_POINTS), lengths = new Float32Array(MAX_DRAPE_POINTS);
  const joint = { entityA: 1, entityB: 2, attachmentPointB_world: v(1 + span, 0, .5) };
  return Array.from({ length: Math.round(seconds * fps) }, (_, i) => {
    const { slack = 0, force = 0, a = v(1, 0, .5) } = at(i / fps, i), b = joint.attachmentPointB_world;
    joint.attachmentPointA_world = a;
    joint.restLength = distance(a, b) + slack;
    lines.advance(joint, 0, i / fps, surfaces, EA, force);
    const count = lines.get(joint).write(xyz, lengths, surfaces), half = lengths[count-1] / 2;
    let k = 1;
    while (k < count - 1 && lengths[k] < half) ++k;
    const t = (half - lengths[k-1]) / (lengths[k] - lengths[k-1] || 1);
    return v(...['x', 'y', 'z'].map((c, n) => xyz[3*k-3+n] * (1 - t) + xyz[3*k+n] * t - (a[c] + b[c]) / 2));
  });
}
const steps = path => path.slice(1).map((p, i) => distance(p, path[i]));

test('slack that flickers at a winch does not shake the line', () => {
  const flicker = (_, i) => i % 7 < 3 ? { slack: .0045 } : { force: 1.5 };
  const path = middles(.53, flicker, { seconds: 3 });
  // Drawn as reported, it would jump 30 mm.
  expect(Math.max(...steps(path))).toBeLessThan(.003);
});

test('a line that gets some slack sinks softly to where it hangs', () => {
  const path = middles(2, t => t < .5 ? { force: 2 } : { slack: .004 }, { seconds: 2 });
  const sag = path.map(p => -p.z), moves = steps(path);
  expect(sag[29]).toBeLessThan(.002);
  expect(moves[29]).toBeLessThan(.001);
  expect(Math.max(...moves)).toBeLessThan(.004);
  expect(sag.at(-1)).toBeCloseTo(Math.sqrt(3 / 8 * 2 * .004), 2);
});

test.each([[2, 1], [2, .5], [1.5, 1]])('a line of %s m at %s N rings at its own pitch when an end jerks, and dies out', (span, force) => {
  const fps = 240, moved = t => .3 * Math.max(0, Math.min(t, .7) - .5);
  const y = middles(span, t => ({ force, a: v(1, moved(t), .5) }), { seconds: 4, fps }).map(p => p.y);
  const ringing = y.slice(.7 * fps, 1.4 * fps);
  const rising = ringing.flatMap((value, i) => i && ringing[i-1] < 0 && value >= 0 ? i - value / (value - ringing[i-1]) : []);
  const pitch = fps * (rising.length - 1) / (rising.at(-1) - rising[0]);
  const expected = Math.sqrt(hangingTension(force, EA, WEIGHT * span) / .00062) / (2 * span);
  expect(pitch / expected).toBeGreaterThan(.95);
  expect(pitch / expected).toBeLessThan(1.05);
  expect(Math.max(...ringing)).toBeGreaterThan(.001);
  expect(Math.max(...y.map(Math.abs))).toBeLessThanOrEqual(.002 * span + 1e-6);
  expect(Math.max(...y.slice(3 * fps).map(Math.abs))).toBeLessThan(1e-4);
});

test('going back in time to when a line was tight shows it tight, and a paused one keeps still', () => {
  const lines = new MovingLines(), xyz = new Float32Array(3 * MAX_DRAPE_POINTS), lengths = new Float32Array(MAX_DRAPE_POINTS);
  const joint = { entityA: 1, entityB: 2, attachmentPointA_world: v(1, 0, .5), attachmentPointB_world: v(2, 0, .5) };
  const show = (time, slack, stiffness = EA) => {
    joint.restLength = 1 + slack;
    lines.advance(joint, 0, time, surfaces, stiffness, 0);
    return Array.from(xyz.subarray(0, 3 * lines.get(joint).write(xyz, lengths, surfaces)));
  };
  const lowest = points => Math.min(...points.filter((_, i) => i % 3 === 2));
  for (let i = 0; i < 60; ++i) show(i / 60, .02);
  expect(lowest(show(1, .02))).toBeLessThan(.45);
  expect(lowest(show(.99, 0))).toBeGreaterThan(.497); // Its own weight
  const paused = show(.99, .01);
  expect(show(.99, .01)).toEqual(paused);
  expect(show(.99, .01)).toEqual(paused);
  // Whatever a scene says about its lines
  expect(show(2, 0, 0).every(Number.isFinite)).toBe(true);
});

// LooseLine starts from what a swaying line drew.
test('a tight line nearly straight up is drawn with its length', () => {
  const lines = new MovingLines(), xyz = new Float32Array(3 * MAX_DRAPE_POINTS), lengths = new Float32Array(MAX_DRAPE_POINTS);
  const joint = { entityA: 1, entityB: 2, attachmentPointA_world: v(1, 0, -.1), attachmentPointB_world: v(1.00001, 0, 1.9), restLength: 2 };
  lines.advance(joint, 0, 0, surfaces, 10000, 0);
  const count = lines.get(joint).write(xyz, lengths, surfaces);
  expect(lengths[count - 1]).toBeCloseTo(2, 5);
});
