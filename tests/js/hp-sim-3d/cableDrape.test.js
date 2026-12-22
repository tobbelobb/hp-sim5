import { MAX_DRAPE_POINTS, writeDrapedCable } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { writeSlackCablePositions } from '../../../src/js/cable_joints_3d/cable_shape.js';

const bed = { z: 0, halfX: .8, halfY: .8 };
const surfaces = { floorZ: -.12, bed };
const v = (x, y, z) => ({ x, y, z });
const distance = (p, q) => Math.hypot(p.x - q.x, p.y - q.y, p.z - q.z);

function drape(a, b, length, on = surfaces, seed = 7) {
  const xyz = new Float64Array(MAX_DRAPE_POINTS * 3), lengths = new Float64Array(MAX_DRAPE_POINTS);
  const count = writeDrapedCable(xyz, lengths, a, b, length, on, seed);
  expect(count).toBeLessThanOrEqual(MAX_DRAPE_POINTS);
  const points = Array.from({ length: count }, (_, i) => v(xyz[i*3], xyz[i*3+1], xyz[i*3+2]));
  const drawn = points.slice(1).reduce((sum, p, i) => sum + distance(p, points[i]), 0);
  return { points, drawn, lengths: lengths.slice(0, count) };
}

// How far the deepest part of a drawn line is inside the bed or the floor. A
// line below the bed top may touch the side of the slab but not enter it.
function depth(points) {
  let deepest = 0;
  for (let i = 1; i < points.length; ++i) {
    for (let k = 0; k <= 20; ++k) {
      const [x, y, z] = ['x', 'y', 'z'].map(c => points[i-1][c] + (points[i][c] - points[i-1][c]) * k / 20);
      const inward = Math.min(bed.halfX - Math.abs(x), bed.halfY - Math.abs(y));
      deepest = Math.max(deepest, surfaces.floorZ - z, Math.min(inward, bed.z - z));
    }
  }
  return deepest;
}

test('a taut line is two points, and a line that hangs clear keeps the plain catenary', () => {
  const a = v(-.3, .1, .2), b = v(2, .4, .1);
  expect(drape(a, b, distance(a, b) - .001).points).toEqual([a, b]);

  const p = v(-.3, .1, 2), q = v(1.2, .4, 1.4), length = distance(p, q) + .2;
  const plain = new Float64Array(2001 * 3);
  writeSlackCablePositions(plain, p, q, length, v(0, 0, 1), 2000);
  let lowest = Infinity;
  for (let i = 2; i < plain.length; i += 3) lowest = Math.min(lowest, plain[i]);
  const { points } = drape(p, q, length);
  expect(Math.min(...points.map(point => point.z))).toBeCloseTo(lowest, 3);
});

// From a carriage above the bed to a low guide outside it, with growing slack.
test.each([.0001, .005, .02, .1, .3, 1, 3])('with %s m of slack a line rests on the bed, bends over its edge and lies on the floor', slack => {
  for (const [a, b] of [
    [v(.25, -.15, .19), v(2.1, .6, -.09)],
    [v(.7, .7, .05), v(-1.9, -1.2, -.09)],
    [v(-1.9, -1.2, -.09), v(.7, .7, .05)],
    [v(0, .79, .1), v(2, .79, -.05)],
  ]) {
    const length = distance(a, b) + slack;
    const { points, drawn, lengths } = drape(a, b, length);
    expect(points[0]).toEqual(a);
    expect(points.at(-1)).toEqual(b);
    expect(depth(points)).toBeLessThan(.0005);
    // The detour over the edge can be longer than the line.
    expect(drawn).toBeGreaterThan(length * .97);
    expect(drawn).toBeLessThan(length + .02);
    lengths.slice(1).forEach((l, i) => expect(l).toBeGreaterThanOrEqual(lengths[i]));
  }
});

test('a taut line bends over the edge instead of cutting through the bed', () => {
  const a = v(0, 0, .02), b = v(1.2, 0, -.1);
  const { points } = drape(a, b, distance(a, b) - .001);
  expect(points.length).toBeGreaterThan(2);
  expect(depth(points)).toBeLessThan(.0005);
});

test('a line between ends above each other hangs in a loop, then piles up on the bed', () => {
  const a = v(.1, .1, 2), b = v(.1, .1, 1);
  const hanging = drape(a, b, 1.6);
  expect(Math.min(...hanging.points.map(p => p.z))).toBeCloseTo(.7, 2);
  const piled = drape(a, b, 4.5);
  expect(depth(piled.points)).toBeLessThan(1e-6);
  expect(piled.points.every(p => Math.hypot(p.x - .1, p.y - .1) < .6)).toBe(true);
});

test('a line that passes beneath the bed only rests on the floor', () => {
  const a = v(-2, 0, -.05), b = v(2, 0, -.05);
  const { points } = drape(a, b, 4.05, { ...surfaces, bed: null });
  expect(Math.max(...points.map(p => p.z))).toBeCloseTo(-.05, 6);
  expect(Math.min(...points.map(p => p.z))).toBeCloseTo(surfaces.floorZ, 6);
});

test('the shape moves smoothly while a line is paid out', () => {
  const a = v(.25, -.15, .19), b = v(2.1, .6, -.09);
  // The point a given length of line from the start
  const at = ({ points, lengths }, l) => {
    const i = Math.max(1, lengths.findIndex(value => value >= l));
    const t = (l - lengths[i-1]) / (lengths[i] - lengths[i-1] || 1);
    return v(...['x', 'y', 'z'].map(c => points[i-1][c] + (points[i][c] - points[i-1][c]) * t));
  };
  let before = null;
  for (let slack = .01; slack < 1; slack += .0005) {
    const now = drape(a, b, distance(a, b) + slack);
    for (let l = .1; before && l < 2; l += .1) expect(distance(at(now, l), at(before, l))).toBeLessThan(.02);
    before = now;
  }
});
