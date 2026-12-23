import { MAX_DRAPE_POINTS, tautLength, writeDrapedCable } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { writeSlackCablePositions } from '../../../src/js/cable_joints_3d/cable_shape.js';
import { depth, distance, surfaces, v } from './lineSurfaces.js';

function drape(a, b, length, on = surfaces) {
  const xyz = new Float64Array(MAX_DRAPE_POINTS * 3), lengths = new Float64Array(MAX_DRAPE_POINTS);
  const count = writeDrapedCable(xyz, lengths, a, b, length, on);
  expect(count).toBeLessThanOrEqual(MAX_DRAPE_POINTS);
  const points = Array.from({ length: count }, (_, i) => v(xyz[i*3], xyz[i*3+1], xyz[i*3+2]));
  const drawn = points.slice(1).reduce((sum, p, i) => sum + distance(p, points[i]), 0);
  return { points, drawn, lengths: lengths.slice(0, count) };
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

test.each([1e-6, 1e-4, .01, .2])('a line with %s m of slack that hangs clear has all of its length and the plain catenary sag', slack => {
  const p = v(-.3, .1, 2), q = v(1.2, .4, 1.4), length = distance(p, q) + slack;
  const plain = new Float64Array(2001 * 3);
  writeSlackCablePositions(plain, p, q, length, v(0, 0, 1), 2000);
  let lowest = Infinity;
  for (let i = 2; i < plain.length; i += 3) lowest = Math.min(lowest, plain[i] - (p.z + (q.z - p.z) * (i - 2) / (plain.length - 3)));
  const { points, lengths } = drape(p, q, length);
  expect(Math.abs(lengths.at(-1) - length)).toBeLessThan(1e-4 * slack + 1e-12);
  const sag = Math.min(...points.map(({ x, z }) => z - (p.z + (q.z - p.z) * (x - p.x) / (q.x - p.x))));
  expect(sag / lowest).toBeCloseTo(1, 2);
});

// A line that the solver holds at its length, but for the rounding.
test('a line with only rounding error to spare is drawn straight', () => {
  const a = v(.59, -.13, .04), b = v(.59, -.15, .0403);
  expect(drape(a, b, distance(a, b) + 1e-15).points).toEqual([a, b]);
});

test('a hair of slack is all there in a line that bends over the edge of the bed', () => {
  const a = v(0, 0, 0), b = v(3, 0, .001), on = { floorZ: -.4, bed: { z: 0, halfX: .5, halfY: .5 } };
  for (const spare of [1e-9, 1e-7, 1e-5]) {
    const length = tautLength(a, b, on) + spare;
    expect(Math.abs(drape(a, b, length, on).lengths.at(-1) - length)).toBeLessThan(.001 * spare);
  }
});

// The slopes of a straight line nearly straight up are too steep to subtract.
test.each([0, 1e-7, 2e-6, 1e-5, 1e-4, 1e-3])('a line %s m from straight up has its length, taut or with rounding to spare', across => {
  const a = v(1.1, .2, -.1), b = v(1.1 + across, .2, 1.9), length = distance(a, b);
  expect(tautLength(a, b, surfaces)).toBeCloseTo(length, 9);
  for (const spare of [0, 1e-15, 1e-9]) {
    const { points, drawn, lengths } = drape(a, b, length + spare);
    expect(lengths.at(-1)).toBeCloseTo(length, 8);
    expect(drawn).toBeCloseTo(length, 8);
    lengths.slice(1).forEach((l, i) => expect(l).toBeGreaterThanOrEqual(lengths[i]));
    points.forEach(p => expect(Math.abs(p.x - a.x)).toBeLessThan(across + 1e-6));
  }
});

// From a carriage above the bed to a low guide outside it, with a little slack.
test.each([.0001, .001, .002])('with %s m of slack a line hangs down to the bed and bends over its edge', slack => {
  for (const [a, b] of [
    [v(.25, -.15, .19), v(2.1, .6, -.09)],
    [v(.7, .7, .05), v(-1.9, -1.2, -.09)],
    [v(-1.9, -1.2, -.09), v(.7, .7, .05)],
    [v(0, .79, .1), v(2, .79, -.05)],
  ]) {
    const length = tautLength(a, b, surfaces) + slack;
    const { points, drawn, lengths } = drape(a, b, length);
    expect(points[0]).toEqual(a);
    expect(points.at(-1)).toEqual(b);
    expect(depth(points)).toBeLessThan(.0005);
    expect(Math.abs(drawn - length)).toBeLessThan(.003);
    lengths.slice(1).forEach((l, i) => expect(l).toBeGreaterThanOrEqual(lengths[i]));
  }
});

test('a taut line bends over the edge instead of cutting through the bed', () => {
  const a = v(0, 0, .02), b = v(1.2, 0, -.1);
  const { points } = drape(a, b, distance(a, b) - .001);
  expect(points.length).toBeGreaterThan(2);
  expect(depth(points)).toBeLessThan(.0005);
  expect(tautLength(a, b, surfaces)).toBeCloseTo(distance(a, v(.8, 0, 0)) + distance(v(.8, 0, 0), b), 4);
});

test('a line that passes beneath the bed only rests on the floor', () => {
  const a = v(-2, 0, -.05), b = v(2, 0, -.05);
  const { points } = drape(a, b, 4.05, { ...surfaces, bed: null });
  expect(Math.max(...points.map(p => p.z))).toBeCloseTo(-.05, 6);
  expect(Math.min(...points.map(p => p.z))).toBeCloseTo(surfaces.floorZ, 6);
});
