import { PrintSurface } from '../../../hp-sim-3d/app/printContact.js';

test('a strand lands on the surface, preserves raw tool coordinates and sets in simulation time', () => {
  const bed = new PrintSurface({ firstHeight: .0006 });
  const point = { pos: [0, 0, .002] };
  bed.deposit(point, 10);
  expect(point.pos[2]).toBe(.002);
  expect(point.landedPos[2]).toBe(.0003);
  const layer = bed.at(0, 0);
  expect(bed.stiffness(layer.time, 10)).toBeLessThan(bed.stiffness(layer.time, 11));
  expect(bed.stiffness(layer.time, 11)).toBeLessThan(bed.stiffness(layer.time, 20));
  expect(bed.at(.003, 0)).toBeUndefined();
});

test('overlapping samples never build a tower and a second pass adds a layer', () => {
  const bed = new PrintSurface({ height: .001 });
  for (let i = 0; i < 200; i++) {
    bed.deposit({ pos: [i * .00001, 0, .01] }, i * .002);
  }
  expect(bed.at(.001, 0).top).toBe(.001);
  bed.deposit({ pos: [.01, 0, 0] }, 1);
  expect(bed.at(.01, 0).top).toBeGreaterThan(0);
  expect(bed.at(.01, 0).top).toBeLessThan(.001);
  const next = { pos: [.001, 0, .004] };
  bed.deposit(next, 2);
  expect(next.landedPos[2]).toBe(.0015);
  expect(bed.at(.001, 0).top).toBe(.002);
});
