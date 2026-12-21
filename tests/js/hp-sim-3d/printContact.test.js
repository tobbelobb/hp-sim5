import fs from 'node:fs';
import { PrintSurface } from '../../../hp-sim-3d/app/printContact.js';
import { CONTACT_LAYOUT } from '../../../src/js/cable_joints_3d/rust_physics_engine.js';

test('JS contact layout offsets match Rust layout.rs', () => {
  const layout = fs.readFileSync('src/wasm/cable_solver/src/layout.rs', 'utf8');
  for (const [name, offset] of Object.entries(CONTACT_LAYOUT)) {
    const match = layout.match(new RegExp(`pub const ${name}:\\s*usize\\s*=\\s*(\\d+);`));
    expect(match).not.toBeNull();
    expect(Number(match[1])).toBe(offset);
  }
});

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

test('a standalone CAN wall overhangs its last course without dropping to the bed', () => {
  const bed = new PrintSurface();
  let time = 0;
  for (let course = 1; course <= 50; course++) {
    // At 0.6 mm per course, each new perimeter moves its centre just
    // beyond the previous footprint, but the two strands still overlap.
    for (let i = 0; i <= 80; i++) {
      const e = { pos: [i * .00035, course * .0014, course * .0006] };
      bed.deposit(e, time += .002);
      expect(e.landedPos[2]).toBeCloseTo(e.pos[2] - .0003, 7);
    }
  }
  expect(bed.height).toBeCloseTo(.0006, 8);
});

test('same-height crossings do not stack and raising the nozzle still adds a course', () => {
  const bed = new PrintSurface({ width: .002, height: .0006 });
  const pass = z => {
    for (let i = 0; i < 10; i++) {
      bed.deposit({ pos: [i * .001, 0, z] }, i * .002);
    }
  };
  for (let i = 0; i < 40; i++) pass(.0006);
  expect(bed.at(0,0).top).toBeCloseTo(.0006, 9);
  pass(.0012);
  expect(bed.at(0,0).top).toBeCloseTo(.0012, 9);
});
