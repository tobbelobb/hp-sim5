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

function curedWall() {
  const surface = new PrintSurface({ width: .003, height: .001 });
  for (let n = 1; n <= 10; n++) {
    for (const y of [0, .02]) surface.deposit({ pos: [0, y, .001 * n] }, n);
  }
  return surface;
}

test.each([['x', 2], ['y', 3]])('a sweep finds both %s faces at their sub-millimetre grid boundaries', (axis, code) => {
  const surface = curedWall();
  for (const sign of [-1, 1]) {
    const start = { x: 0, y: 0, z: .003, [axis]: sign * .002 };
    // A fast move crosses all three occupied cells within a step.
    const end = { ...start, [axis]: -sign * .009 };
    const hit = surface.contact(start, end);
    expect(hit.face).toBe(sign * code);
    expect(hit.plane).toBeCloseTo(.0015, 12);
    const inside = { ...start, [axis]: -sign * .0001 };
    expect(surface.contact(inside, inside, start, hit).face).toBe(sign * code);
    expect(surface.contact(inside, inside, start).face).toBe(sign * code);
    expect(surface.contact(start, start, inside, hit)).toBeUndefined();
  }
});

test('oblique entry, glancing travel and top landings use the exposed face', () => {
  const surface = curedWall();
  const start = { x: -.003, y: .0001, z: .011 };
  const end = { x: 0, y: .0004, z: .0095 };
  expect(surface.contact(start, end).face).toBe(1);
  expect(surface.contact(start, { ...end, z: .005 }).face).toBe(-2);
  const skim = { ...start, z: .009999 };
  expect(surface.contact(skim, { ...end, z: skim.z }).face).toBe(1);
  expect(surface.sweep(start, { ...end, z: .0101 })).toBeUndefined();
  const embedded = { ...end, x: .0012, z: .001 };
  expect(surface.contact(embedded, embedded).face).toBe(2);
});

test('a bridge leaves air above older material and exposes a downward-facing underside', () => {
  const surface = new PrintSurface({ width: .003, height: .001 });
  // Unconstrained replay deposits at the recorded heights.
  for (const z of [.001, .006, .007]) {
    for (const y of [0, .02]) surface.deposit({ pos: [0, y, z] }, z, false);
  }
  const gap = { x: 0, y: 0, z: .003 };
  expect(surface.sweep({ ...gap, x: -.004 }, { ...gap, x: .004 })).toBeUndefined();
  const up = surface.contact(gap, { ...gap, z: .008 });
  expect(up.face).toBe(-1);
  expect(up.plane).toBeCloseTo(-.005, 12);
  const down = surface.contact(gap, { ...gap, z: 0 });
  expect(down.face).toBe(1);
  expect(down.plane).toBeCloseTo(.001, 12);
});

test('feeding after a drop does not draw the strand on the roof or erase the bridge', () => {
  const surface = curedWall();
  const low = { pos: [0, 0, .002] };
  surface.deposit(low, 12);
  expect(low.landedPos[2]).toBeCloseTo(.0015, 12);
  expect(surface.at(0, 0).top).toBeCloseTo(.010, 12);

  const bridge = new PrintSurface({ width: .003, height: .001 });
  bridge.deposit({ pos: [0, 0, .010] }, 0, false);
  bridge.deposit({ pos: [0, .02, .010] }, 0, false);
  const below = { pos: [0, 0, .001] };
  bridge.deposit(below, 2);
  expect(below.landedPos[2]).toBeCloseTo(.0005, 12);
  expect(bridge.inside(0, 0, .0095)).toBeDefined();
  expect(bridge.inside(0, 0, .004)).toBeUndefined();
  expect(bridge.inside(0, 0, .0005)).toBeDefined();
});

test('compression into a lower course does not hide a taller wall beside it', () => {
  const surface = curedWall();
  surface.deposit({ pos: [-.003, 0, .001] }, 15);
  const a = { x: -.0016, y: 0, z: .00098 };
  const b = { ...a, x: -.0013 };
  const floor = surface.at(a.x, a.y);
  const loaded = { face: 1, plane: floor.top, layer: floor };
  expect(surface.contact(a, b, a, loaded).face).toBe(-2);
  expect(surface.contact(b, b, a, loaded).face).toBe(-2);
});
