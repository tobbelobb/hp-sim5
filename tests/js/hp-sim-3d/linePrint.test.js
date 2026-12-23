import fs from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { PrintTrack } from '../../../hp-sim-3d/app/printTrack.js';
import { MAX_DRAPE_POINTS } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { CableJointComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { LineSurfaces } from '../../../src/js/cable_joints_3d/line_surfaces.js';
import { MovingLines } from '../../../src/js/cable_joints_3d/loose_line.js';
import { LINE_RADIUS } from '../../../src/js/cable_joints_3d/print_bed.js';
import { CELL, PrintRelief, printRelief } from '../../../src/js/cable_joints_3d/print_relief.js';
import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import { WasmPhysicsEngine } from '../../../src/js/cable_joints_3d/wasm_physics_engine.js';

const scene = name => fs.readFileSync(`public/usd_scenes/${name}.usda`, 'utf8');
const wasm = new WebAssembly.Module(fs.readFileSync('public/wasm/cable_solver.wasm'));
// With this part, the bed is 1.6 m wide.
const WIDE = { minX: -.725, maxX: .725, minY: -.725, maxY: .725 };
const worlds = [];

function machine(options = {}) {
  const made = createHeadlessWorld(scene('hp4'), { printContact: true, ...options });
  const { world } = made;
  world.setResource('partBounds', WIDE);
  made.step = (n = 1) => { for (let i = 0; i < n; ++i) world.update(made.dt); return made; };
  made.beads = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent).extrusions;
  made.bends = () => world.getResource('cableSolverBackend').lineBends();
  made.joint = id => world.getComponent(id, CableJointComponent);
  // The low lines that go out from the tool over the bed
  made.low = () => world.query([CableJointComponent]).filter(id => {
    const { attachmentPointA_world: a, attachmentPointB_world: b } = made.joint(id);
    return Math.hypot(a.x - b.x, a.y - b.y) > 1 && Math.max(a.z, b.z) < .5;
  });
  worlds.push(world);
  return made;
}
afterEach(() => { for (const world of worlds.splice(0)) world.getResource('cableSolverBackend').dispose(); });

// Prints a block with these corners and this top, all at once.
function block(beads, x0, y0, x1, y1, top) {
  for (let x = x0; x <= x1 + 1e-9; x += CELL) {
    for (let y = y0; y <= y1 + 1e-9; y += CELL) beads.push({ pos: [x, y, top], landedPos: [x, y, top - .0002], beadHeight: .0004, beadWidth: .0008 });
  }
}

// Where a line is, a share t of the way out from the middle of the machine.
function on({ attachmentPointA_world: a, attachmentPointB_world: b }, t) {
  const [p, q] = Math.hypot(a.x, a.y) < Math.hypot(b.x, b.y) ? [a, b] : [b, a];
  return { x: p.x + (q.x - p.x) * t, y: p.y + (q.y - p.y) * t, z: p.z + (q.z - p.z) * t };
}

// How deep a polyline goes into the print: the shortest way out, up or sideways.
function depth(xyz, count, heights) {
  let deepest = 0;
  for (let i = 1, o = 3; i < count; ++i, o += 3) {
    const [ax, ay, az] = xyz.subarray(o - 3, o), [bx, by, bz] = xyz.subarray(o, o + 3), n = Math.ceil(Math.hypot(bx - ax, by - ay, bz - az) / .001) || 1;
    if (Math.min(az, bz) > heights.top) continue;
    for (let k = 0; k <= n; ++k) {
      const t = k / n, x = ax + (bx - ax) * t, y = ay + (by - ay) * t, z = az + (bz - az) * t;
      const top = heights.at(x, y);
      let out = top && top - z;
      for (let turn = 0; turn < 8 && out > deepest; ++turn) {
        const dx = Math.cos(turn * Math.PI / 4), dy = Math.sin(turn * Math.PI / 4);
        let r = 0;
        while (r < out && heights.at(x + r * dx, y + r * dy) > z) r += .0005;
        out = Math.min(out, r);
      }
      deepest = Math.max(deepest, out);
    }
  }
  return deepest;
}

// Draws lines as Realistic does, with their ends where the solver has them and
// a given slack. Tells how deep they go into the print, and where they are.
function drawer({ world, joint, bends }) {
  const lines = new MovingLines(), surfaces = new LineSurfaces(), xyz = new Float32Array(3 * MAX_DRAPE_POINTS), along = new Float32Array(MAX_DRAPE_POINTS), copies = new Map();
  return (id, time, slack = 0) => {
    const { entityA, entityB, attachmentPointA_world: a, attachmentPointB_world: b } = joint(id), heights = printRelief(world).now;
    if (!copies.has(id)) copies.set(id, {});
    const line = Object.assign(copies.get(id), { entityA, entityB, attachmentPointA_world: a, attachmentPointB_world: b, restLength: a.distanceTo(b) + slack });
    surfaces.update(-.3, WIDE, undefined, heights);
    const around = surfaces.around(line, new Set(), surfaces.touch, bends().get(id));
    lines.advance(line, 0, time, around, 2e4, slack ? 0 : 20);
    const count = lines.get(line).write(xyz, along, around);
    return { deep: depth(xyz, count, heights), points: xyz.slice(0, 3 * count) };
  };
}

test('beads raise a grid, also as it was after any of them', () => {
  const hp4 = machine(), relief = printRelief(hp4.world);
  expect(relief.count).toBe(0);
  block(hp4.beads, .1, .1, .102, .1, .001);
  block(hp4.beads, .1, .1, .102, .1, .002);
  expect(printRelief(hp4.world)).toBe(relief);
  expect(relief.now.at(.101, .1)).toBeCloseTo(.002, 6);
  expect(relief.now.at(.101, .1035)).toBe(0);
  expect(relief.after(3).at(.101, .1)).toBeCloseTo(.001, 6);
  expect(relief.after(1).at(.1, .1)).toBeCloseTo(.001, 6);
  expect(relief.after(1).at(.1035, .1)).toBe(0);
  expect(relief.after(0).top).toBe(0);
  expect(relief.after(5).at(.101, .1)).toBeCloseTo(.002, 6);
  expect(relief.since(0).length).toBe(3 * relief.count);
  hp4.beads.length = 0;
  expect(new Set([printRelief(hp4.world).count, printRelief({ query: () => [], getComponent: () => null }).count])).toEqual(new Set([0]));
});

// Prints one shape in the way of each of some lines, a layer at a time, until
// it stands `above` higher than the line did.
function growUnder(hp4, { half, thick, above }, layers, each, lines = hp4.low()) {
  const spots = lines.map(id => on(hp4.joint(id), .15));
  for (let layer = 1; layer <= layers; ++layer) {
    for (const { x, y, z } of spots) {
      const top = z + above * (2 * layer / layers - 1), [hx, hy] = Math.abs(x) > Math.abs(y) ? [thick / 2, half] : [half, thick / 2];
      if (top > 0) block(hp4.beads, x - hx, y - hy, x + hx, y + hy, top);
    }
    hp4.step();
    each?.(layer);
  }
}

test.each([
  ['over a low wide wall', { half: .04, thick: .004, above: .003 }, 0],
  ['round a tall narrow post', { half: .003, thick: .006, above: .08 }, 1],
  ['over a broad block', { half: .06, thick: .08, above: .003 }, 0],
])('taut, sagging and loose lines go %s', (_, shape, round) => {
  const hp4 = machine().step(5), low = hp4.low(), draw = drawer(hp4), deepest = [0, 0, 0];
  expect(low.length).toBe(12);
  growUnder(hp4, shape, 10, layer => {
    for (const id of low) deepest[0] = Math.max(deepest[0], draw(id, layer / 25).deep);
  });
  let dips = 0;
  for (const [kind, slack] of [[1, .001], [2, .05]]) {
    for (const id of low) for (let i = 0; i < 60; ++i) {
      const { deep } = draw(id, kind + i / 60, slack);
      deepest[kind] = Math.max(deepest[kind], deep);
      dips += deep > .002;
    }
  }
  expect(Math.max(deepest[0], deepest[1])).toBeLessThan(.001);
  // One that swings against a post can dip in a little for a picture or two.
  expect(deepest[2]).toBeLessThan(.006);
  expect(dips).toBeLessThan(.05 * 60 * low.length);
  // A single one shows the way. A post that grows under a line lifts it, so
  // this one stands there at once.
  const other = machine().step(5), [id] = low, { x, y, z } = on(other.joint(id), .15);
  growUnder(other, shape, round ? 1 : 10, () => other.bends(), [id]);
  const highest = Math.max(...other.bends().get(id).filter((_, i) => i % 3 === 2));
  if (round) expect(highest).toBeLessThan(z + .01);
  else expect(highest).toBeCloseTo(printRelief(other.world).now.at(x, y) + LINE_RADIUS, 4);
});

test('a line at rest on the bed is lifted by what is printed under it', () => {
  const hp4 = machine().step(5), [id] = hp4.low(), draw = drawer(hp4);
  let points;
  for (let i = 0; i < 200; ++i) ({ points } = draw(id, i / 60, .3));
  // Somewhere it lies on the bed.
  const lies = Array.from({ length: points.length / 3 }, (_, i) => points.subarray(3 * i, 3 * i + 3))
    .find(([x, y, z]) => z < LINE_RADIUS + 1e-4 && Math.max(Math.abs(x), Math.abs(y)) < .75);
  const [x, y] = lies;
  for (let layer = 1; layer <= 10; ++layer) {
    block(hp4.beads, x - .01, y - .01, x + .01, y + .01, .001 * layer);
    hp4.step();
    expect(draw(id, 4 + layer / 20, .3).deep).toBeLessThan(.0015);
  }
});

test('pictures of lines on a print change no physics', () => {
  const run = pictures => {
    const hp4 = machine().step(5);
    growUnder(hp4, { half: .04, thick: .004, above: .003 }, 10, () => { if (pictures) expect(hp4.bends()).toBeInstanceOf(Map); });
    if (pictures) expect(hp4.bends().size).toBe(12);
    return hp4.world.query([CableJointComponent]).map(id => hp4.joint(id)).flatMap(({ restLength, constraintForceMagnitude: force, attachmentPointA_world: a, attachmentPointB_world: b }) => [restLength, force, a.x, a.y, a.z, b.x, b.y, b.z]);
  };
  expect(run(true)).toEqual(run(false));
});

test('lines are drawn round prints whatever Collisions is, in Wasm as in native', () => {
  const run = (collisions, options) => {
    const hp4 = machine(options);
    hp4.world.setResource('collisionsEnabled', collisions);
    growUnder(hp4.step(5), { half: .003, thick: .006, above: .08 }, 5, () => hp4.bends());
    return hp4;
  };
  const native = run(false), other = run(false, { cableSolverBackend: new WasmPhysicsEngine(wasm) });
  expect(native.world.getResource('cableSolverBackend').lineContacts().size).toBe(0);
  expect(native.bends().size).toBe(12);
  for (const [id, bends] of native.bends()) {
    const same = other.bends().get(id);
    expect(same.length).toBe(bends.length);
    bends.forEach((value, i) => expect(same[i]).toBeCloseTo(value, 6));
  }
  expect(run(true).bends().size).toBe(12);
});

test('a new print clears the old one away', () => {
  const hp4 = machine().step(5);
  growUnder(hp4, { half: .003, thick: .006, above: .08 }, 3);
  const [[id, before]] = hp4.bends(), inland = bends => bends.filter((_, i) => i % 3 === 2 && bends[i] > .01).length;
  expect(inland(before)).toBeGreaterThan(0);
  hp4.world.getComponent(hp4.world.query([ExtruderComponent])[0], ExtruderComponent).extrusions = [];
  expect(inland(hp4.bends().get(id) ?? [])).toBe(0);
});

test('a replay shows each moment with its own print and lines', () => {
  const hp4 = machine().step(5), track = new PrintTrack(hp4.world), seen = [new Map(hp4.bends())], tops = [0];
  growUnder(hp4, { half: .003, thick: .006, above: .08 }, 4, layer => {
    track.capture(.1 * layer, true);
    seen.push(new Map(hp4.bends()));
    tops.push(printRelief(hp4.world).now.top);
  });
  for (const i of [4, 1, 3, 0, 2]) {
    const shown = track.seek(i);
    expect(shown.getResource('cableSolverBackend').lineBends()).toEqual(seen[i]);
    expect(printRelief(shown).after(shown.visibleExtrusions).top).toBeCloseTo(tops[i], 6);
  }
  expect(seen[4].size).toBe(12);
});

// A line of a scene without an engine, over a print of its own.
function drawn(a, b, top, inside) {
  const beads = [], heights = new PrintRelief(beads), surfaces = new LineSurfaces(), lines = new MovingLines();
  block(beads, ...inside, top);
  surfaces.update(-.3, WIDE, undefined, heights.follow().now);
  const line = { entityA: 1, entityB: 2, attachmentPointA_world: new Vector3(...a), attachmentPointB_world: new Vector3(...b), restLength: 0 };
  const xyz = new Float32Array(3 * MAX_DRAPE_POINTS), along = new Float32Array(MAX_DRAPE_POINTS);
  return { line, draw(time, slack, force) {
    line.restLength = line.attachmentPointA_world.distanceTo(line.attachmentPointB_world) + slack;
    lines.advance(line, 0, time, surfaces.touch, 2e4, force);
    const count = lines.get(line).write(xyz, along, surfaces.touch);
    return { count, xyz, deep: depth(xyz, count, heights.now) };
  } };
}

test('a long line sags onto a print far below it', () => {
  const { draw } = drawn([-3, 0, .2], [3, 0, .2], .098, [-.05, -.05, .05, .05]);
  let shown;
  for (let i = 0; i < 120; ++i) shown = draw(i / 60, .0059, 0);
  expect(shown.deep).toBeLessThan(1e-4);
  // It does lie on it.
  const over = Array.from({ length: shown.count }, (_, i) => shown.xyz.subarray(3 * i, 3 * i + 3)).filter(([x]) => Math.abs(x) < .06);
  expect(Math.min(...over.map(([, , z]) => z))).toBeCloseTo(.098 + LINE_RADIUS, 3);
});

test('a steep line sags onto a post beside it', () => {
  const { draw } = drawn([0, 0, .2], [.3, 0, 1.2], .56, [.14, -.005, .15, .005]);
  for (const slack of [.0005, .002, .0059, .02]) {
    let shown;
    for (let i = 0; i < 90; ++i) shown = draw(slack * 1e3 + i / 60, slack, 0);
    expect(shown.deep).toBeLessThan(2e-3);
  }
});

test('a line that swings stops at a wall beside it', () => {
  const { line, draw } = drawn([-1, -.01, .05], [1, -.01, .05], .1, [-.2, .0015, .2, .01]);
  draw(0, 0, 1);
  let deepest = 0;
  for (let i = 1; i <= 120; ++i) {
    line.attachmentPointA_world.y = line.attachmentPointB_world.y = -.01 + .0085 * Math.min(1, i / 3);
    deepest = Math.max(deepest, draw(i / 60, 0, 1).deep);
  }
  expect(deepest).toBeLessThan(5e-4);
});

test('a restored machine shows its own bends, not those from before', () => {
  const hp4 = machine().step(5), backend = hp4.world.getResource('cableSolverBackend');
  const home = backend.exportCheckpoint(), before = new Map(hp4.bends());
  growUnder(hp4, { half: .04, thick: .004, above: .003 }, 4);
  expect(hp4.bends().size).toBe(12);
  hp4.beads.length = 0;
  backend.importCheckpoint(home);
  expect(hp4.bends()).toEqual(before);
});

test('a print is read once, however it is rounded, and stray beads are left out', () => {
  const at = (x, top) => ({ pos: [x, 0, top] }), beads = [at(0, .1), at(0, Math.fround(.1) + .00002000001), at(0, .2), at(1e9, .1), at(NaN, .1), at(0, Infinity)];
  const relief = new PrintRelief(beads).follow(), { count } = relief;
  expect(count).toBeGreaterThan(20);
  for (const n of [1, 2, 3, 1, 2, 5]) expect(relief.after(n).top).toBeCloseTo(n > 2 ? .2 : .1, 4);
  expect(relief.then.read).toBe(4 * count);
  expect(relief.now.maxX).toBeLessThan(.1);
});
