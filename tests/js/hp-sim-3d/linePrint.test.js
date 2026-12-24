import fs from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { PrintContact } from '../../../hp-sim-3d/app/printContact.js';
import { PrintTrack } from '../../../hp-sim-3d/app/printTrack.js';
import { applyEntityPlan, buildEntityPlan, parseStage, readMachineSceneSpec, validateMachineSceneSpec } from '../../../hp-sim-3d/app/scene/machineScenePipeline.js';
import { MAX_DRAPE_POINTS } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { CableJointComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { LineSurfaces } from '../../../src/js/cable_joints_3d/line_surfaces.js';
import { MovingLines } from '../../../src/js/cable_joints_3d/loose_line.js';
import { LINE_RADIUS } from '../../../src/js/cable_joints_3d/print_bed.js';
import { CELL, PrintRelief, printOn, printRelief } from '../../../src/js/cable_joints_3d/print_relief.js';
import { RenderSystem3D } from '../../../src/js/cable_joints_3d/render_system_3d.js';
import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import { WasmPhysicsEngine } from '../../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { OpenText } from '../../../src/js/usd/stage.js';

jest.mock('../../../src/js/cable_joints_3d/cable_lines_3d.js', () => ({}));

const scene = name => fs.readFileSync(`public/usd_scenes/${name}.usda`, 'utf8');
const wasm = new WebAssembly.Module(fs.readFileSync('public/wasm/cable_solver.wasm'));
// With this part, the bed is 1.6 m wide.
const WIDE = { minX: -.725, maxX: .725, minY: -.725, maxY: .725 };
const worlds = [];

// Lines touch things in the solver only with `collisions`.
// Without `bounds` of a part, the bed is one that they clear.
function machine({ name = 'hp4', collisions = false, bounds = WIDE, ...options } = {}) {
  const made = createHeadlessWorld(scene(name), { printContact: true, ...options });
  const { world } = made;
  world.setResource('collisionsEnabled', collisions);
  world.setResource('partBounds', bounds);
  made.step = (n = 1) => { for (let i = 0; i < n; ++i) world.update(made.dt); return made; };
  made.beads = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent).extrusions;
  made.backend = world.getResource('cableSolverBackend');
  made.bends = () => made.backend.lineBends();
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
  // A run that forgets the beads still has the print, and goes on with it, also
  // when as many beads come again.
  const { count } = relief;
  hp4.beads.length = 0;
  expect(printRelief(hp4.world).count).toBe(count);
  for (const x of [.2, .3, .4]) {
    hp4.beads.length = 0;
    block(hp4.beads, x, .2, x, .2, .001);
    expect(printOn(hp4.world).glance()[2]).toBe(x);
    expect(printRelief(hp4.world).now.at(x, .2)).toBeCloseTo(.001, 6);
  }
  expect(relief.now.at(.101, .1)).toBeCloseTo(.002, 6);
  expect(printRelief({ query: () => [], getComponent: () => null }).count).toBe(0);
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
    hp4.step(hp4.world.getResource('collisionsEnabled') ? 128 : 1);
    each?.(layer);
  }
}

const WALL = { half: .1, thick: .004, above: .003 }, POST = { half: .003, thick: .006, above: .08 };
test.each([
  ['over a low wide wall', WALL, 0, false],
  ['round a tall narrow post', POST, 1, false],
  ['over a broad block', { half: .06, thick: .08, above: .003 }, 0, false],
  ['over a wall that pulls on them', WALL, 0, true],
  ['round a post that pulls on them', POST, 1, true],
])('taut, sagging and loose lines go %s', (_, shape, round, collisions) => {
  const hp4 = machine({ collisions }).step(5), low = hp4.low(), draw = drawer(hp4), deepest = [0, 0, 0];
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
  // One that swings against a thin wall or post can dip in a little for a few frames.
  expect(deepest[2]).toBeLessThan(.006);
  expect(dips).toBeLessThan(.1 * 60 * low.length);
  // A single one shows the way. A post that grows under a line lifts it, so
  // this one stands there at once.
  const other = machine({ collisions }).step(5), [id] = low, { x, y, z } = on(other.joint(id), .15);
  growUnder(other, shape, round ? 1 : 10, () => other.bends(), [id]);
  const highest = Math.max(...other.bends().get(id).filter((_, i) => i % 3 === 2));
  if (round) expect(highest).toBeLessThan(z + .01);
  else expect(highest).toBeCloseTo(printRelief(other.world).now.at(x, y) + LINE_RADIUS, 4);
});

test('a line at rest on the bed is lifted by what is printed under it', () => {
  const hp4 = machine().step(5), [id] = hp4.low(), draw = drawer(hp4);
  let points;
  for (let i = 0; i < 200; ++i) ({ points } = draw(id, i / 60, .45));
  // Somewhere it lies on the bed.
  const lies = Array.from({ length: points.length / 3 }, (_, i) => points.subarray(3 * i, 3 * i + 3))
    .find(([x, y, z]) => z < LINE_RADIUS + 1e-4 && Math.max(Math.abs(x), Math.abs(y)) < .75);
  const [x, y] = lies;
  for (let layer = 1; layer <= 10; ++layer) {
    block(hp4.beads, x - .01, y - .01, x + .01, y + .01, .001 * layer);
    hp4.step();
    expect(draw(id, 4 + layer / 20, .45).deep).toBeLessThan(.0015);
  }
});

test('pictures of lines on a print change no physics', () => {
  const run = pictures => {
    const hp4 = machine().step(5), look = () => { if (pictures) expect(hp4.bends()).toBeInstanceOf(Map); };
    growUnder(hp4, WALL, 10, look);
    if (pictures) expect(hp4.bends().size).toBe(12);
    // Once lines pull on the print, too
    hp4.world.setResource('collisionsEnabled', true);
    growUnder(hp4.step(3), { ...WALL, above: .004 }, 10, look);
    expect(hp4.bends().size).toBe(12);
    return hp4.world.query([CableJointComponent]).map(id => hp4.joint(id)).flatMap(({ restLength, constraintForceMagnitude: force, attachmentPointA_world: a, attachmentPointB_world: b }) => [restLength, force, a.x, a.y, a.z, b.x, b.y, b.z]);
  };
  expect(run(true)).toEqual(run(false));
});

test.each([false, true])('lines are drawn round prints whatever Collisions is, in Wasm as in native: %s', collisions => {
  const run = options => {
    const hp4 = machine({ collisions, ...options });
    growUnder(hp4.step(5), POST, 5, () => hp4.bends());
    return hp4;
  };
  const native = run(), other = run({ cableSolverBackend: new WasmPhysicsEngine(wasm) });
  expect(native.backend.lineContacts().size).toBe(collisions ? 12 : 0);
  expect(native.bends().size).toBe(12);
  for (const [id, bends] of native.bends()) {
    const same = other.bends().get(id);
    expect(same.length).toBe(bends.length);
    bends.forEach((value, i) => expect(same[i]).toBeCloseTo(value, 6));
  }
});

test.each([false, true])('a new print clears the old one away: %s', collisions => {
  const hp4 = machine({ collisions }).step(5);
  growUnder(hp4, POST, 3);
  const [[id, before]] = hp4.bends(), inland = bends => bends.filter((_, i) => i % 3 === 2 && bends[i] > .01).length;
  expect(inland(before)).toBeGreaterThan(0);
  hp4.world.getComponent(hp4.world.query([ExtruderComponent])[0], ExtruderComponent).extrusions = [];
  if (collisions) hp4.step();
  expect(inland(hp4.bends().get(id) ?? [])).toBe(0);
});

test('a replay shows each moment with its own print and lines', () => {
  const hp4 = machine().step(5), track = new PrintTrack(hp4.world), seen = [new Map(hp4.bends())], tops = [0];
  growUnder(hp4, POST, 4, layer => {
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
  const hp4 = machine().step(5), home = hp4.backend.exportCheckpoint(), before = new Map(hp4.bends());
  growUnder(hp4, WALL, 4);
  expect(hp4.bends().size).toBe(12);
  hp4.world.getComponent(hp4.world.query([ExtruderComponent])[0], ExtruderComponent).extrusions = [];
  hp4.backend.importCheckpoint(home);
  expect(hp4.bends()).toEqual(before);
});

test('after a reset, lines leave the old print and meet the next one', () => {
  const hp4 = machine({ collisions: true, bounds: null }), { world, backend } = hp4, bent = () => backend.lineContacts().size;
  growUnder(hp4, WALL, 3);
  const lines = bent();
  expect(lines).toBeGreaterThan(0);
  // As the app does it: the same world and engine, cleared and filled again.
  world.clear();
  applyEntityPlan(world, buildEntityPlan(validateMachineSceneSpec(readMachineSceneSpec(parseStage(OpenText(hp4.bakedScene)), '/World/HangprinterScene'))));
  world.setResource('printContact', new PrintContact(world));
  hp4.beads = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent).extrusions;
  hp4.step(200);
  expect([hp4.beads.length, bent()]).toEqual([0, 0]);
  growUnder(hp4, WALL, 3);
  expect(bent()).toBe(lines);
});

test('a replay goes back and forth through the print, and never builds it anew', () => {
  const beads = Array.from({ length: 400 }, (_, i) => ({ pos: [.02 * Math.sin(i), .02 * Math.cos(.7 * i), .001 + .0003 * (i >> 3)] }));
  const relief = new PrintRelief(beads).follow(), first = relief.after(0), shown = heights => [...heights.tiles].filter(([, tile]) => tile.some(Boolean));
  for (const n of [399, 398, 120, 121, 300, 7, 0, 250, 249, 1]) {
    const then = relief.after(n), anew = new PrintRelief(beads).follow().after(n);
    expect(then).toBe(first);
    expect([then.top, then.count]).toEqual([anew.top, anew.count]);
    expect(new Map(shown(then))).toEqual(new Map(shown(anew)));
  }
});

test('a print is read once, however it is rounded, and stray beads are left out', () => {
  const at = (x, top) => ({ pos: [x, 0, top] }), beads = [at(0, .1), at(0, Math.fround(.1) + .00002000001), at(0, .2), at(1e9, .1), at(NaN, .1), at(0, Infinity)];
  const relief = new PrintRelief(beads).follow(), { count } = relief;
  expect(count).toBeGreaterThan(20);
  for (const n of [1, 2, 3, 1, 2, 5]) expect(relief.after(n).top).toBeCloseTo(n > 2 ? .2 : .1, 4);
  expect(relief.then.count).toBe(count);
  expect(relief.now.maxX).toBeLessThan(.1);
});

// Where the lines are and how hard they pull
const lines = ({ world, joint }) => world.query([CableJointComponent]).map(joint)
  .map(({ restLength, constraintForceMagnitude, attachmentPointA_world: a, attachmentPointB_world: b }) => [restLength, constraintForceMagnitude, a.x, a.y, a.z, b.x, b.y, b.z]);

test('a wall that grows into the lines tightens them, only with Collisions on', () => {
  const run = collisions => {
    const hp4 = machine({ collisions, bounds: null }), pulls = [];
    growUnder(hp4.step(100), { ...WALL, above: .02 }, 10, () => {
      hp4.step(100);
      pulls.push(Math.max(...hp4.low().map(id => hp4.joint(id).constraintForceMagnitude)));
    });
    return { hp4, most: Math.max(...pulls) };
  };
  const { hp4, most } = run(true);
  expect(run(false).most).toBeLessThan(.5);
  expect(most).toBeGreaterThan(3);
  expect(most).toBeLessThan(60);
  // Each line lies on its wall, or on the rim of it.
  const { now } = printRelief(hp4.world), beside = [-1e-6, 1e-6];
  for (const id of hp4.low()) {
    const [x, y, z] = hp4.backend.lineContacts().get(id);
    expect(z).toBeCloseTo(Math.max(...beside.flatMap(dx => beside.map(dy => now.at(x + dx, y + dy)))) + LINE_RADIUS, 5);
  }
  // Without Collisions they let go again.
  hp4.world.setResource('collisionsEnabled', false);
  expect(hp4.step().backend.lineContacts().size).toBe(0);
});

test('Simple draws lines on the print only when they touch it in the solver', () => {
  const hp4 = machine({ collisions: true }).step(5), { low, world } = hp4, xyz = new Float32Array(3 * MAX_DRAPE_POINTS);
  const view = {
    surfaces: new LineSurfaces(), _stageMovingMembers: new Set(), _spanLengths: new Float32Array(MAX_DRAPE_POINTS),
    referenceMetadata: { bounds: WIDE }, stage: { floor: { position: { z: -.3 } }, setLayout() {}, setBed(size) { this.bed = size; } },
  };
  // How deep each line is drawn into the print, slack ones too
  const deep = () => {
    RenderSystem3D.prototype._syncStage.call(view, world);
    return low().map(id => depth(xyz, RenderSystem3D.prototype.writeSpan.call(view, world, id, xyz), printRelief(world).now));
  };
  growUnder(hp4, WALL, 10);
  expect(hp4.backend.lineContacts().size).toBe(12);
  expect(Math.max(...deep())).toBeLessThan(.001);
  expect(view.stage.bed).toBeTruthy();
  world.setResource('collisionsEnabled', false);
  hp4.step(100);
  expect(Math.min(...deep())).toBeGreaterThan(.0015);
  expect(view.stage.bed).toBe(null);
});

test('the solver takes in a print once a line is near it', () => {
  const hp3 = machine({ name: 'hp3', collisions: true, bounds: null }), sent = () => hp3.backend.printSent?.count ?? 0;
  block(hp3.beads, -.01, -.01, .01, .01, .002);
  hp3.step(200);
  expect(sent()).toBe(0);
  const id = hp3.world.query([CableJointComponent]).find(joint => Math.abs(on(hp3.joint(joint), .2).z - .15) < .02), { x, y, z } = on(hp3.joint(id), .2);
  block(hp3.beads, x - .005, y - .005, x + .005, y + .005, z - .02);
  hp3.step(128);
  expect(sent()).toBe(printRelief(hp3.world).count);
  expect(hp3.backend.lineContacts().size).toBe(0);
});

test('steps in batches and one by one meet the same print', () => {
  const run = batch => {
    const hp4 = machine({ collisions: true });
    const { tools, bedProbes } = hp4.world.getResource('printContact');
    tools.clear(); bedProbes.clear(); // or it always takes single steps
    for (let round = 0; round < 6; ++round) {
      const { x, y, z } = on(hp4.joint(hp4.low()[round]), .15);
      block(hp4.beads, x - .003, y - .003, x + .003, y + .003, z + .02);
      if (batch) hp4.backend.stepBatch(hp4.world, hp4.dt, 45);
      else for (let i = 0; i < 45; ++i) hp4.backend.stepPhysics(hp4.world, hp4.dt);
    }
    expect(hp4.backend.lineContacts().size).toBeGreaterThan(4);
    return lines(hp4);
  };
  expect(run(true)).toEqual(run(false));
});

// A post round one of the low lines, all at once
function postAt(hp4, id = hp4.low()[0]) {
  const { x, y, z } = on(hp4.joint(id), .15);
  block(hp4.beads, x - .006, y - .006, x + .006, y + .006, z + .03);
  return id;
}

test('a restored machine goes on exactly as it did, with lines on a growing print', () => {
  const hp4 = machine({ collisions: true }).step(5);
  growUnder(hp4, WALL, 6);
  hp4.step(7);
  postAt(hp4); // not sent yet
  const copy = JSON.parse(JSON.stringify(hp4.backend.exportCheckpoint())), after = [];
  // Too short for the next look, and long enough
  for (const steps of [50, 200]) {
    for (let k = 0; k < 2; ++k) {
      hp4.backend.importCheckpoint(copy);
      expect(hp4.backend.lineContacts().size).toBe(12);
      expect(hp4.backend.exportCheckpoint()).toEqual(copy);
      for (let i = 0; i < steps; ++i) hp4.backend.stepPhysics(hp4.world, hp4.dt);
      after.push([lines(hp4), new Map(hp4.backend.lineContacts())]);
    }
    expect(after.pop()).toEqual(after.pop());
  }
  const { print } = copy;
  for (const bad of [{ sent: [1, 2] }, { rest: [1.5, 2, .1] }, { rest: [1, 2, -3] }, { rest: [1, 2, true] }, { counts: [2, 1] }, { bounds: null }, { bounds: [1] }, { bounds: [1, 1, -1, -1, .1] }, { bounds: [-1, -1, 1, 1, -1] }, { due: 1e20 }, { due: -1 }, { due: .5 }]) {
    expect(() => hp4.backend.importCheckpoint({ ...copy, print: { ...print, ...bad } })).toThrow('Invalid print');
  }
});

const onWasm = () => ({ cableSolverBackend: new WasmPhysicsEngine(wasm) });
const saved = hp4 => JSON.parse(JSON.stringify(hp4.backend.exportCheckpoint()));
// Lines that bend in the solver, and in pictures
const bent = hp4 => [hp4.backend.lineContacts().size, hp4.bends().size];

test.each([['the solver had', 130], ['the solver was not told of yet', 0]])('a checkpoint takes a print that %s along to a machine without one', (_, steps) => {
  const hp4 = machine({ collisions: true, bounds: null }).step(5);
  postAt(hp4);
  hp4.step(steps);
  const checkpoint = saved(hp4), others = [{}, onWasm()].map(options => {
    const other = machine({ collisions: true, bounds: null, ...options }).step(3);
    other.backend.importCheckpoint(checkpoint);
    expect(saved(other).print).toEqual(checkpoint.print);
    expect(bent(other)).toEqual([steps ? 2 : 0, 2]);
    return other;
  });
  const [own, native, wasmOne] = [hp4, ...others].map(({ backend, world, dt }) => {
    for (let i = 0; i < 200; ++i) backend.stepPhysics(world, dt);
    return [lines({ world, joint: id => world.getComponent(id, CableJointComponent) }), backend.lineContacts()];
  });
  expect(own[1].size).toBe(2);
  expect(native).toEqual(own);
  expect(wasmOne[1].size).toBe(2);
  // One without a print takes it away again.
  others[0].backend.importCheckpoint(saved(machine({ collisions: true, bounds: null }).step(3)));
  expect(bent(others[0])).toEqual([0, 0]);
  expect(bent(others[0].step(200))).toEqual([0, 0]);
});

test('a checkpoint has every raise, and leaves a replay its history', () => {
  const at = top => ({ pos: [0, 0, top] }), low = Math.fround(.1), hp4 = machine({ collisions: true, bounds: null }).step(3);
  hp4.beads.push(at(low));
  hp4.backend.exportCheckpoint();
  hp4.backend._sendPrint(printRelief(hp4.world));
  hp4.beads.push(at(low + .00002000001));
  const checkpoint = saved(hp4), other = machine({ collisions: true, bounds: null }).step(3);
  expect(checkpoint.print.rest.length).toBe(36);
  other.backend.importCheckpoint(checkpoint);
  expect(saved(other).print).toEqual(checkpoint.print);
  hp4.beads.push(at(.2));
  hp4.backend.importCheckpoint(checkpoint);
  expect(printRelief(hp4.world).after(1).top).toBe(low);
  expect(printRelief(hp4.world).after(2).top).toBeCloseTo(low + 2e-5, 8);
  expect(printRelief(hp4.world).after(3).top).toBeCloseTo(.2, 6);
});

test('a machine goes back to before a print whose beads it has forgotten', () => {
  const hp4 = machine({ collisions: true, bounds: null }).step(5), before = saved(hp4);
  postAt(hp4);
  expect(bent(hp4.step(130))).toEqual([2, 2]);
  hp4.beads.length = 0;
  hp4.backend.importCheckpoint(before);
  expect(printRelief(hp4.world).count).toBe(0);
  expect(bent(hp4)).toEqual([0, 0]);
  expect(bent(hp4.step(200))).toEqual([0, 0]);
});

test('a print is kept while Collisions is off', () => {
  const hp4 = machine({ collisions: true, bounds: null }).step(5);
  postAt(hp4);
  const checkpoint = saved(hp4.step(130)), other = machine({ bounds: null }).step(3), third = machine({ bounds: null }).step(3);
  other.backend.importCheckpoint(checkpoint);
  expect(bent(other)).toEqual([0, 2]);
  other.backend.prepare(other.world);
  expect(bent(other)).toEqual([0, 2]);
  third.world.setResource('collisionsEnabled', true); // it has looked at a print of its own
  third.step(3).world.setResource('collisionsEnabled', false);
  third.step().backend.importCheckpoint(saved(other));
  for (const machine of [other, third]) {
    expect(bent(machine.step(50))).toEqual([0, 2]);
    machine.world.setResource('collisionsEnabled', true);
    expect(bent(machine.step(50))).toEqual([2, 2]);
  }
});

test('an engine that is prepared again goes on with the same print, at the same pace', () => {
  const run = again => {
    const hp4 = machine({ collisions: true, bounds: null }).step(5), counts = [];
    postAt(hp4);
    if (again) hp4.backend.prepare(hp4.world);
    for (let i = 0; i < 100; ++i) {
      if (again && i === 80) hp4.backend.prepare(hp4.world);
      counts.push(hp4.step().backend.lineContacts().size);
    }
    return counts;
  };
  const counts = run(false);
  expect(counts[0]).toBe(0);
  expect(counts[99]).toBe(2);
  expect(run(true)).toEqual(counts);
  // It does not bring back a print that is gone.
  const hp4 = machine({ collisions: true, bounds: null }).step(5);
  postAt(hp4);
  expect(bent(hp4.step(130))).toEqual([2, 2]);
  hp4.world.getComponent(hp4.world.query([ExtruderComponent])[0], ExtruderComponent).extrusions = [];
  hp4.backend.prepare(hp4.world);
  expect(bent(hp4.step())).toEqual([0, 0]);
  expect(bent(hp4.step(200))).toEqual([0, 0]);
});

test.each([true, false])('Realistic shows lines out of a print at once, also before the solver knows: %s', collisions => {
  const hp4 = machine({ collisions, bounds: null }).step(5), draw = drawer(hp4), id = postAt(hp4), { world } = hp4;
  expect(hp4.step().backend.lineContacts().size).toBe(0);
  expect(draw(id, 0).deep).toBeLessThan(.001);
  // Changing the setting while paused
  world.setResource('collisionsEnabled', !collisions);
  expect(draw(id, 0).deep).toBeLessThan(.001);
  expect(draw(id, 0).deep).toBeLessThan(.001);
  hp4.step(130);
  expect(hp4.backend.lineContacts().size).toBe(collisions ? 0 : 2);
  expect(draw(id, 0).deep).toBeLessThan(.001);
  // Once the solver knows, the pictures go the same way.
  if (!collisions) hp4.bends().get(id).forEach((value, i) => expect(value).toBeCloseTo(hp4.backend.lineContacts().get(id)[i], 4));
});
