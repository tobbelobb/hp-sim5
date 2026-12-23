import fs from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { captureFlightRecorderSnapshot } from '../../../hp-sim-3d/app/flightRecorderSnapshot.js';
import { sampleForceObservation } from '../../../hp-sim-3d/app/forceObservation.js';
import { PrintTrack } from '../../../hp-sim-3d/app/printTrack.js';
import { MAX_DRAPE_POINTS } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { AngularVelocityComponent, RigidBodyComponent, VelocityComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { LineSurfaces } from '../../../src/js/cable_joints_3d/line_surfaces.js';
import { bedSize, LINE_RADIUS, linesTouch } from '../../../src/js/cable_joints_3d/print_bed.js';
import { RenderSystem3D } from '../../../src/js/cable_joints_3d/render_system_3d.js';
import { WasmPhysicsEngine } from '../../../src/js/cable_joints_3d/wasm_physics_engine.js';

jest.mock('../../../src/js/cable_joints_3d/cable_lines_3d.js', () => ({}));

const scene = name => fs.readFileSync(`public/usd_scenes/${name}.usda`, 'utf8');
const wasm = new WebAssembly.Module(fs.readFileSync('public/wasm/cable_solver.wasm'));
// With this part, the bed is 1.6 m wide. Lines of an HP4 at home pass below its edge.
const WIDE = { minX: -.725, maxX: .725, minY: -.725, maxY: .725 };
const worlds = [];

function machine(name, { bounds = WIDE, collisions = true, ...options } = {}) {
  const made = createHeadlessWorld(scene(name), { printContact: true, ...options });
  made.world.setResource('partBounds', bounds);
  made.world.setResource('collisionsEnabled', collisions);
  made.step = (n = 1) => { for (let i = 0; i < n; ++i) made.world.update(made.dt); return made; };
  made.bends = () => made.world.getResource('cableSolverBackend').lineContacts();
  made.joint = id => made.world.getComponent(id, CableJointComponent);
  worlds.push(made.world);
  return made;
}
afterEach(() => { for (const world of worlds.splice(0)) world.getResource('cableSolverBackend').dispose(); });

const points = bends => Array.from({ length: bends.length / 3 }, (_, i) => bends.slice(3 * i, 3 * i + 3));

test('lines bend over the edge of the bed only with Collisions on', () => {
  const hp4 = machine('hp4').step(50);
  expect(hp4.bends().size).toBeGreaterThan(0);
  for (const bends of hp4.bends().values()) {
    for (const [x, y, z] of points(bends)) {
      expect(z).toBeCloseTo(LINE_RADIUS, 9);
      expect(Math.max(Math.abs(x), Math.abs(y))).toBeCloseTo(.8 + LINE_RADIUS, 9);
    }
  }
  hp4.world.setResource('collisionsEnabled', false);
  expect(hp4.step().bends().size).toBe(0);
  hp4.world.setResource('collisionsEnabled', true);
  expect(hp4.step().bends().size).toBeGreaterThan(0);
  expect(machine('hp4', { collisions: false }).step(50).bends().size).toBe(0);
});

test('the bed follows the part', () => {
  const hp4 = machine('hp4').step(20);
  expect(hp4.bends().size).toBeGreaterThan(0);
  hp4.world.setResource('partBounds', { minX: -.03, maxX: .03, minY: -.03, maxY: .03 });
  expect(hp4.step().bends().size).toBe(0);
});

test.each(['cubecorners', 'four_high_anchors', 'hp3', 'hp4', 'hp5', 'hp5_pulley_reduced', 'copacabana'])('%s clears its default bed at home', name => {
  expect(machine(name, { bounds: null }).step(5).bends().size).toBe(0);
});

// Shoves the carriage about, and returns how far the lowest line end or bend is
// above the floor at worst.
function heightWhenPushed(made, down, turn, pushes = 8) {
  const { world, step, bends, joint } = made;
  const joints = world.query([CableJointComponent]), pushed = world.query([RigidBodyComponent, VelocityComponent, AngularVelocityComponent]);
  expect(pushed.length).toBeGreaterThan(0);
  let least = Infinity, floor;
  const view = { stage: { setLayout: ({ floorZ }) => { floor = floorZ; } }, _stageMovingMembers: new Set(), workshop: {} };
  for (let push = 0; push < pushes; ++push) {
    const angle = 2.4 * push, x = Math.cos(angle), y = Math.sin(angle);
    for (let i = 0; i < 100; ++i) {
      for (const id of i < 60 ? pushed : []) {
        Object.assign(world.getComponent(id, VelocityComponent).vel, { x: 1.5 * x, y: 1.5 * y, z: -down * (push % 3) / 2 });
        Object.assign(world.getComponent(id, AngularVelocityComponent).omega, { x: -turn * y, y: turn * x, z: 0 });
      }
      step();
      RenderSystem3D.prototype._syncStage.call(view, world);
      const ends = joints.flatMap(id => [joint(id).attachmentPointA_world.z, joint(id).attachmentPointB_world.z]);
      least = Math.min(least, ...ends.map(z => z - floor), ...[...bends().values()].flatMap(points).map(point => point[2] - floor));
    }
  }
  return least;
}

// The solver has no contact between lines and the floor. That is drawn below all
// that lines run over, as long as the bed holds up the carriage.
test.each([
  ...['cubecorners', 'four_high_anchors', 'hp3', 'hp4', 'hp5', 'hp5_pulley_reduced', 'copacabana',
    'slideprinter_hexagon', 'slideprinter_multi_unit', 'slideprinter_single_pinholes'].map(name => [name, 2, 3]),
  // Only the nozzle holds this carriage up, so a push down could tip it through the bed.
  ['slideprinter', 0, 0],
])('tight lines of %s stay above the floor when the carriage is shoved about', (name, down, turn) => {
  for (const bounds of [null, WIDE]) expect(heightWhenPushed(machine(name, { bounds }), down, turn)).toBeGreaterThan(.01);
});

test.each([
  ['copacabana', 4], ['cubecorners', 4], ['four_high_anchors', 0], ['hp3', 6], ['hp5', 8],
  // The line on a wheel is outside the rim that the bed holds up.
  ['hp4', 24], ['hp5_pulley_reduced', 32],
  // Nothing but the nozzle holds up the carriage of the first.
  ['slideprinter', 3], ['slideprinter_hexagon', 0], ['slideprinter_multi_unit', 0], ['slideprinter_single_pinholes', 0],
])('it is settled before the first step that %s has %i lines that can meet the bed', (name, count) => {
  const { world, step } = machine(name), backend = world.getResource('cableSolverBackend');
  const settled = jest.spyOn(backend.transport, 'setLineContact');
  step();
  expect(backend.bedLines()).toBe(count);
  step(20);
  expect(settled).toHaveBeenCalledTimes(1);
  // Also for the same world when it is set up anew
  backend.prepare(world);
  step();
  expect(backend.bedLines()).toBe(count);
  world.setResource('collisionsEnabled', false);
  step();
  expect(backend.bedLines()).toBe(0);
});

test.each(['four_high_anchors', 'slideprinter_hexagon', 'slideprinter_multi_unit', 'slideprinter_single_pinholes'])('%s has no line that can meet the bed, whatever its size', name => {
  for (const half of [.03, .3, .725]) {
    const made = machine(name, { bounds: { minX: -half, maxX: half, minY: -half, maxY: half } }), backend = made.world.getResource('cableSolverBackend');
    const read = backend.lineContacts.bind(backend);
    if (half === .3) backend.prepare(made.step().world);
    let bent = 0;
    made.bends = () => { const bends = read(); bent += bends.size; return bends; };
    heightWhenPushed(made, 2, 3);
    expect(bent).toBe(0);
  }
});

test('a restored checkpoint leaves the carriage on the bed, or off it, as Collisions is set now', () => {
  const made = machine('four_high_anchors', { bounds: null, collisions: false }).step(), { world } = made;
  const backend = world.getResource('cableSolverBackend'), without = backend.exportCheckpoint();
  world.setResource('collisionsEnabled', true);
  const withBed = made.step() && backend.exportCheckpoint();
  backend.importCheckpoint(withBed);
  expect(backend.exportCheckpoint()).toEqual(withBed);
  backend.importCheckpoint(without);
  expect(heightWhenPushed(made, 2, 8)).toBeGreaterThan(.01);
  world.setResource('collisionsEnabled', false);
  made.step();
  backend.importCheckpoint(withBed);
  expect(heightWhenPushed(made, 2, 8)).toBeLessThan(-.05);
  // Nor does it bring contacts to a world that has none
  const bare = machine('four_high_anchors', { bounds: null, printContact: false });
  const other = bare.world.getResource('cableSolverBackend');
  other.prepare(bare.world);
  other.importCheckpoint(withBed);
  expect(heightWhenPushed(bare, 2, 8)).toBeLessThan(-.05);
});

test('without lines on the bed, contact changes nothing at all', () => {
  const run = withBed => {
    const hp4 = machine('hp4', { bounds: null });
    if (!withBed) hp4.world.getResource('cableSolverBackend')._syncLineContact = () => {};
    hp4.step(200);
    return hp4.world.query([CableJointComponent]).map(id => hp4.joint(id)).flatMap(({ restLength, constraintForceMagnitude: force, attachmentPointA_world: a, attachmentPointB_world: b }) => [restLength, force, a.x, a.y, a.z, b.x, b.y, b.z]);
  };
  expect(run(true)).toEqual(run(false));
});

test('Wasm bends lines as native does, one step at a time or many', () => {
  const native = machine('hp4').step(60), other = machine('hp4', { cableSolverBackend: new WasmPhysicsEngine(wasm) }).step(60);
  expect(other.bends().size).toBe(native.bends().size);
  for (const [joint, bends] of native.bends()) {
    other.bends().get(joint).forEach((value, i) => expect(value).toBeCloseTo(bends[i], 9));
    expect(other.joint(joint).constraintForceMagnitude).toBeCloseTo(native.joint(joint).constraintForceMagnitude, 5);
  }
});

test('the bed edge pulls on the machine: a bent line is longer, and its tension points at the edge', () => {
  const hp4 = machine('hp4').step(400);
  const [id, bends] = [...hp4.bends()].sort((p, q) => hp4.joint(q[0]).constraintForceMagnitude - hp4.joint(p[0]).constraintForceMagnitude)[0];
  const joint = hp4.joint(id), a = joint.attachmentPointA_world, b = joint.attachmentPointB_world;
  expect(joint.constraintForceMagnitude).toBeGreaterThan(5);
  expect(joint.restLength).toBeGreaterThan(a.distanceTo(b));

  const segment = captureFlightRecorderSnapshot(hp4.world).cables.flatMap(cable => cable.segments).find(({ points: p }) => p.length === 3 && Math.abs(p[0][0] - a.x) < 1e-9 && Math.abs(p[0][2] - a.z) < 1e-9 && Math.abs(p[2][0] - b.x) < 1e-9);
  expect(segment.points[1]).toEqual(bends);
  expect(segment.geometric_length).toBeGreaterThan(segment.rest_length);
  // The joint holds the largest tension along the span, and the recorded force
  // is the one at end A.
  const tensions = hp4.world.getResource('cableSolverBackend').lineTensions().get(id);
  expect(Math.max(...tensions)).toBe(joint.constraintForceMagnitude);
  expect(segment.force_n).toBe(joint.constraintForceMagnitude);
  expect(Math.hypot(...segment.force_vector_n)).toBeCloseTo(tensions[0], 9);
});

test.each(['native', 'Wasm'])('a restored checkpoint shows its own bends at once: %s', kind => {
  const hp4 = machine('hp4', kind === 'Wasm' ? { cableSolverBackend: new WasmPhysicsEngine(wasm) } : {}).step(50);
  const backend = hp4.world.getResource('cableSolverBackend');
  const checkpoint = backend.exportCheckpoint(), bends = new Map(hp4.bends());
  hp4.world.setResource('collisionsEnabled', false);
  hp4.step();
  hp4.world.setResource('collisionsEnabled', true);
  hp4.step(200);
  expect(hp4.bends()).not.toEqual(bends);
  backend.importCheckpoint(checkpoint);
  expect(hp4.bends()).toEqual(bends);
  // Also when the lines could not touch the bed until now
  hp4.world.setResource('collisionsEnabled', false);
  hp4.step();
  expect(hp4.bends().size).toBe(0);
  hp4.world.setResource('collisionsEnabled', true);
  backend.importCheckpoint(checkpoint);
  expect(hp4.bends()).toEqual(bends);
  expect(backend.exportCheckpoint().spoolStates).toEqual(checkpoint.spoolStates);
});

test('the pull that a mover reports points at the nearest bend', () => {
  const hp4 = machine('hp4').step(100), { world, remote } = hp4;
  const { axisToEntity } = remote;
  const observation = sampleForceObservation(world, axisToEntity, Object.keys(axisToEntity), { step: 100, time: .2, generation: 1 });
  const legs = observation.motors.flatMap(motor => motor.strands).filter(leg => leg.pull_unit_xyz && hp4.bends().has(leg.segment));
  expect(legs.length).toBeGreaterThan(0);
  for (const leg of legs) {
    const joint = hp4.joint(leg.segment), bend = hp4.bends().get(leg.segment);
    // The mover is above the bed, and the winches are below.
    const { attachmentPointA_world: a, attachmentPointB_world: b } = joint, from = a.z > b.z ? a : b;
    const near = a.z > b.z ? bend.slice(0, 3) : bend.slice(-3);
    const delta = [near[0] - from.x, near[1] - from.y, near[2] - from.z], length = Math.hypot(...delta);
    const tensions = world.getResource('cableSolverBackend').lineTensions().get(leg.segment);
    expect(leg.tension_n).toBe(tensions[a.z > b.z ? 0 : 1]);
    leg.pull_unit_xyz.forEach((value, i) => expect(value).toBeCloseTo(delta[i] / length, 9));
  }
});

test('a replay shows each line bent as it was', () => {
  const hp4 = machine('hp4').step();
  const track = new PrintTrack(hp4.world);
  hp4.step(20);
  const before = new Map(hp4.bends());
  track.capture(.04, true);
  hp4.world.setResource('collisionsEnabled', false);
  hp4.step(20);
  track.capture(.08, true);
  // Whatever the setting is now
  for (const now of [false, true]) {
    hp4.world.setResource('collisionsEnabled', now);
    const shown = index => track.seek(index).getResource('cableSolverBackend').lineContacts();
    expect(shown(1)).toEqual(before);
    expect(linesTouch(track.seek(1))).toBe(true);
    expect(before.size).toBeGreaterThan(0);
    expect(shown(2).size).toBe(0);
    expect(linesTouch(track.seek(2))).toBe(false);
  }
});

test('a line that touches nothing passes through', () => {
  const hp4 = createHeadlessWorld(scene('hp4'), { printContact: true });
  worlds.push(hp4.world);
  for (const id of hp4.world.query([CablePathComponent])) hp4.world.getComponent(id, CablePathComponent).touchesNothing = true;
  hp4.world.setResource('partBounds', WIDE);
  for (let i = 0; i < 20; ++i) hp4.world.update(hp4.dt);
  expect(hp4.world.getResource('cableSolverBackend').lineContacts().size).toBe(0);
});

test('Simple draws lines on the bed only when they touch it in the solver', () => {
  const hp4 = machine('hp4').step(60);
  const surfaces = new LineSurfaces();
  surfaces.update(-.3, WIDE);
  const view = { surfaces, _stageMovingMembers: new Set(), _spanLengths: new Float32Array(MAX_DRAPE_POINTS) };
  const xyz = new Float32Array(3 * MAX_DRAPE_POINTS);
  const draw = id => {
    const count = RenderSystem3D.prototype.writeSpan.call(view, hp4.world, id, xyz);
    return points([...xyz.subarray(0, 3 * count)]);
  };
  const half = bedSize(WIDE).x / 2;
  // How deep the drawn line goes into the bed
  const depth = line => {
    let deepest = 0;
    for (let i = 1; i < line.length; ++i) for (let k = 0; k <= 50; ++k) {
      const [x, y, z] = line[i].map((value, c) => line[i-1][c] + (value - line[i-1][c]) * k / 50);
      deepest = Math.max(deepest, Math.min(half - Math.abs(x), half - Math.abs(y), -z));
    }
    return deepest;
  };
  const touching = [...hp4.bends().keys()];
  for (const id of touching) expect(depth(draw(id))).toBeLessThan(1e-4);
  hp4.world.setResource('collisionsEnabled', false);
  hp4.step(200);
  expect(Math.max(...touching.map(id => depth(draw(id))))).toBeGreaterThan(.01);
});
