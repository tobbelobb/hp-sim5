// B1 sheave friction on the real HP5r reeving (planning/b1-sheave-friction-spec.md).
// Every Wheel gets bearing:frictionTorque 0.002 Nm, as autocal/tools/imperfect_machine.py
// with_wheel_bearing_friction does. With layering on the engine's wheel radius is
// radius + cablePath:halfWidth = 7.5 mm, so Delta = 0.002/0.0075 = 0.267 N per wheel.
// In torque mode, while a line travels with direction s (+1 reeling in), strand k past
// n_k lossy wheels carries T0 - s*n_k*Delta, so the line pulls the effector with
// U*T0 - s*Delta*sum(n_k). At rest every wheel holds inside its band.
import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { PositionComponent, RigidBodyComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { CablePathComponent, CableJointComponent } from '../../src/js/cable_joints_3d/cable_joints_core.js';

const torqueNm = 0.002, delta = torqueNm / (0.0065 + 0.001);
// Wheels passed from the spool, per joint, and the joints that pull the effector.
const lower = { n: [0, 0, 0, 1, 2, 2], strands: [1, 5] }; // U = 2, sum n = 2
const top = { n: [0, 1, 2, 3, 4], strands: [1, 2, 3, 4] }; // U = 4, sum n = 10

function run(physicsSubsteps) {
  const source = fs.readFileSync(new URL('../../public/usd_scenes/hp5_pulley_reduced.usda', import.meta.url), 'utf8');
  const scene = source.replace(/^(\s*def \w+ "Wheel[^"]*"[\s\S]*?\n)(\s*)(double radius\s*=.*\n)/gm,
    (_, head, indent, radius) => `${head}${indent}${radius}${indent}custom double bearing:frictionTorque = ${torqueNm}\n`);
  assert.equal(scene.match(/bearing:frictionTorque/g).length, 32);
  const { world, remote, dt } = createHeadlessWorld(scene, { physicsSubsteps });
  try {
    const body = world.query([RigidBodyComponent])[0];
    const z = () => world.getComponent(body, PositionComponent).pos.z;
    const lines = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent).jointEntities);
    const tensions = () => lines.map(joints => joints.map(j => world.getComponent(j, CableJointComponent).constraintForceMagnitude));
    const step = (count, low, high) => {
      remote.commands = ['A', 'B', 'C', 'D', 'I'].map(axis => ({ type: 'SetTorqueMode', axis, torqueNm: axis === 'I' ? high : low }));
      for (let i = 0; i < count; i++) world.update(dt);
    };
    // Per line: the drop at each lossy wheel and the effector pull over -s*Delta*sum(n_k), with s = +1 for
    // the top lines and -1 for the lower ones while the effector rises.
    const sample = () => tensions().map(t => {
      const { n, strands } = t.length === 5 ? top : lower;
      const drops = n.slice(1).flatMap((m, k) => m === n[k] ? [] : [(t[k] - t[k + 1]) / delta]);
      const pull = strands.reduce((sum, k) => sum + t[k], 0) - strands.length * t[0];
      return { T0: t[0], drops, pull: pull / (delta * strands.reduce((sum, k) => sum + n[k], 0)), top: t.length === 5 };
    });
    const travel = (count, low, high) => {
      step(count - 100, low, high);
      const z0 = z();
      step(100, low, high);
      return { speed: (z() - z0) / (100 * dt), lines: sample() };
    };
    // Rise at about 12 mm/s: the top spool reels in, the lower spools pay out.
    step(2000, 0.3, 0.4);
    const rise = travel(2000, 0.3, 0.3);
    // Step the top torque down by a third: the effector stops and the wheels' bands hold it there.
    step(1000, 0.3, 0.2);
    const z0 = z();
    step(1000, 0.3, 0.2);
    const held = { moved: z() - z0, lines: sample() };
    // Descend: the lower spools reel in, the top spool pays out.
    const descend = travel(800, 1.2, 0.05);
    return { rise, held, descend };
  } finally {
    world.getResource('cableSolverBackend')?.dispose();
  }
}

function report(label, { speed, lines }) {
  console.log(`${label}${speed === undefined ? '' : ` at ${(speed * 1e3).toFixed(1)} mm/s`}:`);
  for (const { T0, drops, pull, top } of lines) console.log(`  ${top ? 'top  ' : 'lower'} T0 ${T0.toFixed(3)} N, `
    + `drops/Delta ${drops.map(d => d.toFixed(3)).join(' ')}, (F - U T0)/(Delta sum n) ${pull.toFixed(3)}`);
}

// s = +1 for the line reeling in. Tolerance on drop/(s*Delta) and on the effector pull.
function checkTravel({ speed, lines }, sTop, tolerance) {
  assert(Math.abs(speed) > 1e-3, `the effector must travel, ${speed} m/s`);
  for (const { drops, pull, top } of lines) {
    const s = top ? sTop : -sTop;
    for (const d of drops) assert(Math.abs(d / s - 1) < tolerance, `${top ? 'top' : 'lower'} drop ${d} Delta, s = ${s}`);
    assert(Math.abs(pull / -s - 1) < tolerance, `${top ? 'top' : 'lower'} pull U T0 ${pull > 0 ? '+' : '-'} ${Math.abs(pull)} Delta sum n, s = ${s}`);
  }
}

function checkHeld({ moved, lines }) {
  assert(Math.abs(moved) < 1e-5, `the effector crept ${moved} m while held`);
  for (const { drops } of lines) for (const d of drops) assert(Math.abs(d) <= 1.01, `held drop ${d} Delta is outside the band`);
}

const results = new Map();
const at = substeps => results.get(substeps) ?? results.set(substeps, run(substeps)).get(substeps);
function show(substeps) {
  const { rise, held, descend } = at(substeps);
  console.log(`${substeps} substep(s), Delta ${delta.toFixed(4)} N`);
  report('rise', rise);
  report(`held step, moved ${held.moved.toExponential(1)} m`, held);
  report('descend', descend);
}

// Measured at 4 substeps: drop/(s Delta) 0.998-1.004 on the lower lines and 0.963-0.964 on the top lines,
// pulls 0.999-1.004 and 0.964 of -s Delta sum n.
test('HP5r lines lose Delta per worn wheel while the effector rises, 4 substeps', () => {
  show(4);
  checkTravel(at(4).rise, 1, 0.1);
});

// Measured at 4 substeps: the held effector creeps 7e-10 m, but every top line's first wheel (next to the
// spool guy) holds 1.076 Delta, outside its band: it stopped slipping, and a slipping wheel's ratio is
// set from the last step's tensions, which the spool keeps changing. In descent at 26.7 mm/s the top lines
// lose 1.077-1.083 Delta per wheel (pull 1.079), four lower lines 0.998, and the other four only 0.51-0.53
// Delta at their second wheel (pull 0.74), as at 40 solver iterations.
test('HP5r worn wheels hold inside their band and lose Delta in descent, 4 substeps',
  { todo: 'top first wheels hold 1.076 Delta at rest; half the lower lines under-slip in descent' }, () => {
    checkHeld(at(4).held);
    checkTravel(at(4).descend, -1, 0.1);
  });

// At the production single substep the held effector creeps 2e-14 m and descends at 25.7 mm/s, as at
// 4 substeps (26.7 mm/s); the ratio from the last step's tensions crept 4.5 mm and stalled at 0.8 mm/s.
test('HP5r worn wheels hold the effector and let it descend at the production single substep', () => {
  show(1);
  assert(Math.abs(at(1).held.moved) < 1e-5, `the effector crept ${at(1).held.moved} m while held`);
  assert(at(1).descend.speed < 0.9 * at(4).descend.speed, `descent at ${at(1).descend.speed} m/s`);
});

// Measured at the production single substep: in the rise the top lines lose 0.75-1.03 Delta per wheel
// and four lower lines only 0.69-0.95; held, the drops run from -1.93 to 1.44 Delta, outside the band in
// the reported forces (10 solver iterations leave them off the strains the band is checked on); in
// descent the top lines lose 0.84-1.02 Delta and four lower lines -1.3 to 1.38.
test('HP5r B1 drops at the production single substep',
  { todo: 'B1 drops are off by up to 2 Delta at one physics substep' }, () => {
    checkTravel(at(1).rise, 1, 0.1);
    checkHeld(at(1).held);
    checkTravel(at(1).descend, -1, 0.1);
  });
