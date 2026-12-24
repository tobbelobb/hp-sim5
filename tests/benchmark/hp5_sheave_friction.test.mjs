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

// Torques (N m, negative reels in): settle where the effector starts, rise, hold, descend.
const SETTLE = [-0.3, -0.25], RISE = [-0.3, -0.45], HOLD = [-0.3, -0.3], DESCEND = [-0.9, -0.05];

// `rise` steps of rise vary where the hold and the descent start.
function run(physicsSubsteps, rise) {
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
    // One Frame sets all five torques in the same step. The remote takes one command per step, so
    // five separate commands left B, C, D and I holding position as open-loop steppers for the first
    // 1-4 steps. That kick decided how the wheel bands stuck: at one substep the drops alternated
    // about Delta by 0.13-0.16 Delta in one step, and the 1300-step rise read a mean drop of
    // 0.969-0.972 Delta (by the parity of the settle's length), or 0.960-0.964 Delta with stepper
    // windings. Started in torque mode, every variant reads 0.999-1.001 Delta with any stepper model.
    const step = (count, [low, high]) => {
      remote.commands = [{ type: 'Frame', commands: ['A', 'B', 'C', 'D', 'I'].map(axis =>
        ({ type: 'SetTorqueMode', axis, torqueNm: axis === 'I' ? high : low })) }];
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
    // Speed over the last `window` steps, and each line's mean and per-step samples there.
    const travel = (count, torques, window = 100) => {
      step(count - window, torques);
      const z0 = z();
      const samples = Array.from({ length: window }, () => { step(1, torques); return sample(); });
      const mean = read => samples.reduce((sum, lines) => sum + read(lines), 0) / window;
      const lines = samples[0].map(({ drops, top }, i) => ({ top, T0: mean(s => s[i].T0), pull: mean(s => s[i].pull),
        drops: drops.map((_, k) => mean(s => s[i].drops[k])) }));
      return { speed: (z() - z0) / (window * dt), z: z(), lines, samples };
    };
    // The lines tighten where the effector starts and it stays there.
    const settled = travel(600, SETTLE);
    // Rise at 36-46 mm/s (15 mm/s at one substep): the top spools reel in, the lower spools pay out.
    const rising = travel(rise, RISE);
    // The effector stops and the wheels' bands hold it there.
    step(250, HOLD);
    const z0 = z();
    step(250, HOLD);
    const held = { moved: z() - z0, lines: sample() };
    // Descend at 144-162 mm/s (31-35 mm/s at one substep), well before the effector's equilibrium
    // near z = 0.03 m: the lower spools reel in, the top spools pay out.
    const descend = travel(250, DESCEND, 50);
    return { settled, rise: rising, held, descend };
  } finally {
    world.getResource('cableSolverBackend')?.dispose();
  }
}

function report(label, { speed, lines }) {
  console.log(`${label}${speed === undefined ? '' : ` at ${(speed * 1e3).toFixed(1)} mm/s`}:`);
  for (const { T0, drops, pull, top } of lines) console.log(`  ${top ? 'top  ' : 'lower'} T0 ${T0.toFixed(3)} N, `
    + `drops/Delta ${drops.map(d => d.toFixed(3)).join(' ')}, (F - U T0)/(Delta sum n) ${pull.toFixed(3)}`);
}

// s = +1 for the line reeling in. Tolerance on the mean drop/(s*Delta) and the mean effector pull
// (worst 0.0024), and on the drop in any single step (worst 0.013 at 4 substeps, 0.005 at one).
function checkTravel({ speed, lines, samples }, sTop, tolerance, stepTolerance) {
  assert(Math.abs(speed) > 1e-3, `the effector must travel, ${speed} m/s`);
  for (const { drops, pull, top } of lines) {
    const s = top ? sTop : -sTop;
    for (const d of drops) assert(Math.abs(d / s - 1) < tolerance, `${top ? 'top' : 'lower'} drop ${d} Delta, s = ${s}`);
    assert(Math.abs(pull / -s - 1) < tolerance, `${top ? 'top' : 'lower'} pull U T0 ${pull > 0 ? '+' : '-'} ${Math.abs(pull)} Delta sum n, s = ${s}`);
  }
  const worst = Math.max(...samples.flat().flatMap(({ drops, top }) => drops.map(d => Math.abs(d / (top ? sTop : -sTop) - 1))));
  console.log(`  largest single-step deviation ${worst.toFixed(3)} Delta`);
  assert(worst < stepTolerance, `a wheel's drop left Delta by ${worst} in one step`);
}

function checkHeld({ moved, lines }) {
  assert(Math.abs(moved) < 1e-5, `the effector crept ${moved} m while held`);
  for (const { drops } of lines) for (const d of drops) assert(Math.abs(d) <= 1.01, `held drop ${d} Delta is outside the band`);
}

const RISES = [1300, 1500, 1700];
const results = new Map();
const at = (substeps, rise) => {
  const key = `${substeps}/${rise}`;
  if (!results.has(key)) results.set(key, run(substeps, rise));
  return results.get(key);
};
function show(substeps, rise) {
  const { settled, rise: rising, held, descend } = at(substeps, rise);
  console.log(`${substeps} substep(s), ${rise} steps of rise, Delta ${delta.toFixed(4)} N; settled at z ${settled.z.toFixed(4)} m, `
    + `${(settled.speed * 1e3).toFixed(2)} mm/s`);
  report(`rise to z ${rising.z.toFixed(3)} m`, rising);
  report(`held step, moved ${held.moved.toExponential(1)} m`, held);
  report(`descend to z ${descend.z.toFixed(3)} m`, descend);
}
// Each variant settles at rest, then travels at speed through both measurement windows.
function checkStart({ settled, rise, descend }) {
  assert(Math.abs(settled.speed) < 1e-4, `the effector must start at rest, ${settled.speed} m/s`);
  assert(rise.speed > 0.01 && rise.speed < 0.06, `rise at ${rise.speed} m/s`);
  assert(descend.speed < -0.02 && descend.speed > -0.2, `descent at ${descend.speed} m/s`);
}

for (const substeps of [4, 1]) {
  for (const rise of RISES) {
    test(`T1 HP5r, ${substeps} substep(s), rise ${rise}: every lossy wheel drops Delta while the effector rises and descends`, () => {
      show(substeps, rise);
      const result = at(substeps, rise);
      checkStart(result);
      checkTravel(result.rise, 1, 0.01, 0.03);
      checkTravel(result.descend, -1, 0.01, 0.03);
    });
  }
}

test('T1 HP5r, 4 substeps: held, every wheel holds inside its band and the effector stays', () => {
  for (const rise of RISES) checkHeld(at(4, rise).held);
});

// At one substep the slower rise stops the effector at z 0.13-0.14 m, where the hold torques
// exceed what the bands hold at 4 substeps too (0.24 mm of creep from z 0.138 m).
// It should hold still there too. Until it does, 0.06-0.75 mm in 0.5 s must not get worse.
test('T1 HP5r, 1 substep: held, the effector creeps less than 1 mm', () => {
  for (const rise of RISES) {
    const { moved } = at(1, rise).held;
    assert(Math.abs(moved) < 1e-3, `the effector crept ${moved} m while held`);
  }
});
