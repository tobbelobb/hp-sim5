// Per-step drops on slipping worn wheels while the HP5r effector rises in torque mode.
// From the repository root, with HP_SIM5_NATIVE_ENGINE naming the addon under test:
//   node research/output/session-2026-12-22-worn-wheel-chatter/probe.mjs --settle=-0.25 [--substeps 1] [--closed-loop]
import fs from 'node:fs';
import { parseArgs } from 'node:util';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { PositionComponent, RigidBodyComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';

const { values } = parseArgs({ options: { settle: { type: 'string', default: '-0.25' },
  substeps: { type: 'string', default: '1' }, 'closed-loop': { type: 'boolean', default: false } } });
const torqueNm = 0.002, delta = torqueNm / 0.0075;
const scene = fs.readFileSync(new URL('../../../public/usd_scenes/hp5_pulley_reduced.usda', import.meta.url), 'utf8')
  .replace(/^(\s*def \w+ "Wheel[^"]*"[\s\S]*?\n)(\s*)(double radius\s*=.*\n)/gm,
    (_, head, indent, radius) => `${head}${indent}${radius}${indent}custom double bearing:frictionTorque = ${torqueNm}\n`);
const { world, remote } = createHeadlessWorld(scene, { physicsSubsteps: Number(values.substeps),
  closedLoopMotorsEnabled: values['closed-loop'] });
const body = world.query([RigidBodyComponent])[0];
const z = () => world.getComponent(body, PositionComponent).pos.z;
const lines = world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent).jointEntities);
const run = (steps, lower, top, visit) => {
  remote.commands = [...'ABCDI'].map(axis => ({ type: 'SetTorqueMode', axis, torqueNm: axis === 'I' ? top : lower }));
  for (let i = 0; i < steps; i++) { world.update(0.002); visit?.(i); }
};
run(600, -0.3, Number(values.settle));
const settledZ = z(), errors = [];
let outside = 0;
run(1700, -0.3, -0.45, i => {
  if (i < 900) return;
  let worst = 0;
  for (const joints of lines) {
    const t = joints.map(j => world.getComponent(j, CableJointComponent).constraintForceMagnitude);
    const lossy = t.length === 5 ? [0, 1, 2, 3] : [2, 3], s = t.length === 5 ? 1 : -1;
    for (const k of lossy) {
      const error = (t[k] - t[k + 1]) / delta / s - 1;
      errors.push(error);
      worst = Math.max(worst, Math.abs(error));
    }
  }
  if (worst > 0.03) outside += 1;
});
world.getResource('cableSolverBackend')?.dispose();
console.log(JSON.stringify({ ...values, settledZmm: +(settledZ * 1000).toFixed(3),
  meanError: +(errors.reduce((a, b) => a + b) / errors.length).toFixed(5),
  worstStep: +Math.max(...errors.map(Math.abs)).toFixed(3), stepsOutside3Pct: +(outside / 8).toFixed(1) }));
