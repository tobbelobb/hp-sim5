// Drives one HP3 spool through winding and payout under changing tension in the native
// simulator and prints, per physics step, the drum's geometric stored arc, its stored material
// and the spool-side segment tension, for test_spool_parity.py to replay through SpoolStack.
import fs from 'node:fs';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { CablePathComponent, CableJointComponent, cableGeometricStoredLength } from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { RadiusComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { StepperMotorComponent } from '../../hp-sim-3d/app/hangprinter_stepper_motor.js';

const [flattening, initialTension] = process.argv.slice(2).map(Number);
const scene = fs.readFileSync(new URL('../../public/usd_scenes/hp3.usda', import.meta.url), 'utf8').replace(
  /(^\s*custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$/gm,
  `$1\n            custom double cablePath:spoolRadialFlattening = ${flattening}\n` +
  `            custom bool cablePath:strainedSpoolStorage = true\n` +
  `            custom double cablePath:initialStorageTension = ${initialTension}`);
const { world, dt } = createHeadlessWorld(scene, { lineLayeringEnabled: false, closedLoopMotorsEnabled: true });
const backend = world.getResource('cableSolverBackend');
try {
  const path = world.getComponent(world.query([CablePathComponent])[0], CablePathComponent);
  const joint = world.getComponent(path.jointEntities[0], CableJointComponent);
  const spool = joint.entityA;
  const others = world.query([StepperMotorComponent]).filter(id => id !== spool)
    .map(id => world.getComponent(id, StepperMotorComponent));
  const motor = world.getComponent(spool, StepperMotorComponent);
  motor.holdingTorque = 25.0;
  for (const m of others) { m.torqueMode = true; m.targetTorque = -0.15; }
  for (let i = 0; i < 100; i++) world.update(dt);
  const rows = [];
  const record = () => rows.push([cableGeometricStoredLength(world, path, 0), path.stored[0], joint.constraintForceMagnitude]);
  record();
  // Wind, pay out, wind further and pay out past the start, each under its own pull.
  for (const [delta, torque, steps] of [[-0.10, -0.15, 30], [-0.10, -0.6, 30], [0.12, -0.3, 30], [-0.08, -0.9, 30], [0.18, -0.2, 30]]) {
    for (const m of others) m.targetTorque = torque;
    for (let i = 0; i < steps; i++) { motor.commandedAngle += delta; world.update(dt); record(); }
    for (let i = 0; i < 60; i++) { world.update(dt); record(); }
  }
  const radius = world.getComponent(spool, RadiusComponent).radius;
  console.log(JSON.stringify({ radius, stiffness: path.stiffnessPerUnitLength, rows }));
} finally {
  backend.dispose();
}
