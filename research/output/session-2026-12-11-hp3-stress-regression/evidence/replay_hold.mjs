// Replay the first low-torque hold from the pre-guard unified-solver runs.
// The two schedules below are the bridge commands through the first torque change.
import fs from 'node:fs';
import { parseArgs } from 'node:util';
import { createHeadlessWorld } from '../../../../hp-sim-3d/app/headlessWorld.js';
import { AngularVelocityComponent, EncoderComponent } from '../../../../src/js/cable_joints_3d/ecs.js';
import { NativePhysicsEngine } from '../../../../src/js/cable_joints_3d/native_physics_engine.js';
import { applyLegacySolverIterations, parseLegacySolverIterations } from '../../../../scripts/legacy_solver_iterations.mjs';

const protocols = {
  hp3: { axes: 'ABCD', positionSteps: [0, 552], torqueSteps: [1303, 4304], endStep: 5054, torqueNm: -0.0003 },
  hp5r: { axes: 'ABCDI', positionSteps: [0], torqueSteps: [501, 2002], endStep: 2877, torqueNm: -0.00015 },
};
const { values } = parseArgs({ options: {
  machine: { type: 'string' }, scene: { type: 'string' }, addon: { type: 'string' },
  'legacy-iterations': { type: 'string' }, substeps: { type: 'string', default: '1' },
  'zero-dry-friction': { type: 'boolean' }, 'zero-hysteresis': { type: 'boolean' },
} });
const protocol = protocols[values.machine];
const substeps = Number(values.substeps);
if (!protocol || !values.scene || !values.addon || !Number.isInteger(substeps) || substeps < 1) {
  throw new Error('Provide --machine hp3|hp5r --scene path --addon path and optionally --substeps N');
}
let scene = fs.readFileSync(values.scene, 'utf8');
if (values['zero-dry-friction']) {
  scene = scene.replace(/stepper:(coulombFriction|stictionTorque)(\s*=\s*)[^\n]+/g,
    (_match, attribute, equals) => `stepper:${attribute}${equals}0.0`);
}
if (values['zero-hysteresis']) {
  scene = scene.replace(/cablePath:hysteresisFraction(\s*=\s*)[^\n]+/g,
    (_match, equals) => `cablePath:hysteresisFraction${equals}0.0`);
}
const backend = applyLegacySolverIterations(new NativePhysicsEngine({ addonPath: values.addon }),
  parseLegacySolverIterations(values['legacy-iterations']));
const { world, remote, dt } = createHeadlessWorld(scene, {
  lineLayeringEnabled: false, closedLoopMotorsEnabled: true, physicsSubsteps: 1, cableSolverBackend: backend,
});
const axes = [...protocol.axes];
const frame = torqueMode => ({ type: 'Frame', commands: axes.map((axis, i) => {
  const driver = 40 + i;
  return torqueMode && i < axes.length - 1
    ? { type: 'SetTorqueMode', axis, driver, torqueNm: protocol.torqueNm }
    : { type: 'SetPositionMode', axis, driver };
}) });
const samples = axes.map(axis => ({ axis, angles: [], speeds: [], loads: [] }));
const windowSteps = Math.round(1 / dt);
for (let step = 0; step < protocol.endStep; step++) {
  if (protocol.positionSteps.includes(step)) remote.addCommand(frame(false));
  if (protocol.torqueSteps.includes(step)) {
    remote.addCommand(frame(true));
    world.setResource('physicsSubsteps', substeps);
  }
  world.update(dt);
  if (step < protocol.endStep - windowSteps) continue;
  const loads = world.getResource('torqueModeCableLoadTorques');
  for (const sample of samples) {
    const id = remote.axisToEntity[sample.axis][0];
    sample.angles.push(world.getComponent(id, EncoderComponent).angle * 180 / Math.PI);
    const { x, y, z } = world.getComponent(id, AngularVelocityComponent).omega;
    sample.speeds.push(Math.hypot(x, y, z));
    sample.loads.push(loads.get(id) ?? 0);
  }
}
const mean = values => values.reduce((sum, value) => sum + value, 0) / values.length;
const spread = values => Math.max(...values) - Math.min(...values);
const rms = values => Math.sqrt(mean(values.map(value => value * value)));
console.log(JSON.stringify({
  machine: values.machine, addon_sha256: backend.artifactInfo.sha256, physics_step_s: dt / substeps,
  hold_start_s: protocol.torqueSteps[0] * dt, hold_end_s: protocol.endStep * dt, sample_count: windowSteps,
  measurements: samples.map(sample => ({
    axis: sample.axis, angle_mean_deg: mean(sample.angles), angle_peak_to_peak_deg: spread(sample.angles),
    speed_rms_rad_s: rms(sample.speeds), cable_torque_mean_nm: mean(sample.loads),
    cable_torque_peak_to_peak_nm: spread(sample.loads),
  })),
}, null, 2));
backend.dispose();
