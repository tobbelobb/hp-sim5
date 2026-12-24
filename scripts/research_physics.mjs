// Fixed-step native Rust physics, with JS command and observation adapters.
// Python owns collection/lifecycle and uses these detached states only for telemetry.
import { sampleForceObservation } from '../hp-sim-3d/app/forceObservation.js';
import fs from 'node:fs';
import readline from 'node:readline';
import { PositionComponent, OrientationComponent, VelocityComponent, AngularVelocityComponent,
  EncoderComponent, RigidBodyMemberComponent, SceneEntityInfoComponent, RadiusComponent,
  MachineTagComponent, RenderableComponent } from '../src/js/cable_joints_3d/ecs.js';
import { CableJointComponent, CablePathComponent } from '../src/js/cable_joints_3d/cable_joints_core.js';
import { getEntityWorldOrientation } from '../src/js/cable_joints_3d/rigid_bodies.js';
import { SpoolStateComponent } from '../hp-sim-3d/app/hangprinter_spools.js';
import { cableTargetLengthDelta } from '../hp-sim-3d/app/flightRecorderSnapshot.js';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { StepperMotorComponent } from '../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { ExtruderComponent, estimateEffectorRotation } from '../hp-sim-3d/app/hangprinter_extruder.js';
import { setClosedLoopMotorFeatureFlags } from '../hp-sim-3d/app/closed-loop-flags.js';
import { setPhysicsSubsteps } from '../hp-sim-3d/app/physics-substeps.js';
import { closedLoopServoSpeedupOf, collectionServoSpeedup, reportedServoSpeedup, setClosedLoopServoSpeedup }
  from '../hp-sim-3d/app/servo-tracking.js';

// Keep stdout strictly a request/reply protocol, including scene-load warnings.
console.log = console.warn = (...args) => console.error(...args);
// The native collector's world is a collection world: closed-loop motors on
// the scenes' ODrive drives (servo-tracking.js COLLECTION_SERVO_SPEEDUP), as
// collect_sweep_data.mjs asks of the browser and Autocal's headless simulator.
// argv[5], JSON, overrides closedLoopMotorsEnabled and closedLoopServoSpeedup.
const initialSettings = JSON.parse(process.argv[5] || '{}');
const { world, remote } = createHeadlessWorld(fs.readFileSync(process.argv[2], 'utf8'), {
  lineLayeringEnabled: process.argv[3] !== 'false',
  closedLoopMotorsEnabled: initialSettings.closedLoopMotorsEnabled ?? true,
  closedLoopServoSpeedup: collectionServoSpeedup(initialSettings.closedLoopServoSpeedup),
  scenePrimPath: process.argv[4] || undefined, requireRrfTimestep: false,
});
world.systems.find(system => system.constructor.name === 'ExtruderSystem')?.update(world, 0);
let step = 0;
let physicsWallS = 0;
const xyz = v => [v.x, v.y, v.z];
const xyzw = q => [q.x, q.y, q.z, q.w];
function effectorOrientations(extruder) {
  return Object.fromEntries(Object.entries(extruder.machineEffectorCenters).map(([machine, center]) => {
    const sources = extruder.centerSources[machine] ?? [];
    const body = world.getComponent(sources[0], RigidBodyMemberComponent)?.bodyEntity;
    const commonBody = body != null && sources.every(id =>
      world.getComponent(id, RigidBodyMemberComponent)?.bodyEntity === body);
    const rotation = (commonBody ? getEntityWorldOrientation(world, body) : null)
      ?? estimateEffectorRotation(extruder.centerSourceOffsets[machine], center, sources, world);
    return [machine, xyzw(rotation)];
  }));
}
const fields = [
  [PositionComponent, c => ({pos: xyz(c.pos)})],
  [OrientationComponent, c => ({quaternion: xyzw(c.quaternion)})],
  [VelocityComponent, c => ({vel: xyz(c.vel)})],
  [AngularVelocityComponent, c => ({omega: xyz(c.omega)})],
  [EncoderComponent, c => ({angle: c.angle, axis: xyz(c.axis)})],
  [RigidBodyMemberComponent, c => ({body_entity: c.bodyEntity, local_position: xyz(c.localPosition), local_orientation: xyzw(c.localOrientation)})],
  [StepperMotorComponent, c => ({commanded_angle: c.commandedAngle, delta_angle: c.deltaAngle,
    torque_mode: c.torqueMode, target_torque: c.targetTorque, missed_steps: c.missedSteps,
    current_missed_steps: c.currentMissedSteps, missed_step_encoder_offset: c.missedStepEncoderOffset ?? null})],
  [CableJointComponent, c => ({rest_length: c.restLength, attachment_point_a_world: xyz(c.attachmentPointA_world),
    attachment_point_b_world: xyz(c.attachmentPointB_world), constraint_lambda: c.constraintLambda,
    constraint_force: xyz(c.constraintForce), constraint_force_magnitude: c.constraintForceMagnitude,
    transferred_constraint_force_magnitude: c.transferredConstraintForceMagnitude})],
  [CablePathComponent, c => ({stored: c.stored, cable_half_width: c.cableHalfWidth, link_types: c.linkTypes,
    joint_entities: c.jointEntities, target_length_delta: cableTargetLengthDelta(world, c)})],
  [SpoolStateComponent, c => ({axis: c.axis})],
  [RadiusComponent, c => ({radius: c.radius})],
  [MachineTagComponent, c => ({id: c.id})],
  [SceneEntityInfoComponent, c => ({name: c.name, tags: c.tags})],
  [RenderableComponent, c => ({shape: c.shape, color: c.color})],
  [ExtruderComponent, c => ({extrusions: c.extrusions, machine_effector_orientations: effectorOrientations(c),
    ...Object.fromEntries(['machineEffectorCenters', 'machineCenters', 'machineTips', 'machineColdEnds'].map(key => [
      key.replace(/[A-Z]/g, s => '_' + s.toLowerCase()),
      Object.fromEntries(Object.entries(c[key]).map(([name, v]) => [name, xyz(v)])),
    ]))})],
];
function state() {
  const forceObservation = sampleForceObservation(world, remote.axisToEntity, Object.keys(remote.axisToEntity),
    { step, time: step * world.getResource('dt'), source: 'native.fixedStep' });
  return {forceObservation, step, dt_s: world.getResource('dt'), physics_engine: world.getResource('physicsEngine'), physics_artifact: world.getResource('physicsArtifact'), physics_wall_s: physicsWallS, queue_length: remote.getQueueLength(),
    identities: world.query([SceneEntityInfoComponent]).map(id => [id, world.getComponent(id, SceneEntityInfoComponent).name]),
    axes: Object.fromEntries(Object.entries(remote.axisToEntity).map(([axis, ids]) => [axis, ids])),
    cable_half_widths: [...new Set(world.query([CablePathComponent]).map(id => world.getComponent(id, CablePathComponent).cableHalfWidth))].sort((a,b)=>a-b),
    layering_flags: Object.fromEntries(['enableLayering','layeringFrictionEffectiveRadius','layeringRenderWraps'].map(key => [key, world.getResource(key)])),
    scene_generation: world.getResource('sceneGeneration') ?? null,
    simulation_settings: { closedLoopMotorsEnabled: world.getResource('closedLoopMotorsEnabled') === true,
      closedLoopServoSpeedup: reportedServoSpeedup(closedLoopServoSpeedupOf(world)),
      physicsSubsteps: world.getResource('physicsSubsteps') ?? 1 },
    components: fields.map(([type, read]) => [type.name, world.query([type]).map(id => [id, read(world.getComponent(id, type))])])};
}
for await (const line of readline.createInterface({input: process.stdin})) {
  try {
    const request = JSON.parse(line);
    if (request.dt_s != null) {
      if (!Number.isFinite(request.dt_s) || request.dt_s <= 0 || step) throw new Error('Set a positive finite timestep before stepping');
      world.setResource('dt', request.dt_s);
    }
    if (request.steps != null && (!Number.isInteger(request.steps) || request.steps < 0 || request.steps > 50)) {
      throw new Error('Worker advances are bounded to 50 fixed steps');
    }
    if (request.settings?.physicsSubsteps !== undefined) setPhysicsSubsteps(world, request.settings.physicsSubsteps);
    if (request.settings?.closedLoopServoSpeedup !== undefined) {
      setClosedLoopServoSpeedup(world, request.settings.closedLoopServoSpeedup);
    }
    if (typeof request.settings?.closedLoopMotorsEnabled === 'boolean') {
      setClosedLoopMotorFeatureFlags(world, request.settings.closedLoopMotorsEnabled);
    }
    if (request.clear_commands) remote.clearCommandQueue();
    for (const command of request.commands ?? []) remote.addCommand(command);
    const started = performance.now();
    for (let i = 0; i < (request.steps ?? 0); i++) { world.update(world.getResource('dt')); step++; }
    physicsWallS += (performance.now() - started) / 1000;
    process.stdout.write(JSON.stringify(state(), (key, value) => {
      if (typeof value === 'number' && !Number.isFinite(value)) throw new Error(`Non-finite physics observation: ${key}`);
      return value;
    }) + '\n');
  } catch (error) { process.stdout.write(JSON.stringify({error: error.message}) + '\n'); }
}
