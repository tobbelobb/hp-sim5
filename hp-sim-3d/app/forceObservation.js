import { CableJointComponent, CablePathComponent } from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { RigidBodyMemberComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent } from './hangprinter_extruder.js';
import { StepperMotorComponent } from './hangprinter_stepper_motor.js';

function moverBodies(world, bodyOf) {
  const bodies = new Set();
  for (const id of world.query([ExtruderComponent])) {
    const { centerSources } = world.getComponent(id, ExtruderComponent);
    for (const sources of Object.values(centerSources)) {
      for (const source of sources) bodies.add(bodyOf(source));
    }
  }
  return bodies;
}

function readLeg(joint, moverAtA, moverAtB) {
  const distal = moverAtA !== moverAtB;
  const tension_n = Math.max(0, joint.constraintForceMagnitude, joint.transferredConstraintForceMagnitude);
  const leg = { distal, tension_n };
  if (distal) {
    const delta = joint.attachmentPointB_world.clone().subtract(joint.attachmentPointA_world);
    if (delta.lengthSq() > 0) {
      delta.normalize().scale(moverAtA ? 1 : -1);
      leg.pull_unit_xyz = [delta.x, delta.y, delta.z];
    }
  }
  return leg;
}

// Entity IDs are local to the scene generation. Read each path once, in its
// authored order. A drum can appear at either end or carry several paths.
function appendStrands(world, motors) {
  const bodyOf = id => world.getComponent(id, RigidBodyMemberComponent)?.bodyEntity ?? id;
  const movers = moverBodies(world, bodyOf);
  const joint = id => world.getComponent(id, CableJointComponent);
  for (const path of world.query([CablePathComponent])) {
    const segments = world.getComponent(path, CablePathComponent).jointEntities;
    if (!segments.length) continue;
    const start = joint(segments[0]).entityA;
    const end = joint(segments.at(-1)).entityB;
    const drums = [...new Set([start, end])].filter(id => motors.has(id));
    if (!drums.length) continue;
    for (const segment of segments) {
      const current = joint(segment);
      const leg = readLeg(current, movers.has(bodyOf(current.entityA)), movers.has(bodyOf(current.entityB)));
      for (const drum of drums) {
        const proximal = (drum === start && segment === segments[0]) || (drum === end && segment === segments.at(-1));
        if (proximal || leg.distal) motors.get(drum).strands.push({ path, segment, proximal, ...leg });
      }
    }
  }
}

export function sampleForceObservation(world, axisToEntity, axes, clock) {
  if (!axes?.length || !clock?.step || !Number.isFinite(clock.time)
      || world.getResource('kinematicMotors') === true) return undefined;
  const motors = new Map();
  for (const axis of new Set(axes)) {
    const mapped = axisToEntity?.[axis];
    for (const entity of Array.isArray(mapped) ? mapped : [mapped]) {
      const motor = world.getComponent(entity, StepperMotorComponent);
      if (motor) motors.set(entity, {
        axis, entity, commanded_torque_nm: motor.torqueMode ? motor.targetTorque : null,
        realized_motor_torque_nm: motor.driveTorque, strands: [],
      });
    }
  }
  if (!motors.size) return undefined;
  appendStrands(world, motors);
  return { version: 1, source: 'simulator', clock: clock.source ?? 'simulation',
    generation: clock.generation, step: clock.step, time_ms: clock.time * 1000, motors: [...motors.values()] };
}
