import Vector3 from '../../src/js/cable_joints_3d/vector3.js';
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

// `bends` are the points where the leg bends over something it touches, as flat
// xyz from end A to end B, and `tensions` those at the ends. The mover feels the
// pull at its own end, towards the nearest bend.
function readLeg(joint, moverAtA, moverAtB, bends, tensions) {
  const distal = moverAtA !== moverAtB;
  const tension_n = tensions?.[moverAtA ? 0 : 1] ?? Math.max(0, joint.constraintForceMagnitude, joint.transferredConstraintForceMagnitude);
  const leg = { distal, tension_n };
  if (distal) {
    const [mover, other] = moverAtA ? [joint.attachmentPointA_world, joint.attachmentPointB_world]
      : [joint.attachmentPointB_world, joint.attachmentPointA_world];
    const next = bends ? new Vector3(...moverAtA ? bends.slice(0, 3) : bends.slice(-3)) : other;
    const delta = next.clone().subtract(mover);
    if (delta.lengthSq() > 0) {
      delta.normalize();
      leg.pull_unit_xyz = [delta.x, delta.y, delta.z];
    }
  }
  return leg;
}

// Entity IDs are local to the scene generation. Read each path once, in its
// authored order. A drum can appear at either end or carry several paths.
// A proximal strand also reports `drum_stored_rest_m`: the unstretched material of that path
// stored on the drum (the path's `stored` entry at that end). It is simulator truth for
// evaluating Autocal's S5/S6 material replay, which never consumes it.
function appendStrands(world, motors) {
  const bodyOf = id => world.getComponent(id, RigidBodyMemberComponent)?.bodyEntity ?? id;
  const movers = moverBodies(world, bodyOf);
  const joint = id => world.getComponent(id, CableJointComponent);
  const backend = world.getResource('cableSolverBackend');
  const bends = backend?.lineContacts?.(), tensions = backend?.lineTensions?.();
  for (const path of world.query([CablePathComponent])) {
    const component = world.getComponent(path, CablePathComponent);
    const segments = component.jointEntities;
    if (!segments.length) continue;
    const start = joint(segments[0]).entityA;
    const end = joint(segments.at(-1)).entityB;
    const drums = [...new Set([start, end])].filter(id => motors.has(id));
    if (!drums.length) continue;
    for (const segment of segments) {
      const current = joint(segment);
      const leg = readLeg(current, movers.has(bodyOf(current.entityA)), movers.has(bodyOf(current.entityB)), bends?.get(segment), tensions?.get(segment));
      for (const drum of drums) {
        const proximal = (drum === start && segment === segments[0]) || (drum === end && segment === segments.at(-1));
        const stored = proximal ? component.stored?.[segment === segments[0] && drum === start ? 0 : segments.length] : undefined;
        motors.get(drum).strands.push({ path, segment, proximal, ...leg,
          ...(Number.isFinite(stored) && { drum_stored_rest_m: stored }) });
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
