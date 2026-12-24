import { OrientationComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { getRigidBodyMemberComponent } from '../../src/js/cable_joints_3d/rigid_bodies.js';
import Quaternion from '../../src/js/cable_joints_3d/quaternion.js';

export function getRigidBodyMemberSpoolFrame(world, entityId, spoolState) {
  const member = getRigidBodyMemberComponent(world, entityId);
  if (!member?.localOrientation) return null;
  const bodyOrientation = world.getComponent(member.bodyEntity, OrientationComponent)?.quaternion;
  if (!bodyOrientation) return null;
  const bodyInverse = bodyOrientation.clone().conjugate().normalize();
  const localReferenceOrientation = new Quaternion()
    .multiplyQuaternions(bodyInverse, spoolState.referenceOrientation)
    .normalize();
  const worldOrientation = new Quaternion()
    .multiplyQuaternions(bodyOrientation, member.localOrientation)
    .normalize();
  return {
    member,
    bodyOrientation,
    worldOrientation,
    localSpoolState: {
      axisLocal: spoolState.axisLocal,
      referenceOrientation: localReferenceOrientation,
    },
  };
}

// A closed-loop motor's servo drive (M2): the engine's entity slots 167–178, in
// this order, read from USD `servo:*` attributes (servo:torqueConstant, …).
export const SERVO_KEYS = Object.freeze(['servoTorqueConstant', 'servoGearRatio', 'servoCurrentLimit', 'servoPhaseResistance', 'servoPhaseInductance', 'servoPolePairs', 'servoBusVoltage', 'servoCurrentBandwidth', 'servoVelocityLimit', 'servoPosGain', 'servoVelGain', 'servoVelIntegratorGain']);

export class StepperMotorComponent {
  constructor(
    commandedAngle = 0.0,
    deltaAngle = 0.0,
    holdingTorque = 0.5,
    numPolePairs = 50,
    dampingCoeff = 0.01,
    maxSpeedRad = 600
  ) {
    this.commandedAngle = commandedAngle;
    this.deltaAngle = deltaAngle;
    this.holdingTorque = holdingTorque;
    this.numPolePairs = numPolePairs;
    this.dampingCoeff = dampingCoeff;
    this.maxSpeedRad = maxSpeedRad;
    this.torqueMode = false;
    this.targetTorque = 0.0;
    this.closedLoop = false;
    this.missedSteps = 0;
    this.currentMissedSteps = 0;
    this.missedStepEncoderOffset = null;
    // Closed-loop servo state, kept across world rebuilds such as grabs.
    this.servoEngaged = false;
    this.servoIntegralTorque = 0.0;
    this.servoError = 0.0;
    // A servo drive's motor torque (N·m), lagging its command.
    this.servoTorque = 0.0;
    // Readback: the drive's torque k_t·I, written by the physics engine.
    this.driveTorque = 0.0;
  }
}
