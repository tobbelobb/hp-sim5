import Vector3 from './vector3.js';
import Quaternion from './quaternion.js';
import { buildPlaneBasis, signedArcLengthOnWheel } from './geometry3.js';
import {
  RadiusComponent,
  RigidBodyMemberComponent,
  HybridKnotAngleComponent,
  layeringEnabled,
} from './ecs.js';
import {
  computeWorldAttachment,
  getEntityWorldOrientation,
  getEntityWorldPosition,
} from './rigid_bodies.js';

export const linecolor1 = '#FFFF00';
export const KNOT_SPAN = Math.PI / 30.0;

const EPSILON = 1e-9;
const DEFAULT_PLANE_NORMAL = new Vector3(0, 0, 1);

export class CableLinkComponent {
  constructor(x = 0, y = 0, z = 0, orientation = null, planeNormal = null, planeNormalLocal = null) {
    this.prevCableAttachmentTimePos = new Vector3(x, y, z);
    this.prevCableAttachmentTimeOrientation = orientation ? orientation.clone() : new Quaternion();
    this.prevCableAttachmentTimeLocalOrientation = orientation ? orientation.clone() : new Quaternion();
    this.cablePlaneNormal = planeNormal ? planeNormal.clone() : new Vector3(0, 0, 1);
    this.cablePlaneNormalLocal = planeNormalLocal ? planeNormalLocal.clone().normalize() : null;
  }
}

// A swivel pulley's fixed mount: the line arrives along `axis` (world, unit)
// at `entry` (world). The physics turns the wheel about the axis towards the
// line leaving it and writes its centre and plane to Position/CableLink.
export class SwivelPulleyComponent {
  constructor(entry, axis) {
    this.entry = entry.clone();
    this.axis = axis.clone().normalize();
  }
}

export class CableJointComponent {
  constructor(entityA, entityB, restLength, attachmentPointA_world, attachmentPointB_world) {
    this.entityA = entityA;
    this.entityB = entityB;
    this.restLength = restLength;
    this.attachmentPointA_world = attachmentPointA_world.clone();
    this.attachmentPointB_world = attachmentPointB_world.clone();
    this.constraintLambda = 0.0;
    this.constraintForce = new Vector3(0, 0, 0);
    this.constraintForceMagnitude = 0.0;
    this.transferredConstraintForceMagnitude = 0.0;
  }

  static fromWorld(entityA, entityB, restLength, attachmentPointA_world, attachmentPointB_world) {
    return new CableJointComponent(entityA, entityB, restLength, attachmentPointA_world, attachmentPointB_world);
  }

  static fromLocal(world, entityA, entityB, restLength, attachmentPointA_local, attachmentPointB_local) {
    return new CableJointComponent(
      entityA,
      entityB,
      restLength,
      computeWorldAttachment(world, entityA, attachmentPointA_local),
      computeWorldAttachment(world, entityB, attachmentPointB_local),
    );
  }
}

export class CablePathComponent {
  constructor(
    world,
    jointEntities = [],
    linkTypes = [],
    cw = [],
    stiffnessPerUnitLength = 1e6,
    stored = null,
    cableHalfWidth = 0.0,
    dampingPerUnitLength = 0.0,
    { initialLayeringEnabled = layeringEnabled(world) } = {},
  ) {
    this.totalRestLength = 0.0;
    this.jointEntities = jointEntities;
    this.linkTypes = linkTypes;
    this.cw = cw;
    // Axial stiffness EA (N) and damping (N*s): a span of rest length L has
    // spring constant EA / L and damping coefficient B / L.
    this.stiffnessPerUnitLength = stiffnessPerUnitLength;
    this.compliancePerUnitLength = 1.0 / stiffnessPerUnitLength;
    // Series structural compliance along the cable path in m/N (L3; never wound onto spools S4).
    this.seriesCompliance = 0.0;
    this.dampingPerUnitLength = Number.isFinite(dampingPerUnitLength) ? Math.max(0.0, dampingPerUnitLength) : 0.0;
    this.hysteresisFraction = 0.0;
    this.hysteresisRecoveryTime = 0.0;
    // Per-cable spool constitutive overrides (null inherits world resources).
    this.spoolRadialFlattening = null;
    this.strainedSpoolStorage = null;
    this.initialStorageTension = 0.0;
    // Serialized spool winding history (Float64Array) preserved across re-prepare, checkpoints, and backend swaps.
    this.spoolHistory = null;
    // The spring of a mouse grab is no line in the machine: things do not stop it.
    this.touchesNothing = false;
    this.stored = new Array(cw.length).fill(0.0);
    this.cableHalfWidth = Number.isFinite(cableHalfWidth) ? Math.max(0.0, cableHalfWidth) : 0.0;
    const initialHalfWidth = initialLayeringEnabled ? this.cableHalfWidth : 0.0;

    for (const jointId of jointEntities) {
      this.totalRestLength += world.getComponent(jointId, CableJointComponent).restLength;
    }
    for (let i = 0; i < jointEntities.length - 1; i++) {
      const joint_i = world.getComponent(jointEntities[i], CableJointComponent);
      const joint_next = world.getComponent(jointEntities[i + 1], CableJointComponent);
      const linkId = joint_i.entityB;
      if (linkId !== joint_next.entityA) {
        console.warn("CablePathComponent constructor: Links don't match up. There's something wrong with this cable path.");
        return;
      }
      if (linkTypes[i + 1] === 'rolling') {
        const center = getEntityWorldPosition(world, linkId);
        const radius = world.getComponent(linkId, RadiusComponent).radius + initialHalfWidth;
        const arc = signedArcLengthOnWheel(
          joint_i.attachmentPointB_world,
          joint_next.attachmentPointA_world,
          center,
          radius,
          cw[i + 1],
          _getPlaneNormal(world, linkId),
          true,
        );
        this.stored[i + 1] = arc;
        this.totalRestLength += arc;
      }
    }

    if (stored !== null) {
      for (let i = 0; i < this.stored.length; i++) {
        if (stored[i] !== null) {
          this.totalRestLength += stored[i] - this.stored[i];
          this.stored[i] = stored[i];
        }
      }
    }

    const lastLinkIndex = this.linkTypes.length - 1;
    if (lastLinkIndex >= 0) {
      _ensureHybridKnotAngleComponentForEndpoint(world, this, 0, initialHalfWidth);
      if (lastLinkIndex !== 0) {
        _ensureHybridKnotAngleComponentForEndpoint(world, this, lastLinkIndex, initialHalfWidth);
      }
    }
  }
}

function _getPlaneNormal(world, entityId) {
  const linkComp = world.getComponent(entityId, CableLinkComponent);
  if (linkComp?.cablePlaneNormalLocal) {
    const localAxis = linkComp.cablePlaneNormalLocal.clone();
    const orientation = getEntityWorldOrientation(world, entityId);
    if (orientation && typeof orientation.transformVector === 'function') {
      const worldAxis = orientation.transformVector(localAxis);
      if (worldAxis.lengthSq() > EPSILON) return worldAxis.normalize();
    }
    if (localAxis.lengthSq() > EPSILON) return localAxis.normalize();
  }
  return linkComp?.cablePlaneNormal || DEFAULT_PLANE_NORMAL;
}

function _normalizeAngleSigned(angle) {
  const twoPi = 2.0 * Math.PI;
  let wrapped = angle;
  while (wrapped > Math.PI) wrapped -= twoPi;
  while (wrapped < -Math.PI) wrapped += twoPi;
  return wrapped;
}

function _localTwistAngle(quaternion, axisLocal) {
  if (!quaternion) return 0.0;
  const axis = axisLocal?.clone?.().normalize?.() || DEFAULT_PLANE_NORMAL.clone();
  const proj = quaternion.x * axis.x + quaternion.y * axis.y + quaternion.z * axis.z;
  const twist = new Quaternion(axis.x * proj, axis.y * proj, axis.z * proj, quaternion.w);
  if (twist.lengthSq() <= EPSILON) return 0.0;
  twist.normalize();
  const sinHalf = twist.x * axis.x + twist.y * axis.y + twist.z * axis.z;
  return _normalizeAngleSigned(2.0 * Math.atan2(sinHalf, twist.w));
}

function _orientationAngleAroundAxis(quaternion, axis) {
  if (!quaternion) return 0.0;
  const basis = buildPlaneBasis(axis);
  const rotatedU = quaternion.transformVector(basis.u);
  const projected = rotatedU.clone().subtract(basis.n, rotatedU.dot(basis.n));
  if (projected.lengthSq() <= EPSILON) return 0.0;
  projected.normalize();
  return Math.atan2(projected.dot(basis.v), projected.dot(basis.u));
}

function _orientationAngleForEntity(world, entityId, quaternion, localQuaternion = null) {
  const linkComp = world.getComponent(entityId, CableLinkComponent);
  if (linkComp?.cablePlaneNormalLocal) {
    return _localTwistAngle(localQuaternion || quaternion, linkComp.cablePlaneNormalLocal);
  }
  return _orientationAngleAroundAxis(quaternion, _getPlaneNormal(world, entityId));
}

function _attachmentRelativeOrientationForEntity(world, entityId, center, attachmentPoint, quaternion, orientationAngle, localQuaternion) {
  if (!center || !attachmentPoint) return null;
  const linkComp = world.getComponent(entityId, CableLinkComponent);
  const relWorld = attachmentPoint.clone().subtract(center);
  if (linkComp?.cablePlaneNormalLocal) {
    const q = quaternion ?? getEntityWorldOrientation(world, entityId);
    if (!q) return null;
    const relLocal = q.clone().conjugate().normalize().transformVector(relWorld);
    const basisLocal = buildPlaneBasis(linkComp.cablePlaneNormalLocal);
    return Math.atan2(relLocal.dot(basisLocal.v), relLocal.dot(basisLocal.u));
  }
  const basis = buildPlaneBasis(_getPlaneNormal(world, entityId));
  const worldAngle = Math.atan2(relWorld.dot(basis.v), relWorld.dot(basis.u));
  const resolvedAngle = Number.isFinite(orientationAngle)
    ? orientationAngle
    : _orientationAngleForEntity(world, entityId, quaternion ?? getEntityWorldOrientation(world, entityId), localQuaternion);
  return _normalizeAngleSigned(worldAngle - resolvedAngle);
}

function _layerWrapParams(r0, dr, rampLength, layerIndex) {
  const twoPi = 2.0 * Math.PI;
  const rn = r0 + dr * layerIndex;
  let dPhiRamp = 0.0;
  if (rampLength > EPSILON) {
    dPhiRamp = Math.max(0.0, Math.min(twoPi, rampLength / (rn + 0.5 * dr)));
  }
  const phiConst = twoPi - dPhiRamp;
  const Lconst = rn * phiConst;
  return { rn, dPhiRamp, phiConst, Lconst, Lwrap: Lconst + dPhiRamp * (rn + 0.5 * dr) };
}

export function thetaToStoredLength(theta, baseRadius, halfWidth, rampLength) {
  if (!Number.isFinite(theta) || Math.abs(theta) <= EPSILON) return 0.0;
  if (theta < 0.0) return -thetaToStoredLength(-theta, baseRadius, halfWidth, rampLength);

  const r0 = baseRadius + halfWidth;
  const dr = 2.0 * halfWidth;
  if (!(r0 > EPSILON) || !(dr > EPSILON)) {
    return (Number.isFinite(baseRadius) ? Math.max(baseRadius, 0.0) : 0.0) * theta;
  }

  const Lramp = Math.max(0.0, rampLength ?? 0.0);
  const twoPi = 2.0 * Math.PI;
  const MAX_LAYERS = 2048;
  let remaining = theta;
  let stored = 0.0;
  let n = 0;
  while (remaining > twoPi + EPSILON && n < MAX_LAYERS) {
    stored += _layerWrapParams(r0, dr, Lramp, n).Lwrap;
    remaining -= twoPi;
    n += 1;
  }
  if (n >= MAX_LAYERS) return stored + (r0 + dr * MAX_LAYERS) * remaining;

  const wrap = _layerWrapParams(r0, dr, Lramp, n);
  const phi = Math.max(0.0, Math.min(twoPi, remaining));
  if (!(wrap.dPhiRamp > EPSILON) || phi <= wrap.phiConst + EPSILON) {
    return stored + wrap.rn * Math.min(wrap.phiConst, phi);
  }
  const x = phi - wrap.phiConst;
  return stored + wrap.Lconst + wrap.rn * x + (dr / (2.0 * wrap.dPhiRamp)) * x * x;
}

export function storedToRadiusAndTheta(storedLength, baseRadius, halfWidth, rampLength) {
  const stored = Math.max(0.0, storedLength ?? 0.0);
  const twoPi = 2.0 * Math.PI;
  const r0 = baseRadius + halfWidth;
  const dr = 2.0 * halfWidth;
  const Lramp = Math.max(0.0, rampLength ?? 0.0);

  if (!(r0 > EPSILON) || !(dr > EPSILON)) {
    const linearRadius = Number.isFinite(baseRadius) ? Math.max(baseRadius, 0.0) : 0.0;
    const theta = linearRadius > EPSILON ? (stored / linearRadius) : 0.0;
    return { radius: linearRadius, theta, layer: 0, phi: theta, inRamp: false };
  }

  let s = stored;
  let thetaBase = 0.0;
  const MAX_LAYERS = 2048;
  for (let n = 0; n < MAX_LAYERS; n += 1) {
    const wrap = _layerWrapParams(r0, dr, Lramp, n);
    if (s > wrap.Lwrap + EPSILON) {
      s -= wrap.Lwrap;
      thetaBase += twoPi;
      continue;
    }
    if (s <= wrap.Lconst + EPSILON || !(wrap.dPhiRamp > EPSILON)) {
      const phi = wrap.rn > EPSILON ? Math.min(wrap.phiConst, s / wrap.rn) : 0.0;
      return { radius: wrap.rn, theta: thetaBase + phi, layer: n, phi, inRamp: false };
    }
    const sRamp = Math.max(0.0, s - wrap.Lconst);
    const a = dr / (2.0 * wrap.dPhiRamp);
    const x = Math.max(0.0, Math.min(wrap.dPhiRamp, (-wrap.rn + Math.sqrt(Math.max(0.0, wrap.rn * wrap.rn + 4.0 * a * sRamp))) / (2.0 * a)));
    return {
      radius: wrap.rn + dr * (x / wrap.dPhiRamp),
      theta: thetaBase + wrap.phiConst + x,
      layer: n,
      phi: wrap.phiConst + x,
      inRamp: true,
    };
  }
  return { radius: r0 + dr * MAX_LAYERS, theta: thetaBase, layer: MAX_LAYERS, phi: 0.0, inRamp: false };
}

function _storedToThetaSigned(storedLength, baseRadius, halfWidth, rampLength) {
  if (!Number.isFinite(storedLength) || Math.abs(storedLength) <= EPSILON) return 0.0;
  return storedLength < 0.0
    ? -storedToRadiusAndTheta(-storedLength, baseRadius, halfWidth, rampLength).theta
    : storedToRadiusAndTheta(storedLength, baseRadius, halfWidth, rampLength).theta;
}

// Authoritative geometric drum occupancy for a link (delegates to Rust when spool physics is active).
export function cableGeometricStoredLength(world, path, linkIndex) {
  const geom = world?.getResource?.('cableSolverBackend')?.spoolGeomStored?.(path, linkIndex);
  return Number.isFinite(geom) ? geom : (path?.stored?.[linkIndex] ?? 0.0);
}

// Predict endpoint stored material length after rotating the endpoint motor by `deltaAngle`.
// Delegates to the Rust solver when prepared so layering, strained spooling, radial flattening,
// and the LIFO coil history remain authoritative without duplicating physics in JavaScript.
export function cableStoredLengthAfterRotation(world, path, linkIndex, entityId, deltaAngle) {
  const layering = layeringEnabled(world);
  const predicted = world?.getResource?.('cableSolverBackend')?.predictSpoolStoredAfterRotation?.(path, linkIndex, deltaAngle, layering);
  if (Number.isFinite(predicted)) return predicted;

  const stored = path.stored[linkIndex] ?? 0.0;
  const geomStored = cableGeometricStoredLength(world, path, linkIndex);
  const baseRadius = world.getComponent(entityId, RadiusComponent)?.radius ?? 0.0;
  const halfWidth = layering ? (path.cableHalfWidth ?? 0.0) : 0.0;
  const endpointSign = linkIndex === 0 ? 1.0 : -1.0;
  const signedDeltaTheta = (path.cw[linkIndex] ? 1.0 : -1.0) * endpointSign * deltaAngle;
  if (path.linkTypes[linkIndex] !== 'hybrid' || !(Number.isFinite(baseRadius) && halfWidth > EPSILON)) {
    return stored + signedDeltaTheta * (baseRadius + halfWidth);
  }
  const ramp = Math.max(0.0, baseRadius) * KNOT_SPAN;
  const thetaStart = _storedToThetaSigned(geomStored, baseRadius, halfWidth, ramp);
  return stored + thetaToStoredLength(thetaStart + signedDeltaTheta, baseRadius, halfWidth, ramp)
    - thetaToStoredLength(thetaStart, baseRadius, halfWidth, ramp);
}

function _ensureHybridKnotAngleComponentForEndpoint(world, path, endpointIndex, initialHalfWidth) {
  if (!world || !path || !Array.isArray(path.linkTypes) || !Array.isArray(path.jointEntities) || path.jointEntities.length === 0) return;
  if ((endpointIndex !== 0 && endpointIndex !== path.linkTypes.length - 1) || path.linkTypes[endpointIndex] !== 'hybrid') return;

  const isStart = endpointIndex === 0;
  const joint = world.getComponent(path.jointEntities[isStart ? 0 : path.jointEntities.length - 1], CableJointComponent);
  const entityId = joint ? (isStart ? joint.entityA : joint.entityB) : null;
  const attachmentPoint = joint ? (isStart ? joint.attachmentPointA_world : joint.attachmentPointB_world) : null;
  if (entityId == null || !attachmentPoint) return;

  let knotComp = world.getComponent(entityId, HybridKnotAngleComponent);
  if (Number.isFinite(knotComp?.angle)) return;

  const center = getEntityWorldPosition(world, entityId);
  if (!center) return;

  const baseRadius = world.getComponent(entityId, RadiusComponent)?.radius;
  const thetaAtState = Math.abs(_storedToThetaSigned(path.stored[endpointIndex] ?? 0.0, baseRadius, initialHalfWidth, Math.max(0.0, baseRadius ?? 0.0) * KNOT_SPAN));
  const cwAtState = isStart ? !path.cw[0] : path.cw[endpointIndex];
  const thetaSigned = (isStart ? (cwAtState ? -1.0 : 1.0) : (cwAtState ? 1.0 : -1.0)) * thetaAtState;

  const worldQ = getEntityWorldOrientation(world, entityId);
  const localQ = world.getComponent(entityId, RigidBodyMemberComponent)?.localOrientation || worldQ;
  const orientation = _orientationAngleForEntity(world, entityId, worldQ, localQ);
  const relAngle = _attachmentRelativeOrientationForEntity(world, entityId, center, attachmentPoint, worldQ, orientation, localQ);
  if (!Number.isFinite(relAngle)) return;

  const knotAngle = _normalizeAngleSigned(relAngle - thetaSigned);
  if (!Number.isFinite(knotAngle)) return;
  if (!knotComp) {
    knotComp = new HybridKnotAngleComponent(knotAngle);
    world.addComponent(entityId, knotComp);
  }
  if (!knotComp.pathAngles || typeof knotComp.pathAngles !== 'object' || Array.isArray(knotComp.pathAngles)) {
    knotComp.pathAngles = {};
  }
  knotComp.pathAngles.__default__ = knotAngle;
  knotComp.angle = knotAngle;
}
