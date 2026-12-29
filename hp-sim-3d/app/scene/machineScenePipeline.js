import Vector3 from '../../../src/js/cable_joints_3d/vector3.js';
import Quaternion from '../../../src/js/cable_joints_3d/quaternion.js';
import { createRigidTransformReader } from '../../../src/js/usd/rigid_transforms.js';
import { getAttribute, getChild, getChildren, getRelationship, materialProperties } from '../../../src/js/usd/stage.js';
import {
  AngularVelocityComponent,
  BearingFrictionComponent,
  CoefficientOfFrictionComponent,
  EncoderComponent,
  GravityAffectedComponent,
  MachineTagComponent,
  MassComponent,
  MomentOfInertiaComponent,
  OrientationComponent,
  PositionComponent,
  PrevFinalOrientationComponent,
  PrevFinalPosComponent,
  RadiusComponent,
  RenderableComponent,
  RestitutionComponent,
  RigidBodyComponent,
  RigidBodyMemberComponent,
  SceneEntityInfoComponent,
  SimulationErrorStateComponent,
  VelocityComponent,
} from '../../../src/js/cable_joints_3d/ecs.js';
import {
  CableJointComponent,
  CableLinkComponent,
  CablePathComponent,
  SwivelPulleyComponent,
  linecolor1,
} from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { initializeRigidBodySyncState } from '../../../src/js/cable_joints_3d/rigid_bodies.js';
import {
  addMatrix3,
  normalizeInertiaTensor,
  parallelAxisTensor,
  transformInertiaTensorToWorld,
} from '../../../src/js/cable_joints_3d/inertia_tensor.js';
import { sceneSettingsForMachine } from '../../../machines/catalog.js';
import { setPhysicsSubsteps } from '../physics-substeps.js';
import { ExtruderComponent } from '../hangprinter_extruder.js';
import { SpoolStateComponent, SpoolTagComponent, normalizeSpoolAxisLocal } from '../hangprinter_spools.js';
import { SERVO_KEYS, StepperMotorComponent } from '../hangprinter_stepper_motor.js';

const DEFAULT_PLANE_NORMAL = new Vector3(0, 0, 1);
const DEFAULT_PINHOLE_RADIUS = 0.002;
const SUPPORTED_JOINT_TYPES = new Set(['CableJoint']);

class PauseStateComponent {
  constructor(paused = false) {
    this.paused = paused;
  }
}

const normalizeArray = (v) =>
  Array.isArray(v) ? v : (v && typeof ArrayBuffer !== 'undefined' && ArrayBuffer.isView?.(v) ? Array.from(v) : v);

function readNumericAttribute(prim, name) {
  const raw = getAttribute(prim, name);
  if (raw == null) return null;
  const n = typeof raw === 'number' ? raw : Number(raw);
  return Number.isFinite(n) ? n : null;
}

function readSpoolAxisLocal(prim) {
  for (const attr of ['spool:axisLocal', 'machine:axisLocal', 'physics:rotationAxis']) {
    const raw = getAttribute(prim, attr);
    if (Array.isArray(raw) && raw.length >= 2) {
      const [x, y, z] = [Number(raw[0]), Number(raw[1]), Number(raw[2] ?? 0)];
      if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z)) {
        return normalizeSpoolAxisLocal(new Vector3(x, y, z));
      }
    }
  }
  return normalizeSpoolAxisLocal(DEFAULT_PLANE_NORMAL);
}

function scopedKey(namespace, relativeName) {
  const key = relativeName || '';
  return namespace ? `${namespace}::${key}` : key;
}

function scopedKeyFromPath(namespace, sceneRootPath, fullPath) {
  if (typeof fullPath !== 'string') return scopedKey(namespace, fullPath);
  let relative = fullPath;
  if (sceneRootPath && fullPath.startsWith(sceneRootPath)) {
    relative = fullPath.slice(sceneRootPath.length).replace(/^\//, '');
  } else if (fullPath.startsWith('/')) {
    relative = fullPath.slice(1);
  }
  return scopedKey(namespace, relative.replace(/\//g, '::') || relative);
}

// Accepts a JSON-like list of rigid body members, by index or prim path, e.g.
// "[0,1,2,0]", "[</World/Scene/CornerSW>, </World/Scene/CornerSE>, ...]" or nested runs.
export function parseRenderPolyline(rawValue) {
  if (rawValue == null) return null;
  let parsed = normalizeArray(rawValue);
  if (typeof parsed === 'string') {
    const trimmed = parsed.trim();
    if (!trimmed) return null;
    parsed = scanRenderReferenceList(trimmed);
  }
  parsed = normalizeArray(parsed);
  if (!Array.isArray(parsed)) return null;

  const segments = [];
  const pushSequence = (seq) => {
    const list = normalizeArray(seq);
    if (!Array.isArray(list)) return;
    const entries = list.map(normalizeRenderReference).filter((e) => e !== null);
    if (entries.length >= 2) segments.push(entries);
  };
  if (parsed.some((entry) => Array.isArray(normalizeArray(entry)))) {
    parsed.forEach(pushSequence);
  } else {
    pushSequence(parsed);
  }
  return segments.length > 0 ? segments : null;
}

export function resolveRenderPolylineMembers(segments, memberPaths) {
  if (!Array.isArray(segments)) return null;
  const paths = Array.isArray(memberPaths) ? memberPaths : [];
  const resolved = [];
  for (const segment of segments) {
    const indices = [];
    let unresolved = null;
    for (const entry of segment) {
      if (typeof entry === 'number') {
        indices.push(entry);
        continue;
      }
      const index = paths.indexOf(entry);
      if (index < 0) {
        unresolved = entry;
        break;
      }
      indices.push(index);
    }
    if (unresolved !== null) {
      console.warn(`setupScene: rigidBody:renderPolyline references ${unresolved}, which is not a rigid body member; skipping that segment.`);
      continue;
    }
    if (indices.length >= 2) resolved.push(indices);
  }
  return resolved.length > 0 ? resolved : null;
}

function scanRenderReferenceList(text) {
  let i = 0;
  const skipWs = () => { while (i < text.length && /\s/.test(text[i])) i += 1; };
  const readValue = () => {
    skipWs();
    if (text[i] === '[') {
      i += 1;
      const out = [];
      skipWs();
      while (i < text.length && text[i] !== ']') {
        out.push(readValue());
        skipWs();
        if (text[i] === ',') { i += 1; skipWs(); }
      }
      if (text[i] === ']') i += 1;
      return out;
    }
    const start = i;
    const ch = text[i];
    if (ch === '<' || ch === '"' || ch === "'") {
      const end = text.indexOf(ch === '<' ? '>' : ch, i + 1);
      i = end < 0 ? text.length : end + 1;
    } else {
      while (i < text.length && !/[,[\]\s]/.test(text[i])) i += 1;
    }
    return text.slice(start, i);
  };
  return readValue();
}

function normalizeRenderReference(value) {
  if (typeof value === 'number') return Number.isInteger(value) ? value : null;
  if (typeof value !== 'string') return null;
  const trimmed = value.trim();
  if (!trimmed) return null;
  if (/^-?\d+$/.test(trimmed)) return Number.parseInt(trimmed, 10);
  const unwrapped = (trimmed.startsWith('<') && trimmed.endsWith('>'))
    || (trimmed.length > 1 && (trimmed[0] === '"' || trimmed[0] === "'"))
    ? trimmed.slice(1, -1).trim()
    : trimmed;
  return unwrapped.length > 0 ? unwrapped : null;
}

export function parseStage(stage) {
  return { stage };
}

export function readMachineSceneSpec(parsedStage, scenePrimPath = '/World/SlideprinterScene') {
  const normalizedPath = typeof scenePrimPath === 'string' && scenePrimPath.length > 0
    ? scenePrimPath
    : '/World/SlideprinterScene';
  const stage = parsedStage?.stage ?? parsedStage;
  return {
    parsedStage: { stage },
    scenePrimPath: normalizedPath,
    sceneRoot: stage?.GetPrimAtPath?.(normalizedPath) ?? null,
  };
}

function unsupportedJointPaths(prim, path, out = []) {
  for (const child of prim?.statements ?? []) {
    if (child.type !== 'definition') continue;
    const childPath = `${path}/${child.name}`;
    const typedAsJoint = /Joint$/.test(child.defType ?? '');
    const bindsBodies = (child.statements ?? []).some((s) => s.type === 'declaration' && /^physics:body[01]$/.test(s.reference ?? ''));
    if ((typedAsJoint || bindsBodies) && !SUPPORTED_JOINT_TYPES.has(child.defType)) out.push(childPath);
    unsupportedJointPaths(child, childPath, out);
  }
  return out;
}

export function validateMachineSceneSpec(spec) {
  const sceneRootPath = spec.scenePrimPath.replace(/\/$/, '');
  if (!spec.sceneRoot) {
    return { ...spec, sceneRootPath, valid: false, warnings: [`setupScene: Unable to find scene root at ${spec.scenePrimPath}.`] };
  }
  const unsupported = unsupportedJointPaths(spec.sceneRoot, sceneRootPath);
  if (unsupported.length > 0) {
    return {
      ...spec,
      sceneRootPath,
      valid: false,
      warnings: unsupported.map((p) => `setupScene: ${p} is a physics joint the simulator does not support. Only CableJoint prims are simulated; remove this joint or model it with cables.`),
    };
  }
  return { ...spec, sceneRootPath, valid: true, warnings: [] };
}

function addOrientationState(world, ent, q) {
  world.addComponent(ent, new OrientationComponent(q.x, q.y, q.z, q.w));
  world.addComponent(ent, new PrevFinalOrientationComponent(q.x, q.y, q.z, q.w));
}

function addMaterialComponents(world, ent, restitution, friction) {
  if (restitution !== null) world.addComponent(ent, new RestitutionComponent(restitution));
  if (friction !== null) world.addComponent(ent, new CoefficientOfFrictionComponent(friction));
}

function addGravityIfDynamic(world, ent, mass) {
  if (typeof mass === 'number' && Number.isFinite(mass) && mass > 0.0) {
    world.addComponent(ent, new GravityAffectedComponent());
  }
}

function addBodyKinematics(world, ent, pos, velArr, mass) {
  world.addComponent(ent, new PositionComponent(pos.x, pos.y, pos.z));
  world.addComponent(ent, velArr !== null ? new VelocityComponent(velArr[0], velArr[1], velArr[2] || 0) : new VelocityComponent(0, 0, 0));
  world.addComponent(ent, new MassComponent(mass));
  world.addComponent(ent, new PrevFinalPosComponent(pos.x, pos.y, pos.z));
  addGravityIfDynamic(world, ent, mass);
}

function buildStepperMotorComponent(prim) {
  const stepper = new StepperMotorComponent();
  const holdingTorque = readNumericAttribute(prim, 'stepper:holdingTorque');
  const numPolePairs = readNumericAttribute(prim, 'stepper:numPolePairs');
  const dampingCoeff = readNumericAttribute(prim, 'stepper:dampingCoeff');
  const maxSpeedRad = readNumericAttribute(prim, 'stepper:maxSpeedRad');
  if (holdingTorque !== null) stepper.holdingTorque = holdingTorque;
  if (numPolePairs !== null) stepper.numPolePairs = Math.round(numPolePairs);
  if (dampingCoeff !== null) stepper.dampingCoeff = dampingCoeff;
  if (maxSpeedRad !== null) stepper.maxSpeedRad = maxSpeedRad;
  for (const name of ['coggingTorque', 'coggingFreq', 'coulombFriction', 'stictionTorque', 'stictionSpeed', 'windageCoeff',
    'driveCurrent', 'phaseResistance', 'phaseInductance', 'supplyVoltage', 'coreLossResistance']) {
    const value = readNumericAttribute(prim, `stepper:${name}`);
    if (value !== null) stepper[name] = value;
  }
  // A closed-loop motor's servo drive (M2), e.g. servo:torqueConstant → servoTorqueConstant.
  for (const key of SERVO_KEYS) {
    const value = readNumericAttribute(prim, `servo:${key[5].toLowerCase()}${key.slice(6)}`);
    if (value !== null) stepper[key] = value;
  }
  return stepper;
}

function classifyBodyPrim(prim) {
  const tags = getAttribute(prim, 'ecs:tags') || [];
  if (tags.includes('Spool')) return 'Spool';
  if (tags.includes('Wheel')) return 'Wheel';
  if (tags.includes('SwivelPulley')) return 'SwivelPulley';
  if (tags.includes('Anchor')) return 'Anchor';
  if (tags.includes('Pinhole') || tags.includes('Eyelet') || tags.includes('Attachment')) return 'Pinhole';
  return null;
}

function buildMachineBody(context, registry, prim, readTransform) {
  const kind = classifyBodyPrim(prim);
  if (!kind) return null;
  if (kind === 'SwivelPulley') {
    const missing = ['radius', 'swivel:axis', 'swivel:center'].filter((a) => getAttribute(prim, a) == null);
    if (missing.length > 0) {
      throw new Error(`${context.sceneRootPath}/${prim.name}: SwivelPulley is missing required attributes: ${missing.join(', ')} (swivel:center is baked).`);
    }
  } else if (kind === 'Spool' || kind === 'Wheel') {
    const missing = ['radius', 'physics:mass', 'physics:inertiaTensor'].filter((a) => getAttribute(prim, a) == null);
    if (missing.length > 0) {
      throw new Error(`${context.sceneRootPath}/${prim.name}: ${kind} is missing required attributes: ${missing.join(', ')}.`);
    }
  }

  const transform = readTransform();
  return (world) => {
    const { color, friction, restitution } = materialProperties(context.stage, prim);
    const palette = context.options.palette || null;
    const namespace = context.options.namespace || null;
    const machineId = namespace || 'default';
    const pos = transform.position.clone();
    const q = transform.orientation;
    const hasRot = q.x !== 0 || q.y !== 0 || q.z !== 0;
    const ent = world.createEntity();
    world.addComponent(ent, new MachineTagComponent(machineId));
    addMaterialComponents(world, ent, restitution, friction);

    if (kind === 'Spool' || kind === 'Wheel') {
      const axisLocal = readSpoolAxisLocal(prim);
      const isSpool = kind === 'Spool';
      if (isSpool) {
        world.addComponent(ent, new SpoolTagComponent());
        world.addComponent(ent, new SpoolStateComponent(prim.name.slice(-1).toUpperCase(), axisLocal, q));
        world.addComponent(ent, buildStepperMotorComponent(prim));
      } else {
        world.addComponent(ent, new SpoolStateComponent(null, axisLocal, q));
      }
      addBodyKinematics(world, ent, pos, getAttribute(prim, 'physics:velocity'), getAttribute(prim, 'physics:mass'));
      world.addComponent(ent, new RadiusComponent(getAttribute(prim, 'radius')));
      const height = Number(getAttribute(prim, 'height'));
      world.addComponent(
        ent,
        new RenderableComponent(
          'cylinder',
          isSpool ? (palette?.spool ?? color ?? '#a0a0a0') : (palette?.wheel ?? palette?.spool ?? color ?? '#a0a0a0'),
          isSpool ? undefined : { height: Number.isFinite(height) && height > 0 ? height : null },
        ),
      );
      addOrientationState(world, ent, q);
      world.addComponent(ent, new EncoderComponent());
      const angVel = getAttribute(prim, 'physics:angularVelocity');
      world.addComponent(ent, angVel == null ? new AngularVelocityComponent() : new AngularVelocityComponent(Number(angVel[0] ?? 0), Number(angVel[1] ?? 0), Number(angVel[2] ?? 0)));
      world.addComponent(ent, new MomentOfInertiaComponent(getAttribute(prim, 'physics:inertiaTensor'), { axisLocal }));
      if (!isSpool) {
        const bearingFriction = readNumericAttribute(prim, 'bearing:frictionTorque');
        if (bearingFriction !== null) world.addComponent(ent, new BearingFrictionComponent(bearingFriction));
        world.addComponent(ent, new CableLinkComponent(pos.x, pos.y, pos.z, q, null, axisLocal));
      } else if (getAttribute(prim, 'cable:linkable')) {
        world.addComponent(ent, new CableLinkComponent(pos.x, pos.y, pos.z, q, null, axisLocal));
      }
    } else if (kind === 'Anchor') {
      world.addComponent(ent, new PositionComponent(pos.x, pos.y, pos.z));
      if (hasRot) addOrientationState(world, ent, q);
      world.addComponent(ent, new RadiusComponent(0.01));
      world.addComponent(ent, new MassComponent(-1.0));
      world.addComponent(ent, new RenderableComponent('circle', palette?.anchor ?? color ?? '#aaaaaa'));
      if (getAttribute(prim, 'cable:linkable')) {
        world.addComponent(ent, new CableLinkComponent(pos.x, pos.y, pos.z, q, DEFAULT_PLANE_NORMAL));
      }
    } else if (kind === 'SwivelPulley') {
      const [axis, center] = ['swivel:axis', 'swivel:center'].map((name) => new Vector3(...getAttribute(prim, name)));
      const worldAxis = q.transformVector(axis).normalize();
      const out = center.clone().subtract(pos).normalize();
      world.addComponent(ent, new PositionComponent(center.x, center.y, center.z));
      world.addComponent(ent, new RadiusComponent(getAttribute(prim, 'radius')));
      world.addComponent(ent, new MassComponent(-1.0));
      world.addComponent(ent, new RenderableComponent('cylinder', palette?.wheel ?? palette?.spool ?? color ?? '#a0a0a0', { height: Number(getAttribute(prim, 'height')) || null }));
      world.addComponent(ent, new CableLinkComponent(center.x, center.y, center.z, null, out.cross(worldAxis).normalize()));
      world.addComponent(ent, new SwivelPulleyComponent(pos, worldAxis));
    } else {
      const angVel = getAttribute(prim, 'physics:angularVelocity');
      const inertia = getAttribute(prim, 'physics:inertiaTensor');
      world.addComponent(ent, new SpoolTagComponent());
      addBodyKinematics(world, ent, pos, getAttribute(prim, 'physics:velocity'), getAttribute(prim, 'physics:mass'));
      world.addComponent(ent, new RadiusComponent(getAttribute(prim, 'radius') ?? DEFAULT_PINHOLE_RADIUS));
      world.addComponent(ent, new RenderableComponent('circle', palette?.pinhole ?? color ?? '#cccccc'));
      if (angVel !== null || hasRot) addOrientationState(world, ent, q);
      if (angVel !== null) world.addComponent(ent, new AngularVelocityComponent(Number(angVel[0] ?? 0), Number(angVel[1] ?? 0), Number(angVel[2] ?? 0)));
      if (inertia !== null) world.addComponent(ent, new MomentOfInertiaComponent(inertia, { axisLocal: DEFAULT_PLANE_NORMAL }));
      if (getAttribute(prim, 'cable:linkable')) {
        world.addComponent(ent, new CableLinkComponent(pos.x, pos.y, pos.z, q, DEFAULT_PLANE_NORMAL));
      }
    }

    world.addComponent(ent, new SceneEntityInfoComponent(prim.name, getAttribute(prim, 'ecs:tags') || []));
    registry.nameToEntityId.set(scopedKey(namespace, prim.name), ent);
  };
}

function applyRigidBodies(world, context, registry) {
  const palette = context.options.palette || null;
  const namespace = context.options.namespace || null;
  const machineId = namespace || 'default';

  for (const prim of registry.rigidBodyPrims) {
    const bodyMembers = getRelationship(prim, 'rigidBody:members');
    const memberPaths = bodyMembers.length > 0 ? bodyMembers : getRelationship(prim, 'rigidGroup:members');
    if (!memberPaths?.length) continue;
    const memberEntities = memberPaths
      .map((path) => registry.nameToEntityId.get(scopedKeyFromPath(namespace, context.sceneRootPath, path)))
      .filter((id) => id !== undefined);
    // A single carriage can carry the full mass and all line attachments.
    if (!memberEntities.length || (memberEntities.length === 1 && memberPaths.length > 1)) continue;

    const com = new Vector3();
    const vel = new Vector3();
    let totalMass = 0;
    for (const id of memberEntities) {
      const p = world.getComponent(id, PositionComponent)?.pos;
      const m = world.getComponent(id, MassComponent)?.mass ?? 0;
      const v = world.getComponent(id, VelocityComponent)?.vel;
      if (!p || !(m > 0)) continue;
      com.add(p, m);
      if (v) vel.add(v, m);
      totalMass += m;
    }
    if (totalMass > 0) {
      com.scale(1 / totalMass);
      vel.scale(1 / totalMass);
    }
    let inertiaTensor = normalizeInertiaTensor(0);
    for (const id of memberEntities) {
      const p = world.getComponent(id, PositionComponent)?.pos;
      const m = world.getComponent(id, MassComponent)?.mass ?? 0;
      if (!(m > 0) || !p) continue;
      const memberMoi = world.getComponent(id, MomentOfInertiaComponent);
      const memberQ = world.getComponent(id, OrientationComponent)?.quaternion || new Quaternion();
      if (memberMoi) {
        inertiaTensor = addMatrix3(inertiaTensor, transformInertiaTensorToWorld(memberMoi.inertiaTensor, memberQ));
      }
      inertiaTensor = addMatrix3(inertiaTensor, parallelAxisTensor(m, p.clone().subtract(com)));
    }
    if (!(inertiaTensor[0][0] + inertiaTensor[1][1] + inertiaTensor[2][2] > 0)) {
      inertiaTensor = normalizeInertiaTensor(totalMass > 0 ? totalMass : 0);
    }

    const bodyEnt = world.createEntity();
    const renderSegments = resolveRenderPolylineMembers(
      parseRenderPolyline(getAttribute(prim, 'rigidBody:renderPolyline') ?? getAttribute(prim, 'rigidGroup:renderPolyline')),
      memberPaths,
    );
    world.addComponent(bodyEnt, new MachineTagComponent(machineId));
    world.addComponent(bodyEnt, new SceneEntityInfoComponent(prim.name, ['RigidBody']));
    world.addComponent(bodyEnt, new PositionComponent(com.x, com.y, com.z));
    world.addComponent(bodyEnt, new VelocityComponent(vel.x, vel.y, vel.z));
    world.addComponent(bodyEnt, new MassComponent(totalMass));
    addGravityIfDynamic(world, bodyEnt, totalMass);
    world.addComponent(bodyEnt, new RenderableComponent('line', palette?.rigidBody ?? palette?.rigidGroup ?? '#55ff88'));
    addOrientationState(world, bodyEnt, new Quaternion());
    world.addComponent(bodyEnt, new AngularVelocityComponent(0, 0, 0));
    world.addComponent(bodyEnt, new MomentOfInertiaComponent(inertiaTensor));
    world.addComponent(bodyEnt, new PrevFinalPosComponent(com.x, com.y, com.z));
    world.addComponent(bodyEnt, new RigidBodyComponent(memberEntities, renderSegments));
    initializeRigidBodySyncState(world, bodyEnt);

    for (const id of memberEntities) {
      const mPos = world.getComponent(id, PositionComponent)?.pos || new Vector3();
      const mQ = world.getComponent(id, OrientationComponent)?.quaternion || new Quaternion();
      const mMass = world.getComponent(id, MassComponent)?.mass ?? 0;
      world.addComponent(id, new RigidBodyMemberComponent(bodyEnt, mPos.clone().subtract(com), mQ.clone().normalize(), mMass));
      world.removeComponent(id, GravityAffectedComponent);
      const massComp = world.getComponent(id, MassComponent);
      if (massComp) massComp.mass = 0;
      world.getComponent(id, VelocityComponent)?.vel?.set(new Vector3());
      registry.entityToRigidBody.set(id, bodyEnt);
    }
  }
}

function buildCableJoint(context, registry, prim) {
  const palette = context.options.palette || null;
  const namespace = context.options.namespace || null;
  const machineId = namespace || 'default';
  const jointPath = `${context.sceneRootPath}/${prim.name}`;
  const resolveBodyKey = (rel) => {
    const targets = getRelationship(prim, rel);
    if (targets.length !== 1) throw new Error(`${jointPath}: CableJoint requires exactly one ${rel} target.`);
    const key = scopedKeyFromPath(namespace, context.sceneRootPath, targets[0]);
    if (!registry.nameToEntityId.has(key)) {
      throw new Error(`${jointPath}: CableJoint ${rel} target ${targets[0]} did not resolve to a simulation body. Check the target path and its ecs:tags.`);
    }
    return key;
  };
  const bodyAKey = resolveBodyKey('physics:body0');
  const bodyBKey = resolveBodyKey('physics:body1');
  const restLength = getAttribute(prim, 'restLength');
  const attachA = getAttribute(prim, 'localPos0');
  const attachB = getAttribute(prim, 'localPos1');
  const missing = Object.entries({ restLength, localPos0: attachA, localPos1: attachB })
    .filter(([, value]) => value == null)
    .map(([name]) => name);
  if (missing.length > 0) throw new Error(`${jointPath}: CableJoint is missing required attributes: ${missing.join(', ')}.`);

  const jointKey = scopedKey(namespace, prim.name);
  registry.jointEntityMap.set(jointKey, null);
  return (world) => {
    const joint = world.createEntity();
    world.addComponent(joint, new MachineTagComponent(machineId));
    world.addComponent(joint, new SceneEntityInfoComponent(prim.name, ['CableJoint']));
    world.addComponent(
      joint,
      CableJointComponent.fromLocal(
        world,
        registry.nameToEntityId.get(bodyAKey),
        registry.nameToEntityId.get(bodyBKey),
        restLength,
        new Vector3(attachA[0], attachA[1], attachA[2] || 0),
        new Vector3(attachB[0], attachB[1], attachB[2] || 0),
      ),
    );
    world.addComponent(joint, new RenderableComponent('line', palette?.cable ?? linecolor1));
    registry.jointEntityMap.set(jointKey, joint);
  };
}

function buildCablePaths(context, registry) {
  const namespace = context.options.namespace || null;
  const machineId = namespace || 'default';
  return registry.pathPrims.map((prim) => {
    const jointKeys = getRelationship(prim, 'cablePath:joints').map((path) => {
      const key = scopedKeyFromPath(namespace, context.sceneRootPath, path);
      if (!registry.jointEntityMap.has(key)) {
        throw new Error(`${context.sceneRootPath}/${prim.name}: cablePath:joints target ${path} did not resolve to a CableJoint.`);
      }
      return key;
    });
    return (world) => {
      const pathComp = new CablePathComponent(
        world,
        jointKeys.map((key) => registry.jointEntityMap.get(key)),
        getAttribute(prim, 'cablePath:linkTypes') ? [...getAttribute(prim, 'cablePath:linkTypes')] : null,
        getAttribute(prim, 'cablePath:clockwise') ? [...getAttribute(prim, 'cablePath:clockwise')] : null,
        getAttribute(prim, 'cablePath:stiffnessPerUnitLength') ?? Infinity,
        getAttribute(prim, 'cablePath:stored') ? [...getAttribute(prim, 'cablePath:stored')] : null,
        getAttribute(prim, 'cablePath:halfWidth') ?? 0.0,
        readNumericAttribute(prim, 'cablePath:dampingPerUnitLength') ?? 0.0,
        { initialLayeringEnabled: true },
      );
      const numericOpts = [
        ['cablePath:hysteresisFraction', 'hysteresisFraction', (v) => v > 0],
        ['cablePath:hysteresisRecoveryTime', 'hysteresisRecoveryTime', (v) => v >= 0],
        ['cablePath:spoolRadialFlattening', 'spoolRadialFlattening', (v) => v >= 0],
        ['cablePath:initialStorageTension', 'initialStorageTension', (v) => v >= 0],
        ['cablePath:seriesCompliance', 'seriesCompliance', (v) => v >= 0],
      ];
      for (const [attr, prop, ok] of numericOpts) {
        const val = readNumericAttribute(prim, attr);
        if (val !== null && ok(val)) pathComp[prop] = val;
      }
      const strained = getAttribute(prim, 'cablePath:strainedSpoolStorage');
      if (typeof strained === 'boolean') pathComp.strainedSpoolStorage = strained;
      else if (typeof strained === 'number' && Number.isFinite(strained)) pathComp.strainedSpoolStorage = strained !== 0;

      const cablePath = world.createEntity();
      world.addComponent(cablePath, pathComp);
      world.addComponent(cablePath, new MachineTagComponent(machineId));
      world.addComponent(cablePath, new SceneEntityInfoComponent(prim.name, ['CablePath']));
    };
  });
}

function applyExtruderBindings(world, context, registry) {
  const namespace = context.options.namespace || null;
  const machineId = namespace || 'default';
  const rels = normalizeArray(registry.extruder.centerPaths);
  const centerIds = Array.isArray(rels)
    ? rels.map((p) => registry.nameToEntityId.get(scopedKeyFromPath(namespace, context.sceneRootPath, p))).filter((id) => id !== undefined)
    : [];

  if (world.query([ExtruderComponent]).length === 0) {
    world.addComponent(world.createEntity(), new ExtruderComponent());
  }
  const extruderComp = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent);
  if (!extruderComp) return;

  for (const key of ['centerSources', 'centerOffsets', 'centerSourceOffsets', 'tipOffsets', 'coldEndOffsets']) {
    if (!extruderComp[key] || typeof extruderComp[key] !== 'object') extruderComp[key] = {};
  }

  const setOrDelete = (map, value) => {
    if (value) map[machineId] = value;
    else delete map[machineId];
  };
  setOrDelete(extruderComp.centerSources, centerIds.length > 0 ? centerIds.slice() : null);
  setOrDelete(extruderComp.centerOffsets, registry.extruder.prim && registry.extruder.authoredPos ? registry.extruder.authoredPos.clone() : null);
  setOrDelete(extruderComp.tipOffsets, registry.extruder.tipOffset?.clone() ?? null);
  setOrDelete(extruderComp.coldEndOffsets, registry.extruder.coldEndOffset?.clone() ?? null);

  const positions = centerIds.map((id) => world.getComponent(id, PositionComponent)?.pos).filter(Boolean);
  if (positions.length > 0) {
    const avg = positions.reduce((acc, p) => acc.add(p), new Vector3()).scale(1 / positions.length);
    extruderComp.centerSourceOffsets[machineId] = positions.map((p) => p.clone().subtract(avg));
  } else {
    delete extruderComp.centerSourceOffsets[machineId];
  }
}

function buildSceneResources(context) {
  const { stage, sceneRoot, options } = context;
  const append = Boolean(options.append);
  const canvas = options.canvas;
  const simHeight = 1.7;
  const canvasWidth = canvas?.clientWidth ?? canvas?.width ?? 0;
  const canvasHeight = canvas?.clientHeight ?? canvas?.height ?? 0;
  const cScale = canvasHeight / simHeight;

  let physics = null;
  if (!append) {
    const physicsScene = stage.GetPrimAtPath('/World/PhysicsScene');
    const gravityDir = getAttribute(physicsScene, 'physics:gravityDirection');
    const gravityMag = getAttribute(physicsScene, 'physics:gravityMagnitude');
    const dtAssign = stage.ast.descriptor.assignments.find((s) => s.type === 'assignment' && s.identifier === 'timeCodesPerSecond');
    physics = {
      gravity: new Vector3(gravityDir[0] * gravityMag, gravityDir[1] * gravityMag, (gravityDir[2] || 0) * gravityMag),
      dt: 1.0 / dtAssign.value,
      defaultPlaneNormal: DEFAULT_PLANE_NORMAL.clone(),
    };
  }

  return {
    append,
    canvas,
    canvasWidth,
    canvasHeight,
    simWidth: cScale > 0 ? canvasWidth / cScale : 0,
    simHeight,
    physics,
    physicsSubsteps: sceneSettingsForMachine(getAttribute(sceneRoot, 'machine:catalog')).physics_substeps ?? 1,
    machineColors: {
      clear: !append,
      machineId: options.namespace || 'default',
      tintColor: options.tintColor || null,
      extrusionColor: options.extrusionColor || null,
    },
  };
}

function applySceneResources(world, resources) {
  if (!resources.append) {
    world.getResource('renderSystem')?.resetVisuals?.();
    world.clear();
    world.setResource('printContact', null);
    for (const key of ['torqueModeCableLoadTorques', 'torqueModeCableLoadStiffnesses', 'torqueModeCableLoadDampings']) {
      world.setResource(key, new Map());
    }
    world.setResource('sceneGeneration', (world.getResource('sceneGeneration') || 0) + 1);
  }
  if (resources.canvas) {
    resources.canvas.width = resources.canvasWidth;
    resources.canvas.height = resources.canvasHeight;
  }
  let machineColors = world.getResource('machineColors');
  if (!machineColors || typeof machineColors.set !== 'function') {
    machineColors = new Map();
    world.setResource('machineColors', machineColors);
  }
  if (resources.machineColors.clear) machineColors.clear();
  machineColors.set(resources.machineColors.machineId, {
    tintColor: resources.machineColors.tintColor,
    extrusionColor: resources.machineColors.extrusionColor,
  });

  const substeps = Math.max(resources.physicsSubsteps, resources.append ? world.getResource('machinePhysicsSubsteps') ?? 1 : 1);
  world.setResource('machinePhysicsSubsteps', substeps);
  setPhysicsSubsteps(world, world.getResource('physicsSubstepsOverride') ?? substeps, { override: false });

  if (resources.physics) {
    world.setResource('gravity', resources.physics.gravity);
    world.setResource('dt', resources.physics.dt);
    world.setResource('defaultPlaneNormal', resources.physics.defaultPlaneNormal);
  }
  if (!resources.append) {
    const existingPause = world.getResource('pauseState');
    world.setResource('simWidth', resources.simWidth);
    world.setResource('simHeight', resources.simHeight);
    world.setResource('pauseState', new PauseStateComponent(typeof existingPause?.paused === 'boolean' ? existingPause.paused : false));
    world.setResource('debugRenderPoints', {});
    world.setResource('errorState', new SimulationErrorStateComponent(false));
    world.setResource('grabbedBall', null);
  }
}

export function buildEntityPlan(checkedSpec, options = {}) {
  const context = {
    stage: checkedSpec.parsedStage.stage,
    sceneRoot: checkedSpec.sceneRoot,
    sceneRootPath: checkedSpec.sceneRootPath,
    options: { ...options, scenePrimPath: checkedSpec.scenePrimPath },
  };
  const registry = {
    nameToEntityId: new Map(),
    bodyPrims: [],
    jointPrims: [],
    pathPrims: [],
    rigidBodyPrims: [],
    entityToRigidBody: new Map(),
    jointEntityMap: new Map(),
    extruder: { prim: null, authoredPos: null, centerPaths: [], tipOffset: null, coldEndOffset: null },
  };

  if (context.sceneRoot) {
    const readWorldTransform = createRigidTransformReader((path) => context.stage.GetPrimAtPath(path));
    for (const prim of getChildren(context.sceneRoot)) {
      if (getAttribute(prim, 'apiSchemas')?.includes('CablePathAPI')) registry.pathPrims.push(prim);
      if (prim.type === 'definition' && prim.defType === 'CableJoint') registry.jointPrims.push(prim);
      if ((prim.type === 'definition' && (prim.defType === 'RigidBody' || prim.defType === 'RigidGroup'))
        || getRelationship(prim, 'rigidBody:members')?.length > 0
        || getRelationship(prim, 'rigidGroup:members')?.length > 0) {
        registry.rigidBodyPrims.push(prim);
      }
      const tags = getAttribute(prim, 'ecs:tags') || [];
      if (tags.length === 0) continue;
      const path = `${context.sceneRootPath}/${prim.name}`;
      const centerPaths = getRelationship(prim, 'machine:centerSources');
      if (tags.includes('Extruder') || centerPaths.length > 0) {
        const { position } = readWorldTransform(path);
        const sceneOrigin = readWorldTransform(context.sceneRootPath).position;
        const childOffset = (child) => (child ? readWorldTransform(`${path}/${child.name}`).position.clone().subtract(position) : null);
        registry.extruder = {
          prim,
          authoredPos: position.clone().subtract(sceneOrigin),
          centerPaths,
          tipOffset: childOffset(getChild(prim, 'Tip') || getChild(prim, 'HotEnd')),
          coldEndOffset: childOffset(getChild(prim, 'ColdEnd') || getChild(prim, 'Bottom')),
        };
      } else {
        registry.bodyPrims.push({ prim, readTransform: () => readWorldTransform(path) });
      }
    }
  }

  const bodies = [];
  for (const { prim, readTransform } of registry.bodyPrims) {
    const applyBody = buildMachineBody(context, registry, prim, readTransform);
    if (applyBody) {
      registry.nameToEntityId.set(scopedKey(context.options.namespace, prim.name), null);
      bodies.push(applyBody);
    }
  }

  return {
    resources: buildSceneResources(context),
    entities: [
      ...bodies,
      (world) => applyRigidBodies(world, context, registry),
      ...registry.jointPrims.map((prim) => buildCableJoint(context, registry, prim)),
      ...buildCablePaths(context, registry),
      (world) => applyExtruderBindings(world, context, registry),
    ],
    postApply: [
      (world) => {
        for (const system of world.systems) system.resetAxisMapping?.();
      },
    ],
  };
}

export function applyEntityPlan(world, plan) {
  applySceneResources(world, plan.resources);
  for (const applyEntity of plan.entities) applyEntity(world);
  for (const hook of plan.postApply) hook(world);
}
