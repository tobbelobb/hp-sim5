import Vector3 from '../cable_joints_3d/vector3.js';
import {
  signedArcLengthOnWheel,
  tangentFromPointToSphere,
  tangentFromSphereToPoint,
  tangentFromSphereToSphere,
} from '../cable_joints_3d/geometry3.js';
import { createRigidTransformReader } from './rigid_transforms.js';
import { getAttribute, getRelationship } from './stage.js';
import { parseUsdaAst } from './usda_parser.js';
import { normalizeSceneUnits } from './scene_units.js';

const DEFAULT_INIT_POLICY = 'deriveMissing';
const DEFAULT_PLANE_NORMAL = new Vector3(0.0, 0.0, 1.0);
const MANUAL_MODE = 'manual';
const AUTO_MODE = 'auto';
const DERIVE_MISSING_POLICY = 'deriveMissing';
const DERIVE_ALL_POLICY = 'deriveAll';
const EPSILON = 1e-9;
const KNOT_SPAN = Math.PI / 30.0;

function cloneAst(ast) {
  if (typeof structuredClone === 'function') {
    return structuredClone(ast);
  }
  return JSON.parse(JSON.stringify(ast));
}

function indexPrims(statements, parent = '', out = {}) {
  for (const stmt of statements ?? []) {
    if (stmt.type !== 'definition') {
      continue;
    }
    const path = `${parent}/${stmt.name}`.replace('//', '/');
    out[path] = stmt;
    if (stmt.statements) {
      indexPrims(stmt.statements, path, out);
    }
  }
  return out;
}

function normalizeToPlainArray(value) {
  if (Array.isArray(value)) {
    return value;
  }
  if (value && typeof ArrayBuffer !== 'undefined' && ArrayBuffer.isView?.(value)) {
    return Array.from(value);
  }
  return value;
}

function quoteString(value) {
  return `"${String(value).replace(/\\/g, '\\\\').replace(/"/g, '\\"')}"`;
}

function formatNumber(value) {
  if (!Number.isFinite(value)) {
    throw new Error(`Cannot serialize non-finite number: ${value}`);
  }
  if (Object.is(value, -0)) {
    return '0';
  }
  return Number(value).toString();
}

function serializeTuple(values) {
  return `(${values.map((value) => serializeScalar(value)).join(', ')})`;
}

function serializeScalar(value) {
  if (typeof value === 'boolean') {
    return value ? 'true' : 'false';
  }
  if (typeof value === 'number') {
    return formatNumber(value);
  }
  if (typeof value === 'string') {
    return quoteString(value);
  }
  if (value?.type === 'externalReferenceImport') {
    return `<${value.importPath}>`;
  }
  if (value?.type === 'externalReferenceSrc') {
    return `@${value.src ?? value.path ?? ''}@`;
  }
  throw new Error(`Unsupported USDA scalar value: ${JSON.stringify(value)}`);
}

function serializeValue(value, typeHint = null, assignmentContext = false) {
  if (Array.isArray(value)) {
    const shouldBracket = assignmentContext
      || typeHint?.endsWith('[]')
      || value.some((entry) => (
        entry?.type === 'externalReferenceImport'
        || entry?.type === 'externalReferenceSrc'
      ));
    if (shouldBracket) {
      return `[${value.map((entry) => (
        Array.isArray(entry) ? serializeTuple(entry) : serializeScalar(entry)
      )).join(', ')}]`;
    }
    if (value.length > 0 && Array.isArray(value[0])) {
      return `(${value.map((entry) => serializeTuple(entry)).join(', ')})`;
    }
    return serializeTuple(value);
  }
  return serializeScalar(value);
}

function serializeAssignment(assignment, indent) {
  const keyword = assignment.keyword ? `${assignment.keyword} ` : '';
  return `${indent}${keyword}${assignment.identifier} = ${serializeValue(assignment.value, null, true)}`;
}

function serializeDescriptor(descriptor, indent) {
  const assignments = descriptor?.assignments ?? [];
  if (assignments.length === 0) {
    return '';
  }
  const childIndent = `${indent}    `;
  return [
    '(',
    ...assignments.map((assignment) => serializeAssignment(assignment, childIndent)),
    `${indent})`,
  ].join('\n');
}

function serializeDeclaration(statement, indent) {
  const keyword = statement.keyword ? `${statement.keyword} ` : '';
  return `${indent}${keyword}${statement.defineType} ${statement.reference} = ${serializeValue(statement.value, statement.defineType, false)}`;
}

function serializeDefinition(statement, indent = '') {
  let header = `${indent}${statement.subType} ${statement.defType ? `${statement.defType} ` : ''}${quoteString(statement.name)}`;
  const descriptor = serializeDescriptor(statement.descriptor, indent);
  if (descriptor) {
    header += ` ${descriptor}`;
  }

  const childIndent = `${indent}    `;
  const body = (statement.statements ?? [])
    .map((child) => {
      if (child.type === 'definition') {
        return serializeDefinition(child, childIndent);
      }
      if (child.type === 'declaration') {
        return serializeDeclaration(child, childIndent);
      }
      throw new Error(`Unsupported USDA statement type: ${child.type}`);
    })
    .join('\n');

  if (!body) {
    return `${header}\n${indent}{\n${indent}}`;
  }
  return `${header}\n${indent}{\n${body}\n${indent}}`;
}

export function serializeUsdaSceneAst(ast) {
  const version = ast.version ?? '1.0';
  const versionText = typeof version === 'number' && Number.isFinite(version)
    ? `${version.toFixed(1)}`
    : String(version);
  const chunks = [`#usda ${versionText}`];
  const descriptor = serializeDescriptor(ast.descriptor, '');
  if (descriptor) {
    chunks.push(descriptor);
  }
  if ((ast.statements ?? []).length > 0) {
    chunks.push(ast.statements.map((statement) => serializeDefinition(statement)).join('\n\n'));
  }
  return `${chunks.join('\n\n')}\n`;
}

function findDeclaration(prim, reference) {
  return prim?.statements?.find(
    (statement) => statement.type === 'declaration' && statement.reference === reference,
  ) ?? null;
}

function setDeclaration(prim, reference, value, defineType, keyword = 'custom') {
  const existing = findDeclaration(prim, reference);
  if (existing) {
    existing.value = value;
    if (defineType) {
      existing.defineType = defineType;
    }
    if (keyword !== undefined && keyword !== null) {
      existing.keyword = keyword;
    }
    return existing;
  }

  const declaration = {
    type: 'declaration',
    keyword,
    defineType,
    reference,
    value,
    descriptor: null,
  };
  if (!Array.isArray(prim.statements)) {
    prim.statements = [];
  }
  prim.statements.push(declaration);
  return declaration;
}

function toVector3(value) {
  if (!Array.isArray(value)) {
    return null;
  }
  return new Vector3(
    Number(value[0] ?? 0.0),
    Number(value[1] ?? 0.0),
    Number(value[2] ?? 0.0),
  );
}

function fromVector3(value) {
  return [value.x, value.y, value.z];
}

function readVectorAttribute(primNode, attributeName) {
  return toVector3(normalizeToPlainArray(getAttribute(primNode, attributeName)));
}

function readAxisLocal(primNode) {
  const axis = (
    readVectorAttribute(primNode, 'spool:axisLocal')
    || readVectorAttribute(primNode, 'machine:axisLocal')
    || readVectorAttribute(primNode, 'physics:rotationAxis')
    || DEFAULT_PLANE_NORMAL.clone()
  );
  if (axis.lengthSq() <= EPSILON) {
    return DEFAULT_PLANE_NORMAL.clone();
  }
  return axis.normalize();
}

function computeWorldPoint(transform, localPoint) {
  return transform.position.clone().add(transform.orientation.transformVector(localPoint));
}

function computeLocalPoint(transform, worldPoint) {
  const relative = worldPoint.clone().subtract(transform.position);
  const inverse = transform.orientation.clone().conjugate().normalize();
  return inverse.transformVector(relative);
}

function projectPointToPlane(point, planePoint, planeNormal) {
  const normal = planeNormal.clone();
  if (normal.lengthSq() <= EPSILON) {
    return point.clone();
  }
  normal.normalize();
  return point.clone().subtract(normal, point.clone().subtract(planePoint).dot(normal));
}

function isRollingLink(linkType) {
  return linkType === 'rolling' || linkType === 'hybrid';
}

function isDerivableStoredLink(linkType) {
  return linkType === 'rolling';
}

function effectiveCW(clockwise, linkIndex, travellingFromCircle) {
  const base = Boolean(clockwise?.[linkIndex]);
  if (linkIndex === 0 && travellingFromCircle) {
    return !base;
  }
  return base;
}

function layerWrapParams(r0, dr, rampLength, layerIndex) {
  const twoPi = 2.0 * Math.PI;
  const rn = r0 + dr * layerIndex;

  let dPhiRamp = 0.0;
  if (rampLength > EPSILON) {
    dPhiRamp = rampLength / (rn + 0.5 * dr);
    if (dPhiRamp > twoPi) dPhiRamp = twoPi;
    if (dPhiRamp < 0.0) dPhiRamp = 0.0;
  }

  const phiConst = twoPi - dPhiRamp;
  const Lconst = rn * phiConst;
  const Lwrap = Lconst + dPhiRamp * (rn + 0.5 * dr);
  return { rn, dPhiRamp, phiConst, Lconst, Lwrap };
}

function storedToRadiusAndTheta(storedLength, baseRadius, halfWidth, rampLength) {
  const stored = Math.max(0.0, storedLength ?? 0.0);
  const twoPi = 2.0 * Math.PI;
  const r0 = baseRadius + halfWidth;
  const dr = 2.0 * halfWidth;
  const LrampTarget = Math.max(0.0, rampLength ?? 0.0);

  if (!(r0 > EPSILON) || !(dr > EPSILON)) {
    const linearRadius = Number.isFinite(baseRadius) ? Math.max(baseRadius, 0.0) : 0.0;
    const theta = linearRadius > EPSILON ? (stored / linearRadius) : 0.0;
    return { radius: linearRadius, theta, layer: 0, phi: theta, inRamp: false };
  }

  let s = stored;
  let thetaBase = 0.0;
  let n = 0;
  const MAX_LAYERS = 2048;

  while (n < MAX_LAYERS) {
    const wrap = layerWrapParams(r0, dr, LrampTarget, n);
    if (s > wrap.Lwrap + EPSILON) {
      s -= wrap.Lwrap;
      thetaBase += twoPi;
      n += 1;
      continue;
    }

    if (s <= wrap.Lconst + EPSILON || !(wrap.dPhiRamp > EPSILON)) {
      const phi = wrap.rn > EPSILON ? Math.min(wrap.phiConst, s / wrap.rn) : 0.0;
      return { radius: wrap.rn, theta: thetaBase + phi, layer: n, phi, inRamp: false };
    }

    const sRamp = Math.max(0.0, s - wrap.Lconst);
    const a = dr / (2.0 * wrap.dPhiRamp);
    const b = wrap.rn;
    const disc = b * b + 4.0 * a * sRamp;
    const x = (-b + Math.sqrt(Math.max(0.0, disc))) / (2.0 * a);
    const xClamped = Math.max(0.0, Math.min(wrap.dPhiRamp, x));
    const alpha = xClamped / wrap.dPhiRamp;
    const radius = wrap.rn + dr * alpha;
    const phi = wrap.phiConst + xClamped;
    return { radius, theta: thetaBase + phi, layer: n, phi, inRamp: true };
  }

  const rn = r0 + dr * MAX_LAYERS;
  return { radius: rn, theta: thetaBase, layer: MAX_LAYERS, phi: 0.0, inRamp: false };
}

function effectiveRollingRadiusForBake(body, linkType, linkIndex, pathContext) {
  if (!isRollingLink(linkType) || !Number.isFinite(body.radius)) {
    return body.radius;
  }

  const halfWidth = Number.isFinite(pathContext?.halfWidth) ? pathContext.halfWidth : 0.0;
  if (!(halfWidth > EPSILON)) {
    return body.radius;
  }

  const effectiveRadius = body.radius + halfWidth;
  const lastLinkIndex = pathContext.linkTypes.length - 1;
  const isEndpoint = linkIndex === 0 || linkIndex === lastLinkIndex;
  if (isEndpoint && linkType === 'hybrid') {
    const stored = Math.max(0.0, pathContext.storedValues[linkIndex] ?? 0.0);
    if (stored > EPSILON) {
      const { radius } = storedToRadiusAndTheta(stored, body.radius, halfWidth, body.radius * KNOT_SPAN);
      return Math.max(effectiveRadius, radius);
    }
  }

  return effectiveRadius;
}

function deriveRollingSidePoint(body, counterpart, linkType, radius, clockwise, pointIsFirst) {
  if (!isRollingLink(linkType)) {
    return body.position.clone();
  }
  if (!(radius > EPSILON)) {
    throw new Error(`Cannot derive rolling tangent without radius on ${body.path}.`);
  }
  const projectedCounterpart = projectPointToPlane(counterpart.position, body.position, body.planeNormal);
  return pointIsFirst
    ? tangentFromSphereToPoint(
      projectedCounterpart,
      body.position,
      radius,
      body.planeNormal,
      clockwise,
    ).a_sphere
    : tangentFromPointToSphere(
      projectedCounterpart,
      body.position,
      radius,
      body.planeNormal,
      clockwise,
    ).a_sphere;
}

function planesAreParallel(normalA, normalB) {
  if (!normalA || !normalB || normalA.lengthSq() <= EPSILON || normalB.lengthSq() <= EPSILON) {
    return false;
  }
  return Math.abs(Math.abs(normalA.clone().normalize().dot(normalB.clone().normalize())) - 1.0) <= 1e-6;
}

function normalizeInitPolicy(rawValue) {
  if (rawValue === MANUAL_MODE || rawValue === DERIVE_MISSING_POLICY || rawValue === DERIVE_ALL_POLICY) {
    return rawValue;
  }
  return DEFAULT_INIT_POLICY;
}

function normalizeStoredValues(pathPrim, expectedLength) {
  const authored = findDeclaration(pathPrim, 'cablePath:stored');
  if (!authored) {
    return new Array(expectedLength).fill(null);
  }
  const values = normalizeToPlainArray(authored.value);
  if (!Array.isArray(values) || values.length !== expectedLength) {
    throw new Error(
      `${pathPrim.name}: cablePath:stored must have ${expectedLength} entries when authored.`,
    );
  }
  return values.map((value) => Number(value));
}

function normalizeStoredModes(pathPrim, expectedLength) {
  const authored = findDeclaration(pathPrim, 'cablePath:storedMode');
  if (!authored) {
    return new Array(expectedLength).fill(null);
  }
  const values = normalizeToPlainArray(authored.value);
  if (!Array.isArray(values) || values.length !== expectedLength) {
    throw new Error(
      `${pathPrim.name}: cablePath:storedMode must have ${expectedLength} entries when authored.`,
    );
  }
  return values.map((value) => {
    if (value === MANUAL_MODE || value === AUTO_MODE) {
      return value;
    }
    throw new Error(`${pathPrim.name}: unsupported cablePath:storedMode value "${value}".`);
  });
}

function buildBodyContext(index, path, readWorldTransform, bodyCache) {
  if (bodyCache.has(path)) {
    return bodyCache.get(path);
  }

  const prim = index[path];
  if (!prim) {
    throw new Error(`Missing body prim at ${path}.`);
  }

  const transform = readWorldTransform(path);
  const radiusValue = Number(getAttribute(prim, 'radius'));
  const radius = Number.isFinite(radiusValue) ? radiusValue : 0.0;
  const planeNormal = transform.orientation.transformVector(readAxisLocal(prim));
  const context = {
    path,
    prim,
    transform,
    position: transform.position.clone(),
    orientation: transform.orientation.clone(),
    radius,
    planeNormal: planeNormal.lengthSq() > EPSILON ? planeNormal.normalize() : DEFAULT_PLANE_NORMAL.clone(),
  };
  const swivelAxis = readVectorAttribute(prim, 'swivel:axis');
  if (swivelAxis) {
    context.swivel = { entry: context.position.clone(), axis: transform.orientation.transformVector(swivelAxis).normalize() };
  }
  bodyCache.set(path, context);
  return context;
}

// A swivel pulley (prim at its entry point) turns about its entry axis towards
// the neighbour farther from that axis. The other neighbour feeds the line in
// along the axis. Its wheel centre sits one radius out, in their common plane.
function orientSwivel(body, before, after, radius) {
  const { entry, axis } = body.swivel;
  const radial = (other) => {
    const d = other.position.clone().subtract(entry);
    return d.subtract(axis, d.dot(axis));
  };
  const [toBefore, toAfter] = [radial(before), radial(after)];
  const out = toAfter.length() >= toBefore.length() ? toAfter : toBefore;
  if (out.lengthSq() <= EPSILON || !(radius > EPSILON)) {
    throw new Error(`${body.path}: swivel pulley needs a radius and a line leaving off its axis.`);
  }
  out.normalize();
  body.swivel.feed = out === toAfter ? before : after;
  body.position = entry.clone().add(out, radius);
  body.transform = { ...body.transform, position: body.position.clone() };
  body.planeNormal = out.cross(axis).normalize();
  setDeclaration(body.prim, 'swivel:center', fromVector3(body.position), 'point3d', 'custom');
}

// Where a line aims at `body` from `other`: a swivel pulley's feed aims at its entry point.
function aimPoint(body, other) {
  return body.swivel?.feed === other ? body.swivel.entry : body.position;
}

function deriveJointWorldPoints(body0, body1, linkType0, linkType1, clockwise0, clockwise1, pathContext) {
  const rolling0 = isRollingLink(linkType0);
  const rolling1 = isRollingLink(linkType1);
  const radius0 = effectiveRollingRadiusForBake(body0, linkType0, pathContext.linkIndex0, pathContext);
  const radius1 = effectiveRollingRadiusForBake(body1, linkType1, pathContext.linkIndex1, pathContext);

  let world0 = body0.position.clone();
  let world1 = body1.position.clone();

  if (rolling0 && rolling1 && !body0.swivel && !body1.swivel && planesAreParallel(body0.planeNormal, body1.planeNormal)) {
    if (!(radius0 > EPSILON) || !(radius1 > EPSILON)) {
      throw new Error(`Cannot derive rolling-to-rolling tangent without radii on ${body0.path} and ${body1.path}.`);
    }
    const tangents = tangentFromSphereToSphere(
      body0.position,
      radius0,
      clockwise0,
      body1.position,
      radius1,
      clockwise1,
      body0.planeNormal,
    );
    world0 = tangents.a_sphere;
    world1 = tangents.b_sphere;
  } else {
    if (body0.swivel?.feed === body1) {
      world0 = body0.swivel.entry.clone();
    } else if (rolling0) {
      world0 = deriveRollingSidePoint(body0, { position: aimPoint(body1, body0) }, linkType0, radius0, clockwise0, true);
    }
    if (body1.swivel?.feed === body0) {
      world1 = body1.swivel.entry.clone();
    } else if (rolling1) {
      world1 = deriveRollingSidePoint(body1, { position: aimPoint(body0, body1) }, linkType1, radius1, clockwise1, false);
    }
  }

  return { world0, world1 };
}

function resolveJoint(jointPath, jointPrim, context) {
  const {
    body0,
    body1,
    initPolicy,
    linkType0,
    linkType1,
    clockwise0,
    clockwise1,
    pathContext,
  } = context;

  const derivedWorld = deriveJointWorldPoints(body0, body1, linkType0, linkType1, clockwise0, clockwise1, pathContext);
  const authoredLocal0 = readVectorAttribute(jointPrim, 'localPos0');
  const authoredLocal1 = readVectorAttribute(jointPrim, 'localPos1');
  const authoredRestLengthDecl = findDeclaration(jointPrim, 'restLength');
  const authoredRestLength = authoredRestLengthDecl ? Number(authoredRestLengthDecl.value) : null;

  let resolvedLocal0 = null;
  if (initPolicy === DERIVE_ALL_POLICY) {
    resolvedLocal0 = computeLocalPoint(body0.transform, derivedWorld.world0);
  } else if (authoredLocal0) {
    resolvedLocal0 = authoredLocal0;
  } else if (initPolicy === MANUAL_MODE) {
    throw new Error(`${jointPath}: localPos0 is required when cablePath:initPolicy is "manual".`);
  } else {
    resolvedLocal0 = computeLocalPoint(body0.transform, derivedWorld.world0);
  }

  let resolvedLocal1 = null;
  if (initPolicy === DERIVE_ALL_POLICY) {
    resolvedLocal1 = computeLocalPoint(body1.transform, derivedWorld.world1);
  } else if (authoredLocal1) {
    resolvedLocal1 = authoredLocal1;
  } else if (initPolicy === MANUAL_MODE) {
    throw new Error(`${jointPath}: localPos1 is required when cablePath:initPolicy is "manual".`);
  } else {
    resolvedLocal1 = computeLocalPoint(body1.transform, derivedWorld.world1);
  }

  const resolvedWorld0 = computeWorldPoint(body0.transform, resolvedLocal0);
  const resolvedWorld1 = computeWorldPoint(body1.transform, resolvedLocal1);
  const derivedRestLength = resolvedWorld0.distanceTo(resolvedWorld1) / (1 + pathContext.initialStrain);

  let resolvedRestLength = null;
  if (initPolicy === DERIVE_ALL_POLICY) {
    resolvedRestLength = derivedRestLength;
  } else if (Number.isFinite(authoredRestLength)) {
    resolvedRestLength = authoredRestLength;
  } else if (initPolicy === MANUAL_MODE) {
    throw new Error(`${jointPath}: restLength is required when cablePath:initPolicy is "manual".`);
  } else {
    resolvedRestLength = derivedRestLength;
  }

  setDeclaration(jointPrim, 'localPos0', fromVector3(resolvedLocal0), 'point3d', 'custom');
  setDeclaration(jointPrim, 'localPos1', fromVector3(resolvedLocal1), 'point3d', 'custom');
  setDeclaration(jointPrim, 'restLength', resolvedRestLength, 'double', 'custom');

  return {
    jointPath,
    body0Path: body0.path,
    body1Path: body1.path,
    world0: resolvedWorld0,
    world1: resolvedWorld1,
    local0: resolvedLocal0,
    local1: resolvedLocal1,
    restLength: resolvedRestLength,
  };
}

function computeAutoStored(linkIndex, linkType, pathContext) {
  if (!isDerivableStoredLink(linkType)) {
    return null;
  }
  if (linkIndex <= 0 || linkIndex >= pathContext.entityPaths.length - 1) {
    return 0.0;
  }

  const leftJoint = pathContext.jointResults[linkIndex - 1];
  const rightJoint = pathContext.jointResults[linkIndex];
  const body = pathContext.bodies[linkIndex];
  const radians = signedArcLengthOnWheel(
    leftJoint.world1,
    rightJoint.world0,
    body.position,
    1.0,
    Boolean(pathContext.clockwise[linkIndex]),
    body.planeNormal,
    true,
  );
  return Math.max(0.0, body.radius + pathContext.halfWidth) * radians;
}

function resolveStoredValue(linkIndex, pathContext) {
  const { initPolicy, linkTypes, storedValues, storedModes, pathPrim } = pathContext;
  const linkType = linkTypes[linkIndex];
  const hasAuthoredStored = Number.isFinite(storedValues[linkIndex]);
  const storedMode = storedModes[linkIndex];
  const autoStored = computeAutoStored(linkIndex, linkType, pathContext);
  // A swivel pulley's wrap is fixed by where its line leaves.
  if (pathContext.bodies[linkIndex].swivel) {
    return autoStored;
  }

  if (initPolicy === MANUAL_MODE) {
    if (!hasAuthoredStored) {
      throw new Error(
        `${pathPrim.name}: cablePath:stored[${linkIndex}] is required when cablePath:initPolicy is "manual".`,
      );
    }
    return storedValues[linkIndex];
  }

  if (initPolicy === DERIVE_ALL_POLICY && autoStored !== null) {
    return autoStored;
  }

  if (storedMode === MANUAL_MODE) {
    if (!hasAuthoredStored) {
      throw new Error(
        `${pathPrim.name}: cablePath:stored[${linkIndex}] is required when cablePath:storedMode[${linkIndex}] is "manual".`,
      );
    }
    return storedValues[linkIndex];
  }

  if (storedMode === AUTO_MODE && autoStored !== null) {
    return autoStored;
  }

  if (hasAuthoredStored) {
    return storedValues[linkIndex];
  }

  if (autoStored !== null) {
    return autoStored;
  }

  return 0.0;
}

function resolvePath(pathPrim, pathPath, index, readWorldTransform, bodyCache, seenJoints, options = {}) {
  const jointPaths = getRelationship(pathPrim, 'cablePath:joints');
  const linkTypes = normalizeToPlainArray(getAttribute(pathPrim, 'cablePath:linkTypes')) ?? [];
  const clockwise = (normalizeToPlainArray(getAttribute(pathPrim, 'cablePath:clockwise')) ?? [])
    .map((value) => Boolean(value));

  if (jointPaths.length + 1 !== linkTypes.length) {
    throw new Error(`${pathPath}: cablePath:linkTypes must have joint count + 1 entries.`);
  }
  if (clockwise.length !== linkTypes.length) {
    throw new Error(`${pathPath}: cablePath:clockwise must match cablePath:linkTypes length.`);
  }

  const initPolicy = options.deriveAll === true
    ? DERIVE_ALL_POLICY
    : normalizeInitPolicy(getAttribute(pathPrim, 'cablePath:initPolicy'));
  const storedValues = normalizeStoredValues(pathPrim, linkTypes.length);
  const storedModes = normalizeStoredModes(pathPrim, linkTypes.length);
  const halfWidthOverride = options.cablePathHalfWidthOverride;
  const authoredHalfWidth = Number(getAttribute(pathPrim, 'cablePath:halfWidth') ?? 0.0);
  const halfWidth = Math.max(0.0, Number.isFinite(halfWidthOverride)
    ? halfWidthOverride
    : (Number.isFinite(authoredHalfWidth) ? authoredHalfWidth : 0.0));

  const jointDefs = jointPaths.map((jointPath) => {
    const jointPrim = index[jointPath];
    if (!jointPrim) {
      throw new Error(`${pathPath}: missing CableJoint at ${jointPath}.`);
    }
    if (seenJoints.has(jointPath)) {
      throw new Error(`${jointPath}: referenced by multiple CablePath prims, which is not supported.`);
    }
    seenJoints.add(jointPath);

    const body0Targets = getRelationship(jointPrim, 'physics:body0');
    const body1Targets = getRelationship(jointPrim, 'physics:body1');
    if (body0Targets.length !== 1 || body1Targets.length !== 1) {
      throw new Error(`${jointPath}: CableJoint must have exactly one physics:body0 and physics:body1 target.`);
    }
    return {
      jointPath,
      jointPrim,
      body0Path: body0Targets[0],
      body1Path: body1Targets[0],
    };
  });

  const entityPaths = [];
  for (let indexWithinPath = 0; indexWithinPath < jointDefs.length; indexWithinPath += 1) {
    const jointDef = jointDefs[indexWithinPath];
    if (indexWithinPath === 0) {
      entityPaths.push(jointDef.body0Path);
    } else if (entityPaths[indexWithinPath] !== jointDef.body0Path) {
      throw new Error(
        `${pathPath}: cablePath:joints do not form a continuous body chain at ${jointDef.jointPath}.`,
      );
    }
    entityPaths.push(jointDef.body1Path);
  }

  const bodies = entityPaths.map((bodyPath) => buildBodyContext(index, bodyPath, readWorldTransform, bodyCache));
  bodies.forEach((body, i) => {
    if (!body.swivel) return;
    if (i === 0 || i === bodies.length - 1 || linkTypes[i] !== 'rolling') {
      throw new Error(`${pathPath}: swivel pulley ${body.path} must be an interior rolling link.`);
    }
    orientSwivel(body, bodies[i - 1], bodies[i + 1], body.radius + halfWidth);
  });
  const tension = Number(getAttribute(pathPrim, 'cablePath:initialTension') ?? 0);
  const stiffness = Number(getAttribute(pathPrim, 'cablePath:stiffnessPerUnitLength') ?? Infinity);
  const seriesCompliance = Number(getAttribute(pathPrim, 'cablePath:seriesCompliance') ?? 0);
  if (!Number.isFinite(seriesCompliance) || seriesCompliance < 0) {
    throw new Error(`${pathPath}: invalid cablePath:seriesCompliance.`);
  }
  if (!Number.isFinite(tension) || tension < 0 || (tension > 0 && !(stiffness > 0) && !(seriesCompliance > 0))) {
    throw new Error(`${pathPath}: invalid cablePath:initialTension or stiffnessPerUnitLength.`);
  }
  const initialStrain = tension > 0 && stiffness > 0 ? tension / stiffness : 0;
  const authoredRestLengths = jointDefs.map((jointDef) => {
    const raw = getAttribute(jointDef.jointPrim, 'restLength');
    return raw == null ? NaN : Number(raw);
  });
  const jointResults = jointDefs.map((jointDef, jointIndex) => resolveJoint(
    jointDef.jointPath,
    jointDef.jointPrim,
    {
      body0: buildBodyContext(index, jointDef.body0Path, readWorldTransform, bodyCache),
      body1: buildBodyContext(index, jointDef.body1Path, readWorldTransform, bodyCache),
      initPolicy,
      linkType0: linkTypes[jointIndex],
      linkType1: linkTypes[jointIndex + 1],
      clockwise0: effectiveCW(clockwise, jointIndex, true),
      clockwise1: effectiveCW(clockwise, jointIndex + 1, false),
      pathContext: {
        initialStrain,
        linkTypes,
        storedValues,
        halfWidth,
        linkIndex0: jointIndex,
        linkIndex1: jointIndex + 1,
      },
    },
  ));

  if (tension > 0 && seriesCompliance > 0) {
    // Distribute L3 series structural deflection across derived segment rest lengths so the
    // baked path starts at the authored home tension without changing rope strain (S4).
    const derivedIndices = [];
    let totalGeomLength = 0;
    jointResults.forEach((jr, jIdx) => {
      const isDerived = initPolicy === DERIVE_ALL_POLICY || !Number.isFinite(authoredRestLengths[jIdx]);
      if (isDerived) {
        const d = jr.world0.distanceTo(jr.world1);
        derivedIndices.push({ jIdx, d });
        totalGeomLength += d;
      }
    });
    if (totalGeomLength > 1e-9) {
      const structuralDeflection = tension * seriesCompliance;
      derivedIndices.forEach(({ jIdx, d }) => {
        const nextRest = Math.max(1e-9, jointResults[jIdx].restLength - structuralDeflection * (d / totalGeomLength));
        jointResults[jIdx].restLength = nextRest;
        setDeclaration(jointDefs[jIdx].jointPrim, 'restLength', nextRest, 'double', 'custom');
      });
    }
  }

  const pathContext = {
    pathPrim,
    initPolicy,
    linkTypes,
    clockwise,
    storedValues,
    storedModes,
    halfWidth,
    entityPaths,
    bodies,
    jointResults,
  };
  const resolvedStored = linkTypes.map((_, linkIndex) => resolveStoredValue(linkIndex, pathContext));

  setDeclaration(pathPrim, 'cablePath:stored', resolvedStored, 'double[]', 'custom');
  setDeclaration(
    pathPrim,
    'cablePath:storedMode',
    resolvedStored.map(() => MANUAL_MODE),
    'token[]',
    'custom',
  );
  setDeclaration(pathPrim, 'cablePath:initPolicy', MANUAL_MODE, 'token', 'custom');
  if (Number.isFinite(halfWidthOverride)) {
    setDeclaration(pathPrim, 'cablePath:halfWidth', halfWidth, 'double', 'custom');
  }

  return {
    pathPath,
    resolvedStored,
    jointResults,
  };
}

export function bakeCableSceneAst(ast, options = {}) {
  const bakedAst = cloneAst(ast);
  normalizeSceneUnits(bakedAst);
  const index = indexPrims(bakedAst.statements);
  const readWorldTransform = createRigidTransformReader(path => index[path]);
  const bodyCache = new Map();
  const seenJoints = new Set();

  const pathEntries = Object.entries(index)
    .filter(([, prim]) => getRelationship(prim, 'cablePath:joints').length > 0)
    .sort(([left], [right]) => left.localeCompare(right));

  const resolvedPaths = pathEntries.map(([pathPath, pathPrim]) => resolvePath(
    pathPrim,
    pathPath,
    index,
    readWorldTransform,
    bodyCache,
    seenJoints,
    options,
  ));

  return {
    ast: bakedAst,
    resolvedPaths,
  };
}

export function bakeCableSceneUsdaSource(sourceText, options = {}) {
  const parsedAst = parseUsdaAst(sourceText);
  const baked = bakeCableSceneAst(parsedAst, options);
  return {
    ...baked,
    source: serializeUsdaSceneAst(baked.ast),
  };
}
