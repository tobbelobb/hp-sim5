import { ResolutionGovernor } from './resolution_governor.js';
import * as THREE from 'three';

import Vector3 from './vector3.js';
import { buildPlaneBasis } from './geometry3.js';
import { writeSlackCablePositions } from './cable_shape.js';
import { MAX_DRAPE_POINTS, writeDrapedCable } from './cable_drape.js';
import { LineSurfaces } from './line_surfaces.js';
import { bedSize, LINE_RADIUS, linesTouch } from './print_bed.js';
import { printRelief } from './print_relief.js';
import { Stage3D } from './stage_3d.js';
import { CableLineBatch } from './cable_lines_3d.js';
import { DEFAULT_COLOR_THEME, resolveColorTheme } from './color_themes.js';
import { MachineDetails3D } from './machine_details_3d.js';
import {
  PositionComponent,
  RadiusComponent,
  OrientationComponent,
  RenderableComponent,
  RigidBodyComponent,
  layeringEnabled,
} from './ecs.js';
import {
  CablePathComponent,
  CableJointComponent,
  CableLinkComponent,
  SwivelPulleyComponent,
  cableGeometricStoredLength,
  storedToRadiusAndTheta,
} from './cable_joints_core.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { SpoolStateComponent, getSpoolLocalAxis } from '../../../hp-sim-3d/app/hangprinter_spools.js';

const EPSILON = 1e-9;

// How far it is along a free span, bent or not.
function spanLength({ attachmentPointA_world: a, attachmentPointB_world: b }, bends) {
  if (!bends) return a.distanceTo(b);
  const points = [a.x, a.y, a.z, ...bends, b.x, b.y, b.z];
  let sum = 0;
  for (let i = 3; i < points.length; i += 3) sum += Math.hypot(points[i] - points[i-3], points[i+1] - points[i-2], points[i+2] - points[i-1]);
  return sum;
}
const ARC_SEGMENTS = 48;
const JOINT_LINE_SEGMENTS = 24;
const CABLE_LINE_WIDTH_PX = 1.6;
const AXIS_HALF_LENGTH = 2.5;
const DEFAULT_CABLE_COLOR = '#ffd34d';
const WORKSHOP_LINE_COLOR = '#e0a64f';
const HIGHLIGHT_COLOR = '#ffe9a8';
const DEFAULT_PLANE_NORMAL = new Vector3(0, 0, 1);
const ORIENTATION_BACK_COLOR = '#2a3542';
const KNOT_MARKER_COLOR = '#ff3b30';
const KNOT_MARKER_RADIUS = 0.002;
const FORCE_SIGN_FALLBACK_FLOAT_OFFSET = 0.024;
const FORCE_SIGN_WIDTH = 0.055;
const FORCE_SIGN_HEIGHT = 0.0204;
const FORCE_SIGN_WIDTH_PX = 48;
const FORCE_SIGN_HEIGHT_PX = 18;
const FORCE_SIGN_JOINT_CLEARANCE_PX = 10;
const FORCE_SIGN_CONNECTOR_COLOR = '#ffd34d';
const FORCE_SIGN_SPREAD_MARGIN = 0.004;
const FORCE_SIGN_SPREAD_MARGIN_PX = 8;
const FORCE_SIGN_SPREAD_ITERATIONS = 10;
const PRINT_SURFACE_Z = 0.0;
const MACHINE_MIN_HALF_EXTENT = 0.18;
const MACHINE_EXTENT_MARGIN = 0.08;
const STAGE_FLOOR_CLEARANCE = 0.02;
const DEFAULT_EXTRUDER_COLOR = '#dda46b';
const DEFAULT_REFERENCE_COLOR = '#79b1e0';
const DEFAULT_TRACE_COLOR = '#ffffff';
const DEFAULT_TRACE_MARKER_COLOR = '#76c5bb';
const DEFAULT_NAV_CURSOR_COLOR = '#ffd34d';
const DEFAULT_TRACE_POINT_SIZE = 3;
const EXTRUSION_BEAD_WIDTH = 0.0008;
const EXTRUSION_MIN_PIXEL_SIZE = 3;
// Below this width on screen, a raised bead and a flat ribbon look the same.
const RIBBON_BELOW_PIXELS = 3;
const WORKSHOP_PRINT_COLOR = '#af4c2b';
const DEFAULT_TRACE_Z = 0.0;
const DEFAULT_MARKER_Z = 0.005;
const TRACE_LABEL_WIDTH_PX = 163.8;
const TRACE_LABEL_HEIGHT_PX = 32;
const TRACE_LABEL_OFFSET_PX = 14;
const TRACE_ENTITY_SNAP_RADIUS_PX = 12;
const DEFAULT_NAV_CURSOR_MIN_SIZE = 0.0012;
const DEFAULT_NAV_CURSOR_PIXEL_SIZE = 18;
const DEFAULT_ORBIT_AZIMUTH = -Math.PI * 0.25;
const DEFAULT_ORBIT_POLAR = 1.05;
const CAMERA_MIN_NEAR = 0.0001;
const CAMERA_NEAR_PER_DISTANCE = 0.004;
const CYLINDER_LOCAL_UP = new THREE.Vector3(0, 1, 0);

const PILL_STYLES = {
  force: {
    width: 140.8, height: 52, pad: 4, radius: 12, lineWidth: 5, textY: 0.52,
    fill: 'rgba(12, 17, 31, 1.0)', stroke: 'rgba(255, 211, 77, 0.96)',
    textColor: '#f7fbff', font: '600 36px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif',
  },
  trace: {
    width: 332.8, height: 64, pad: 3, radius: 10, lineWidth: 3, textY: 0.53,
    fill: 'rgba(12, 17, 31, 0.92)', stroke: 'rgba(56, 189, 248, 0.95)',
    textColor: '#62d5ff', font: '600 24px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif',
  },
  preview: {
    width: 332.8, height: 64, pad: 3, radius: 10, lineWidth: 3, textY: 0.53,
    fill: 'rgba(18, 38, 52, 0.86)', stroke: 'rgba(45, 212, 191, 0.82)',
    textColor: '#bff8f2', font: '600 24px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif',
  },
};

const finiteOr = (value, fallback) => (Number.isFinite(value) ? value : fallback);
const finiteVec3 = (v) => Boolean(v && Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z));
const dotVec3 = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
const setAllVisible = (objects, visible) => { for (const obj of objects) if (obj) obj.visible = visible; };

function getUpDirection(world) {
  const g = world?.getResource?.('gravity');
  return finiteVec3(g) && g.lengthSq() > EPSILON ? g.clone().normalize().scale(-1) : new Vector3(0, 0, 1);
}

function getRenderPlaneNormal(world, entityId, defaultPlaneNormal) {
  const linkComp = world.getComponent(entityId, CableLinkComponent);
  if (linkComp?.cablePlaneNormalLocal) {
    const local = linkComp.cablePlaneNormalLocal.clone();
    const q = world.getComponent(entityId, OrientationComponent)?.quaternion;
    if (q?.transformVector) {
      const worldNormal = q.transformVector(local);
      if (worldNormal.lengthSq() > EPSILON) return worldNormal.normalize();
    }
    if (local.lengthSq() > EPSILON) return local.normalize();
  }
  if (linkComp?.cablePlaneNormal && linkComp.cablePlaneNormal.lengthSq() > EPSILON) {
    return linkComp.cablePlaneNormal.clone().normalize();
  }
  return defaultPlaneNormal.clone().normalize();
}

function angleOnPlane(point, center, basis) {
  const rel = point.clone().subtract(center);
  return Math.atan2(rel.dot(basis.v), rel.dot(basis.u));
}

// Complete layers go to `turns` when given. They look the same from any start angle.
function appendStoredWrapArcSpecs(world, arcSpecs, path, linkIndex, center, bodyRadius, attachmentPoint, basis, color, layering, turns = null, normal = null) {
  if (!center || !Number.isFinite(bodyRadius) || bodyRadius <= EPSILON || !attachmentPoint) return;
  const stored = Math.max(0.0, cableGeometricStoredLength(world, path, linkIndex));
  if (!(stored > EPSILON)) return;

  const startAngle = angleOnPlane(attachmentPoint, center, basis);
  const cw = Boolean(path?.cw?.[linkIndex]);
  const maxAngle = 2.0 * Math.PI - 0.0001;

  if (!layering) {
    const deltaTheta = Math.min(stored / bodyRadius, maxAngle);
    arcSpecs.push({ center, radius: bodyRadius, basis, startAngle, endAngle: cw ? startAngle - deltaTheta : startAngle + deltaTheta, cw, color });
    return;
  }

  const halfWidth = Number.isFinite(path?.cableHalfWidth) ? Math.max(0.0, path.cableHalfWidth) : 0.0;
  const baseRadius = bodyRadius + halfWidth;
  if (!(baseRadius > EPSILON)) return;

  const fullWidth = 2.0 * halfWidth;
  let remaining = stored;
  for (let layer = 0; remaining > EPSILON && layer < 128; layer += 1) {
    const radius = baseRadius + fullWidth * layer;
    const circumference = 2.0 * Math.PI * radius;
    const arcLen = Math.min(remaining, circumference);
    if (!(arcLen > EPSILON)) break;
    if (turns && arcLen >= circumference - 1e-6) {
      turns.add(center, radius, normal, halfWidth, color);
      remaining -= arcLen;
      if (!(fullWidth > EPSILON)) break;
      continue;
    }
    const deltaTheta = arcLen >= circumference - 1e-6 ? 2.0 * Math.PI : Math.min(arcLen / radius, maxAngle);
    arcSpecs.push({ center, radius, basis, startAngle, endAngle: cw ? startAngle - deltaTheta : startAngle + deltaTheta, cw, color });
    remaining -= arcLen;
    if (!(fullWidth > EPSILON)) break;
  }
}

// Writes the arc with segments proportional to its sweep (ARC_SEGMENTS per full turn).
function writeArcPositions(positions, center, radius, basis, startAngle, endAngle, cw) {
  const twoPi = Math.PI * 2;
  let end = endAngle;
  if (cw) while (end > startAngle) end -= twoPi;
  else while (end < startAngle) end += twoPi;

  const sweep = end - startAngle;
  const segments = Math.min(ARC_SEGMENTS, Math.max(2, Math.ceil((Math.abs(sweep) / twoPi) * ARC_SEGMENTS)));
  for (let i = 0; i <= segments; i += 1) {
    const ang = startAngle + sweep * (i / segments);
    const cos = Math.cos(ang), sin = Math.sin(ang);
    const idx = i * 3;
    positions[idx] = center.x + basis.u.x * radius * cos + basis.v.x * radius * sin;
    positions[idx + 1] = center.y + basis.u.y * radius * cos + basis.v.y * radius * sin;
    positions[idx + 2] = center.z + basis.u.z * radius * cos + basis.v.z * radius * sin;
  }
  return segments + 1;
}

function createDualColorGeometry(baseGeometry, primaryColor, secondaryColor = ORIENTATION_BACK_COLOR) {
  const geometry = baseGeometry.clone();
  const positions = geometry.attributes.position;
  const colors = new Float32Array(positions.count * 3);
  const primary = new THREE.Color(primaryColor);
  const secondary = new THREE.Color(secondaryColor);
  for (let i = 0; i < positions.count; i += 1) {
    const src = positions.getX(i) >= 0 ? primary : secondary;
    colors[i * 3] = src.r;
    colors[i * 3 + 1] = src.g;
    colors[i * 3 + 2] = src.b;
  }
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  return geometry;
}

function disposeObject(obj) {
  if (!obj) return;
  obj.traverse((child) => {
    if (child.geometry && child.userData.ownsGeometry) child.geometry.dispose();
    if (child.material && child.userData.ownsMaterial) {
      const mats = Array.isArray(child.material) ? child.material : [child.material];
      for (const mat of mats) {
        if (mat.map && child.userData.ownsTexture) mat.map.dispose();
        mat.dispose();
      }
    }
  });
}

function formatConstraintForce(forceN) {
  const v = Number.isFinite(forceN) ? Math.max(0.0, forceN) : 0.0;
  if (v >= 1000.0) return `${(v / 1000.0).toFixed(1)} kN`;
  if (v >= 100.0) return `${v.toFixed(0)} N`;
  if (v >= 10.0) return `${v.toFixed(1)} N`;
  return `${v.toFixed(2)} N`;
}

function totalConstraintForceMagnitude(joint) {
  const direct = Number.isFinite(joint?.constraintForceMagnitude) ? Math.max(0.0, joint.constraintForceMagnitude) : 0.0;
  const transferred = Number.isFinite(joint?.transferredConstraintForceMagnitude) ? Math.max(0.0, joint.transferredConstraintForceMagnitude) : 0.0;
  return Math.max(direct, transferred);
}

function paintPillCanvas(ctx, style, text) {
  const { width, height, pad, radius, lineWidth, fill, stroke, textColor, font, textY } = style;
  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = fill;
  ctx.strokeStyle = stroke;
  ctx.lineWidth = lineWidth;
  ctx.beginPath();
  if (typeof ctx.roundRect === 'function') ctx.roundRect(pad, pad, width - pad * 2, height - pad * 2, radius);
  else ctx.rect(pad, pad, width - pad * 2, height - pad * 2);
  ctx.fill();
  ctx.stroke();
  ctx.fillStyle = textColor;
  ctx.font = font;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, width * 0.5, height * textY);
}

function createPillSprite(styleKey, text, { renderOrder, opacity = 1.0, sizeAttenuation = true, fallbackColor = 0xffffff } = {}) {
  const style = PILL_STYLES[styleKey];
  let texture = null;
  if (typeof document !== 'undefined' && typeof document.createElement === 'function') {
    const canvas = document.createElement('canvas');
    canvas.width = style.width;
    canvas.height = style.height;
    const ctx = canvas.getContext('2d');
    if (ctx) {
      paintPillCanvas(ctx, style, text);
      texture = new THREE.CanvasTexture(canvas);
      texture.colorSpace = THREE.SRGBColorSpace;
      texture.needsUpdate = true;
    }
  }
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({
    map: texture,
    color: texture ? 0xffffff : fallbackColor,
    transparent: true,
    opacity,
    depthTest: false,
    depthWrite: false,
    sizeAttenuation,
    toneMapped: false,
  }));
  sprite.renderOrder = renderOrder;
  sprite.frustumCulled = false;
  sprite.userData = { ownsMaterial: true, ownsTexture: Boolean(texture), text, styleKey };
  return sprite;
}

function updatePillSprite(sprite, text, styleKey = sprite?.userData?.styleKey) {
  if (!sprite || (sprite.userData.text === text && sprite.userData.styleKey === styleKey)) return;
  sprite.userData.text = text;
  sprite.userData.styleKey = styleKey;
  const map = sprite.material?.map;
  const ctx = map?.image?.getContext?.('2d');
  if (!ctx) return;
  paintPillCanvas(ctx, PILL_STYLES[styleKey], text);
  map.needsUpdate = true;
}

function getWorldUnitsPerScreenPixel(camera, worldPosition, viewportHeight) {
  if (!camera || !worldPosition || !Number.isFinite(viewportHeight) || viewportHeight <= 0) return null;
  if (camera.isPerspectiveCamera && Number.isFinite(camera.fov)) {
    const forward = new THREE.Vector3();
    camera.getWorldDirection(forward);
    const depth = worldPosition.clone().sub(camera.position).dot(forward);
    if (!(depth > EPSILON)) return null;
    return (2.0 * depth * Math.tan(THREE.MathUtils.degToRad(camera.fov) * 0.5)) / viewportHeight;
  }
  if (camera.isOrthographicCamera && Number.isFinite(camera.top) && Number.isFinite(camera.bottom)) {
    const zoom = Number.isFinite(camera.zoom) && camera.zoom > EPSILON ? camera.zoom : 1.0;
    return ((camera.top - camera.bottom) / zoom) / viewportHeight;
  }
  return null;
}

function getForceSignScreenScale(camera, viewportHeight) {
  if (!camera?.isPerspectiveCamera || !Number.isFinite(camera.fov) || !Number.isFinite(viewportHeight) || viewportHeight <= 0) {
    return { width: FORCE_SIGN_WIDTH, height: FORCE_SIGN_HEIGHT };
  }
  const fovScale = 2.0 / (viewportHeight / Math.tan(THREE.MathUtils.degToRad(camera.fov) * 0.5));
  return { width: FORCE_SIGN_WIDTH_PX * fovScale, height: FORCE_SIGN_HEIGHT_PX * fovScale };
}

function spreadForceSignSpecs(forceSignSpecs, camera, viewportHeight) {
  const right = new THREE.Vector3(1, 0, 0);
  const up = new THREE.Vector3(0, 1, 0);
  if (camera?.quaternion) {
    right.applyQuaternion(camera.quaternion).normalize();
    up.applyQuaternion(camera.quaternion).normalize();
  } else if (finiteVec3(forceSignSpecs?.[0]?.upDirection)) {
    const u = forceSignSpecs[0].upDirection;
    up.set(u.x, u.y, u.z).normalize();
  }

  const items = [];
  for (const spec of forceSignSpecs ?? []) {
    const pA = spec?.joint?.attachmentPointA_world;
    const pB = spec?.joint?.attachmentPointB_world;
    const jointPos = finiteVec3(pA) && finiteVec3(pB)
      ? new THREE.Vector3((pA.x + pB.x) * 0.5, (pA.y + pB.y) * 0.5, (pA.z + pB.z) * 0.5)
      : null;
    spec.jointPosition = jointPos;
    if (!jointPos || !finiteVec3(spec.upDirection)) {
      spec.position = null;
      continue;
    }
    const wupp = getWorldUnitsPerScreenPixel(camera, jointPos, viewportHeight);
    const offset = wupp ? (FORCE_SIGN_HEIGHT_PX * 0.5 + FORCE_SIGN_JOINT_CLEARANCE_PX) * wupp : FORCE_SIGN_FALLBACK_FLOAT_OFFSET;
    const anchor = jointPos.clone().add(new THREE.Vector3(spec.upDirection.x * offset, spec.upDirection.y * offset, spec.upDirection.z * offset));
    spec.position = anchor;
    if (forceSignSpecs.length < 2) continue;

    const awupp = getWorldUnitsPerScreenPixel(camera, anchor, viewportHeight);
    const x = dotVec3(anchor, right);
    const y = dotVec3(anchor, up);
    items.push({
      spec, anchor, baseX: x, baseY: y, x, y,
      halfWidth: awupp ? FORCE_SIGN_WIDTH_PX * 0.5 * awupp : FORCE_SIGN_WIDTH * 0.5,
      halfHeight: awupp ? FORCE_SIGN_HEIGHT_PX * 0.5 * awupp : FORCE_SIGN_HEIGHT * 0.5,
      margin: awupp ? FORCE_SIGN_SPREAD_MARGIN_PX * awupp : FORCE_SIGN_SPREAD_MARGIN,
    });
  }

  for (let iter = 0; iter < FORCE_SIGN_SPREAD_ITERATIONS && items.length >= 2; iter += 1) {
    let moved = false;
    for (let i = 0; i < items.length; i += 1) {
      for (let j = i + 1; j < items.length; j += 1) {
        const a = items[i], b = items[j];
        const dx = b.x - a.x, dy = b.y - a.y;
        const margin = Math.max(a.margin, b.margin);
        const ox = a.halfWidth + b.halfWidth + margin - Math.abs(dx);
        const oy = a.halfHeight + b.halfHeight + margin - Math.abs(dy);
        if (!(ox > 0.0 && oy > 0.0)) continue;
        moved = true;
        if (ox < oy) {
          const shift = ox * 0.5 * (dx === 0.0 ? (i % 2 === 0 ? 1.0 : -1.0) : Math.sign(dx));
          a.x -= shift; b.x += shift;
        } else {
          const shift = oy * 0.5 * (dy === 0.0 ? (i % 2 === 0 ? 1.0 : -1.0) : Math.sign(dy));
          a.y -= shift; b.y += shift;
        }
      }
    }
    if (!moved) break;
  }

  for (const item of items) {
    item.spec.position = item.anchor.clone()
      .addScaledVector(right, item.x - item.baseX)
      .addScaledVector(up, item.y - item.baseY);
  }
}

export function collectRigidGroupEdges(memberCount, renderSegments) {
  if (!Number.isInteger(memberCount) || memberCount < 2) return [];
  const edges = [];
  const seen = new Set();
  const addEdge = (a, b) => {
    if (!Number.isInteger(a) || !Number.isInteger(b) || a < 0 || b < 0 || a >= memberCount || b >= memberCount || a === b) return;
    const key = a < b ? `${a}:${b}` : `${b}:${a}`;
    if (!seen.has(key)) { seen.add(key); edges.push([a, b]); }
  };

  if (Array.isArray(renderSegments) && renderSegments.length > 0) {
    for (const seg of renderSegments) {
      if (!Array.isArray(seg) || seg.length < 2) continue;
      for (let i = 0; i < seg.length - 1; i += 1) addEdge(seg[i], seg[i + 1]);
      if (seg.length > 2 && seg[0] !== seg[seg.length - 1]) addEdge(seg[seg.length - 1], seg[0]);
    }
    return edges;
  }
  for (let a = 0; a < memberCount; a += 1) {
    for (let b = a + 1; b < memberCount; b += 1) addEdge(a, b);
  }
  return edges;
}

export class RenderSystem3D {
  runInPause = true;

  constructor(canvas, options = {}) {
    this.canvas = canvas;
    this.options = options;
    this.defaultPlaneNormal = options.planeNormal ? options.planeNormal.clone().normalize() : DEFAULT_PLANE_NORMAL.clone();
    this.scene = new THREE.Scene();

    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: options.antialias ?? true, powerPreference: 'high-performance' });
    const ua = typeof navigator !== 'undefined' ? (navigator.userAgent || '') : '';
    const dpr = typeof window !== 'undefined' ? (window.devicePixelRatio || 1) : 1;
    this.resolution = new ResolutionGovernor(Math.min(dpr, /Android|iPhone|iPad|iPod/i.test(ua) ? 1.5 : 2));
    this.renderer.setPixelRatio(this.resolution.full);
    this._stillTimer = null;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;

    const width = Math.max(1, canvas.clientWidth || canvas.width || 1);
    const height = Math.max(1, canvas.clientHeight || canvas.height || 1);
    this.renderer.setSize(width, height, false);

    this.camera = new THREE.PerspectiveCamera(48, width / height, 0.0001, 30.0);
    const targetX = finiteOr(options.targetX, 0.0);
    const targetY = finiteOr(options.targetY, 0.0);
    const camZ = finiteOr(options.cameraZ, 2.2);
    this.camera.position.set(targetX, targetY + 0.04, camZ);
    this.camera.up.set(0, 0, 1);
    this.camera.lookAt(targetX, targetY, 0);
    this._baseViewTarget = new THREE.Vector3(targetX, targetY, 0);
    this._baseCameraDistance = Math.max(0.001, finiteOr(options.cameraDistance, this.camera.position.clone().sub(this._baseViewTarget).length()));
    this.viewScaleMultiplier = 1.0;
    this.viewOffsetX = 0.0;
    this.viewOffsetY = 0.0;
    this.viewOffsetZ = 0.0;
    this.orbitMinPolarAngle = finiteOr(options.minOrbitPolarAngle, 1e-6);
    this.orbitMaxPolarAngle = finiteOr(options.maxOrbitPolarAngle, Math.PI - 1e-6);
    this.orbitRotateSpeed = finiteOr(options.orbitRotateSpeed, 1.0);
    this.orbitAzimuth = finiteOr(options.initialOrbitAzimuth, DEFAULT_ORBIT_AZIMUTH);
    this.orbitPolar = THREE.MathUtils.clamp(finiteOr(options.initialOrbitPolar, DEFAULT_ORBIT_POLAR), this.orbitMinPolarAngle, this.orbitMaxPolarAngle);
    this._applyCameraFromViewTransform();

    this.renderOnSimulationStep = options.renderOnSimulationStep ?? false;
    this.drawingSuspended = false;
    this.referencePaths = [];
    this.referenceMetadata = null;
    this.referenceColor = DEFAULT_REFERENCE_COLOR;
    this.referenceRequestedVisible = false;
    this.referenceVisible = false;
    this.referenceDirty = false;
    this.positionTraceEnabled = false;
    this.measureEnabled = false;
    this.positionTraceColor = DEFAULT_TRACE_COLOR;
    this.positionTraceRadiusPx = 1.25;
    this.positionTracePoints = [];
    this.positionTraceMarkers = [];
    this.positionTraceMarkerLabels = [];
    this.positionTracePreview = null;
    this.drawnPositionTraceCount = 0;
    this.drawnPositionTraceMarkerCount = 0;
    this.drawnExtrusionCount = 0;
    this.navigationCursorVisible = false;
    this._animationLoopActive = false;
    this._requestRenderHandle = null;
    this._lastWorld = null;
    // Set by the application: a step of a camera move in progress, and a
    // notice that the user has taken the camera.
    this.cameraMove = null;
    this.onFrame = null; // Labels drawn in HTML follow the picture.
    this.onUserOrbit = null;

    this.extrusionPointCloud = new AppendOnlyPointCloud(this.scene, {
      chunkSize: 65536, color: DEFAULT_CABLE_COLOR, beadWidth: EXTRUSION_BEAD_WIDTH,
      minPixelSize: EXTRUSION_MIN_PIXEL_SIZE, zOffset: DEFAULT_TRACE_Z,
    });
    this.extrusionPointCloud.setViewport(height, this.renderer.getPixelRatio());

    this.stage = new Stage3D(this.scene, this.renderer);
    this._stageMovingMembers = new Set();
    this.surfaces = new LineSurfaces();
    this.root = new THREE.Group();
    this.scene.add(this.root);

    this._ownedOverlays = [];
    const axesGeom = new THREE.BufferGeometry();
    axesGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array([
      -AXIS_HALF_LENGTH, 0, 0, AXIS_HALF_LENGTH, 0, 0,
      0, -AXIS_HALF_LENGTH, 0, 0, AXIS_HALF_LENGTH, 0,
      0, 0, -AXIS_HALF_LENGTH, 0, 0, AXIS_HALF_LENGTH,
    ]), 3));
    axesGeom.setAttribute('color', new THREE.BufferAttribute(new Float32Array(18), 3));
    this.axes = this._addOverlay(new THREE.LineSegments(axesGeom, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false })));

    this.referenceMaterial = new THREE.LineBasicMaterial({ color: DEFAULT_REFERENCE_COLOR, transparent: true, opacity: 0.95, depthWrite: false, toneMapped: false });
    this.referenceLines = this._addOverlay(new THREE.LineSegments(new THREE.BufferGeometry(), this.referenceMaterial), 900, false);

    this.positionTraceMaterial = new THREE.PointsMaterial({ color: DEFAULT_TRACE_COLOR, size: DEFAULT_TRACE_POINT_SIZE, sizeAttenuation: false, transparent: true, opacity: 0.92, depthWrite: false, toneMapped: false });
    this.positionTracePointsObject = this._addOverlay(new THREE.Points(new THREE.BufferGeometry(), this.positionTraceMaterial), 920);

    this.positionTraceMarkerMaterial = new THREE.PointsMaterial({ color: DEFAULT_TRACE_MARKER_COLOR, size: DEFAULT_TRACE_POINT_SIZE + 2, sizeAttenuation: false, transparent: true, opacity: 0.98, depthWrite: false, toneMapped: false });
    this.positionTraceMarkersObject = this._addOverlay(new THREE.Points(new THREE.BufferGeometry(), this.positionTraceMarkerMaterial), 930);

    this.positionTracePreviewMaterial = new THREE.PointsMaterial({ color: DEFAULT_TRACE_MARKER_COLOR, size: DEFAULT_TRACE_POINT_SIZE, sizeAttenuation: false, transparent: true, opacity: 0.64, depthWrite: false, depthTest: false, toneMapped: false });
    this.positionTracePreviewObject = this._addOverlay(new THREE.Points(new THREE.BufferGeometry(), this.positionTracePreviewMaterial), 935, false);

    const navGeom = new THREE.BufferGeometry();
    navGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array([-1, 0, 0, 1, 0, 0, 0, -1, 0, 0, 1, 0, 0, 0, -1, 0, 0, 1]), 3));
    this.navigationCursorMaterial = new THREE.LineBasicMaterial({ color: DEFAULT_NAV_CURSOR_COLOR, transparent: true, opacity: 0.95, depthWrite: false, depthTest: false, toneMapped: false });
    this.navigationCursorObject = this._addOverlay(new THREE.LineSegments(navGeom, this.navigationCursorMaterial), 940, false);

    this.sharedSphereGeometry = new THREE.SphereGeometry(1, 24, 16);
    this.sharedCylinderGeometry = new THREE.CylinderGeometry(1, 1, 1, 24, 1, false);
    this.orientedSphereGeometryCache = new Map();
    this.orientedCylinderGeometryCache = new Map();
    this.sphereMaterialCache = new Map();
    this.orientedSphereMaterial = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.42, metalness: 0.1 });
    this.knotMarkerMaterial = new THREE.MeshBasicMaterial({ color: KNOT_MARKER_COLOR });

    this.circleMeshes = new Map();
    this.cableLines = new CableLineBatch(this.root, { linewidth: CABLE_LINE_WIDTH_PX });
    this.cableLines.setResolution(width, height);
    this._lineScratch = new Float32Array((ARC_SEGMENTS + 1) * 3);
    this._spanPoints = new Float32Array(MAX_DRAPE_POINTS * 3);
    this._spanLengths = new Float32Array(MAX_DRAPE_POINTS);
    this.machineDetails = new MachineDetails3D(this.root, { collectEdges: collectRigidGroupEdges });
    this.colorThemeId = null;
    this._applyColorTheme(DEFAULT_COLOR_THEME);

    this.knotMarkers = [];
    this.forceSigns = [];
    this.forceSignConnectors = [];
    this._activeCircleIds = new Set();
    this.highlightedPath = null;

    this._raycaster = new THREE.Raycaster();
    this._rayNdc = new THREE.Vector2();
    this._rayPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), 0);
    this._rayPlaneNormal = new THREE.Vector3(0, 0, 1);
    this._rayPlanePoint = new THREE.Vector3();
    this._rayHit = new THREE.Vector3();
    this._traceLabelRight = new THREE.Vector3(1, 0, 0);
    this._traceLabelUp = new THREE.Vector3(0, 1, 0);
    this._lastWidth = width;
    this._lastHeight = height;

    this._onWindowResize = null;
    if (options.autoResize !== false && typeof window !== 'undefined') {
      this._onWindowResize = () => this._resizeToDisplaySize();
      window.addEventListener('resize', this._onWindowResize);
    }
  }

  _addOverlay(object, renderOrder = 0, visible = true) {
    object.frustumCulled = false;
    object.visible = visible;
    if (renderOrder) object.renderOrder = renderOrder;
    object.userData.ownsGeometry = true;
    object.userData.ownsMaterial = true;
    this.scene.add(object);
    this._ownedOverlays.push(object);
    return object;
  }

  _ensurePool(pool, count, factory) {
    while (pool.length < count) {
      const item = factory();
      pool.push(item);
      this.root.add(item);
    }
  }

  _clearPool(pool, dispose = false) {
    for (const item of pool) {
      this.root.remove(item);
      if (dispose) disposeObject(item);
    }
    pool.length = 0;
  }

  // The height that pictures are drawn at, in CSS pixels. Asking the canvas
  // instead would lay out the page in the middle of every picture.
  _viewportHeight() {
    if (this._lastHeight > 0) return this._lastHeight;
    return Math.max(1,this.renderer?.domElement?.clientHeight || this.renderer?.domElement?.height || this.canvas?.clientHeight || this.canvas?.height || 1);
  }

  setAnimationLoop(callback) {
    if (this._requestRenderHandle != null && typeof cancelAnimationFrame === 'function') {
      cancelAnimationFrame(this._requestRenderHandle);
      this._requestRenderHandle = null;
    }
    this._animationLoopActive = typeof callback === 'function';
    this.renderer.setAnimationLoop(callback);
  }

  clearAnimationLoop() {
    this.setAnimationLoop(null);
  }

  requestRender(world = null) {
    if (world) this._lastWorld = world;
    if (this.drawingSuspended || this._animationLoopActive || this._requestRenderHandle != null) return;
    const draw = () => {
      this._requestRenderHandle = null;
      if (this.drawingSuspended || this._animationLoopActive) return;
      if (this._lastWorld) this.update(this._lastWorld, 0);
      else this.renderer.render(this.scene, this.camera);
    };
    if (typeof requestAnimationFrame === 'function') this._requestRenderHandle = requestAnimationFrame(draw);
    else draw();
  }

  _setPixelRatio(ratio) {
    if (this.renderer.getPixelRatio() === ratio) return;
    this.renderer.setPixelRatio(ratio);
    this.extrusionPointCloud.setViewport(this._lastHeight, ratio);
  }

  // Motion may run with fewer pixels. A picture that stands still never does.
  _governResolution() {
    const { full } = this.resolution;
    clearTimeout(this._stillTimer);
    if (this._drawingStill) { this._setPixelRatio(full); return; }
    if (!this._animationLoopActive) this.resolution.pause();
    const ratio = this._animationLoopActive ? this.resolution.frame(performance.now()) : this.resolution.ratio;
    this._setPixelRatio(ratio);
    if (ratio === full) return;
    this._stillTimer = setTimeout(() => {
      if (this._animationLoopActive || this.drawingSuspended || !this._lastWorld) return;
      this._drawingStill = true;
      try { this.update(this._lastWorld, 0); } finally { this._drawingStill = false; }
    }, 250);
  }

  setCanvasSize(width, height) {
    if (!Number.isFinite(width) || !Number.isFinite(height) || width <= 0 || height <= 0) return;
    this.renderer.setSize(width, height, false);
    this.cableLines.setResolution(width, height);
    this.extrusionPointCloud.setViewport(height, this.renderer.getPixelRatio());
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    if (width !== this._lastWidth || height !== this._lastHeight) this.resolution.reset();
    this._lastWidth = width;
    this._lastHeight = height;
    this.requestRender();
  }

  setDrawingSuspended(suspended) {
    this.drawingSuspended = Boolean(suspended);
    if (!this.drawingSuspended) this.requestRender();
  }

  setViewTransform({ scaleMultiplier, offsetX, offsetY, offsetZ } = {}) {
    if (typeof scaleMultiplier === 'number' && Number.isFinite(scaleMultiplier) && scaleMultiplier > 0) this.viewScaleMultiplier = scaleMultiplier;
    if (typeof offsetX === 'number' && Number.isFinite(offsetX)) this.viewOffsetX = offsetX;
    if (typeof offsetY === 'number' && Number.isFinite(offsetY)) this.viewOffsetY = offsetY;
    if (typeof offsetZ === 'number' && Number.isFinite(offsetZ)) this.viewOffsetZ = offsetZ;
    this._applyCameraFromViewTransform();
    this.requestRender();
  }

  setReferencePaths(segments, options = {}) {
    const before = [this.referencePaths, this.referenceColor, this.referenceVisible];
    this.referencePaths = Array.isArray(segments) ? segments : [];
    if (options && typeof options === 'object') {
      if (options.metadata !== undefined) this.referenceMetadata = options.metadata || null;
      if (typeof options.visible === 'boolean') this.referenceRequestedVisible = options.visible;
      if (typeof options.color === 'string' && options.color.length > 0) this.referenceColor = options.color;
    }
    this.referenceVisible = Boolean(this.referenceRequestedVisible) && this.referencePaths.length > 0;
    // Every camera change passes through here. Benchy's half a million
    // segments need new buffers only when the path itself changes.
    const after = [this.referencePaths, this.referenceColor, this.referenceVisible];
    this.referenceDirty ||= after.some((value, i) => value !== before[i]);
    this.requestRender();
  }

  setPositionTraceEnabled(enabled, options = {}) {
    this.positionTraceEnabled = Boolean(enabled);
    if (typeof options.color === 'string' && options.color.length > 0) this.positionTraceColor = options.color;
    if (Number.isFinite(options.radiusPx) && options.radiusPx > 0) this.positionTraceRadiusPx = options.radiusPx;
    this.positionTraceMaterial.color.set(this.positionTraceColor);
    if (!this.positionTraceEnabled && this.positionTracePointsObject.visible) {
      this._updatePointObject(this.positionTracePointsObject, [], DEFAULT_TRACE_Z);
    }
    this.requestRender();
  }

  setMeasureEnabled(enabled) {
    this.measureEnabled = Boolean(enabled);
    if (!this.measureEnabled) this.clearPositionTracePreview();
    this._syncPositionTraceMarkers();
    this.requestRender();
  }

  clearPositionTrace({ keepMarkers = false } = {}) {
    this.positionTracePoints = [];
    this.drawnPositionTraceCount = 0;
    this._updatePointObject(this.positionTracePointsObject, [], DEFAULT_TRACE_Z);
    if (!keepMarkers) this.clearPositionTraceMarkers();
    this.requestRender();
  }

  clearPositionTracePoints() { this.clearPositionTrace({ keepMarkers: true }); }

  setNavigationCursorVisible(visible) {
    this.navigationCursorVisible = Boolean(visible);
    if (this.navigationCursorObject) this.navigationCursorObject.visible = this.navigationCursorVisible;
    this.requestRender();
  }

  clearPositionTraceMarkers() {
    this.positionTraceMarkers = [];
    this._clearPositionTraceMarkerLabels();
    this.drawnPositionTraceMarkerCount = 0;
    this._updatePointObject(this.positionTraceMarkersObject, [], DEFAULT_MARKER_Z);
    this.requestRender();
  }

  clearMeasureMarkers() { this.clearPositionTraceMarkers(); }

  addPositionTraceMarker(simX, simY, label = '', simZ = DEFAULT_MARKER_Z) {
    if (!Number.isFinite(simX) || !Number.isFinite(simY)) return;
    this.positionTraceMarkers.push({ x: simX, y: simY, z: finiteOr(simZ, DEFAULT_MARKER_Z), label });
    this._syncPositionTraceMarkers();
    this.requestRender();
  }

  addMeasureMarker(simX, simY, label = '', simZ = DEFAULT_MARKER_Z) {
    this.addPositionTraceMarker(simX, simY, label, simZ);
  }

  setPositionTracePreview(point = null, label = '') {
    this.positionTracePreview = this.measureEnabled && point && Number.isFinite(point.x) && Number.isFinite(point.y)
      ? { x: point.x, y: point.y, z: finiteOr(point.z, DEFAULT_MARKER_Z), label }
      : null;
    this._syncPositionTracePreview();
    this.requestRender();
  }

  clearPositionTracePreview() { this.setPositionTracePreview(null); }

  setWorkshop(Workshop) {
    if (Boolean(Workshop) === Boolean(this.workshop)) return;
    this.workshop?.dispose();
    this.workshop = Workshop ? new Workshop(this) : null;
    this._applyColorTheme(this.colorThemeId);
  }

  clearExtrusions() {
    this.workshop?.deposits.clear();
    this.visibleExtrusions = null;
    this.extrusionPointCloud.clear();
    this.drawnExtrusionCount = 0;
    this.requestRender();
  }

  _clientToCanvasPixels(clientX, clientY) {
    const rect = this.canvas.getBoundingClientRect();
    if (!rect || rect.width <= 0 || rect.height <= 0) return null;
    const width = Math.max(1, this.canvas.width || this.canvas.clientWidth || 1);
    const height = Math.max(1, this.canvas.height || this.canvas.clientHeight || 1);
    return { x: (clientX - rect.left) * (width / rect.width), y: (clientY - rect.top) * (height / rect.height) };
  }

  getCameraPlaneNormal() {
    this.camera.getWorldDirection(this._rayPlaneNormal);
    return new Vector3(this._rayPlaneNormal.x, this._rayPlaneNormal.y, this._rayPlaneNormal.z);
  }

  projectClientToSim(clientX, clientY) {
    return this.projectClientToPlane(clientX, clientY, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
  }

  projectClientToPlane(clientX, clientY, planePoint, planeNormal = null) {
    const pixel = this._clientToCanvasPixels(clientX, clientY);
    return pixel ? this._projectCanvasToPlane(pixel.x, pixel.y, planePoint, planeNormal) : null;
  }

  resolvePositionTracePoint(world, clientX, clientY) {
    const pixel = this._clientToCanvasPixels(clientX, clientY);
    if (!pixel) return null;
    const ray = this._setRayFromCanvasPixel(pixel.x, pixel.y);
    const snapped = ray && world ? this._findPositionTraceSnap(world, ray) : null;
    if (snapped) return snapped;
    const point = this._projectCanvasToPlane(pixel.x, pixel.y, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 1 });
    if (!point || !Number.isFinite(point.x) || !Number.isFinite(point.y)) return null;
    return { point: { x: point.x, y: point.y, z: finiteOr(point.z, DEFAULT_MARKER_Z) }, snapped: false, entityId: null };
  }

  _projectCanvasToPlane(pixelX, pixelY, planePoint, planeNormal = null) {
    if (!planePoint || !this._setRayFromCanvasPixel(pixelX, pixelY)) return null;
    this._rayPlaneNormal.set(planeNormal?.x ?? 0.0, planeNormal?.y ?? 0.0, planeNormal?.z ?? 1.0);
    if (this._rayPlaneNormal.lengthSq() <= EPSILON) return null;
    this._rayPlaneNormal.normalize();
    this._rayPlanePoint.set(planePoint.x ?? 0.0, planePoint.y ?? 0.0, planePoint.z ?? 0.0);
    this._rayPlane.setFromNormalAndCoplanarPoint(this._rayPlaneNormal, this._rayPlanePoint);
    const hit = this._raycaster.ray.intersectPlane(this._rayPlane, this._rayHit);
    return hit ? new Vector3(hit.x, hit.y, hit.z) : null;
  }

  _setRayFromCanvasPixel(pixelX, pixelY) {
    if (!Number.isFinite(pixelX) || !Number.isFinite(pixelY)) return null;
    const width = Math.max(1, this.canvas.width || this.canvas.clientWidth || 1);
    const height = Math.max(1, this.canvas.height || this.canvas.clientHeight || 1);
    this._rayNdc.set((pixelX / width) * 2 - 1, -(pixelY / height) * 2 + 1);
    this._raycaster.setFromCamera(this._rayNdc, this.camera);
    return this._raycaster.ray;
  }

  _findPositionTraceSnap(world, ray) {
    if (!world || !ray || typeof world.query !== 'function') return null;
    const viewportHeight = Math.max(1, this.canvas.clientHeight || this.canvas.height || 1);
    let best = null;
    for (const entityId of world.query([PositionComponent])) {
      const pos = world.getComponent(entityId, PositionComponent)?.pos;
      if (!finiteVec3(pos)) continue;
      const radiusComp = world.getComponent(entityId, RadiusComponent);
      if (!radiusComp && !world.getComponent(entityId, RenderableComponent)) continue;
      const target = this._rayPlanePoint.set(pos.x, pos.y, pos.z);
      const depth = target.clone().sub(ray.origin).dot(ray.direction);
      if (!(depth > 0)) continue;
      const radius = Number.isFinite(radiusComp?.radius) ? Math.max(0.0, radiusComp.radius) : 0.0;
      const wupp = getWorldUnitsPerScreenPixel(this.camera, target, viewportHeight) ?? 0.0;
      const snapRadius = Math.max(radius, TRACE_ENTITY_SNAP_RADIUS_PX * wupp);
      if (!(snapRadius > 0.0)) continue;
      const distSq = ray.distanceSqToPoint(target);
      if (distSq <= snapRadius * snapRadius && (!best || depth < best.depth || (Math.abs(depth - best.depth) <= EPSILON && distSq < best.distSq))) {
        best = { entityId, pos, depth, distSq };
      }
    }
    return best ? { point: { x: best.pos.x, y: best.pos.y, z: best.pos.z }, snapped: true, entityId: best.entityId } : null;
  }

  _updatePointObject(object, points, defaultZ = 0.0) {
    if (!object) return;
    const safePoints = Array.isArray(points) ? points : [];
    const arr = new Float32Array(safePoints.length * 3);
    for (let i = 0; i < safePoints.length; i += 1) {
      arr[i * 3] = safePoints[i]?.x ?? 0.0;
      arr[i * 3 + 1] = safePoints[i]?.y ?? 0.0;
      arr[i * 3 + 2] = safePoints[i]?.z ?? defaultZ;
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(arr, 3));
    if (object.material) object.material.vertexColors = false;
    const previous = object.geometry;
    object.geometry = geometry;
    object.visible = safePoints.length > 0;
    previous?.dispose();
  }

  _syncReferencePaths() {
    if (!this.referenceDirty) return;
    this.referenceVisible = Boolean(this.referenceRequestedVisible) && this.referencePaths.length > 0;
    this.referenceMaterial.color.set(this.referenceColor);
    if (!this.referenceVisible) {
      this.referenceLines.visible = false;
      this.referenceDirty = false;
      return;
    }
    const coords = [];
    for (const seg of this.referencePaths) {
      if (!Array.isArray(seg?.start) || !Array.isArray(seg?.end)) continue;
      coords.push(
        finiteOr(seg.start[0], 0.0), finiteOr(seg.start[1], 0.0), finiteOr(seg.start[2], 0.0),
        finiteOr(seg.end[0], 0.0), finiteOr(seg.end[1], 0.0), finiteOr(seg.end[2], 0.0),
      );
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(coords), 3));
    const previous = this.referenceLines.geometry;
    this.referenceLines.geometry = geometry;
    this.referenceLines.visible = coords.length > 0;
    previous?.dispose();
    this.referenceDirty = false;
  }

  _syncExtrusions(world) {
    const extruderEntities = world.query([ExtruderComponent]);
    if (extruderEntities.length === 0) {
      if (this.drawnExtrusionCount !== 0 || this.extrusionPointCloud.totalPoints !== 0) this.clearExtrusions();
      return;
    }
    const extruderComp = world.getComponent(extruderEntities[0], ExtruderComponent);
    const extrusions = Array.isArray(extruderComp?.extrusions) ? extruderComp.extrusions : [];
    const visible = world.visibleExtrusions ?? extrusions.length;
    const deposits = this.workshop?.deposits;
    const bead = this.referenceMetadata?.bead ?? world.getResource('printContact')?.primarySurface;
    deposits?.setRibbon(this.getViewPlaneMetrics().worldUnitsPerPixel > (bead?.width || EXTRUSION_BEAD_WIDTH) / RIBBON_BELOW_PIXELS);
    if (extrusions.length === this.drawnExtrusionCount && this.visibleExtrusions === visible) return;
    this.visibleExtrusions = visible;

    if (this.drawnExtrusionCount > extrusions.length) {
      deposits?.clear();
      this.extrusionPointCloud.clear();
      this.drawnExtrusionCount = 0;
    }
    // A theme switch redraws old beads too. Their recorded colour belongs to
    // the previous theme, while the machine's current swatch follows the new one.
    const machineColors = world.getResource('machineColors');
    for (let i = this.drawnExtrusionCount; i < extrusions.length; ++i) {
      const ext = extrusions[i];
      const pt = getExtrusionPoint(ext, extruderComp);
      const color = ext?.qualityColor || (deposits && !(machineColors?.size > 1) ? WORKSHOP_PRINT_COLOR
        : machineColors?.get(ext?.machineId)?.extrusionColor || ext?.color || DEFAULT_CABLE_COLOR);
      if (deposits) {
        if (pt) deposits.append(pt, ext, color, bead);
        else deposits.ends.push(deposits.count);
      } else if (pt) this.extrusionPointCloud.appendPoint(pt.x, pt.y, pt.z, color);
    }
    if (deposits) deposits.showEvents(visible);
    else {
      this.extrusionPointCloud.flushUpdates();
      if (this.replayWorld || this.wasReplaying) this.extrusionPointCloud.showPrefix(visible);
    }
    this.wasReplaying = Boolean(this.replayWorld);
    this.drawnExtrusionCount = extrusions.length;
  }

  // Called without drawing while the tab is hidden, so the trace has no gaps.
  samplePositionTrace(world) {
    if (!this.positionTraceEnabled) return;
    let point;
    if (this.positionTraceEntity != null) {
      point = world.getComponent(this.positionTraceEntity, PositionComponent)?.pos;
    } else {
      const [entity] = world.query([ExtruderComponent]);
      const extruder = entity == null ? null : world.getComponent(entity, ExtruderComponent);
      point = extruder?.tipPos || extruder?.centerPos;
    }
    if (!point || !Number.isFinite(point.x) || !Number.isFinite(point.y)) return;
    const z = finiteOr(point.z, DEFAULT_TRACE_Z);
    const last = this.positionTracePoints.at(-1);
    if (!last || Math.abs(last.x - point.x) > 1e-9 || Math.abs(last.y - point.y) > 1e-9 || Math.abs((last.z ?? DEFAULT_TRACE_Z) - z) > 1e-9) {
      this.positionTracePoints.push({ x: point.x, y: point.y, z });
    }
  }

  _syncPositionTrace(world) {
    if (!this.positionTraceEnabled) {
      if (this.positionTracePointsObject.visible) this._updatePointObject(this.positionTracePointsObject, [], DEFAULT_TRACE_Z);
      return;
    }
    this.samplePositionTrace(world);
    if (this.positionTracePoints.length !== this.drawnPositionTraceCount || this.positionTracePointsObject.visible !== (this.positionTracePoints.length > 0)) {
      this.drawnPositionTraceCount = this.positionTracePoints.length;
      this.positionTraceMaterial.color.set(this.positionTraceColor);
      this._updatePointObject(this.positionTracePointsObject, this.positionTracePoints, DEFAULT_TRACE_Z);
    }
  }

  _syncPositionTraceMarkers() {
    if (!this.measureEnabled) {
      if (this.positionTraceMarkersObject.visible) this._updatePointObject(this.positionTraceMarkersObject, [], DEFAULT_MARKER_Z);
      setAllVisible(this.positionTraceMarkerLabels, false);
      return;
    }
    if (this.positionTraceMarkers.length !== this.drawnPositionTraceMarkerCount || this.positionTraceMarkersObject.visible !== (this.positionTraceMarkers.length > 0)) {
      this.drawnPositionTraceMarkerCount = this.positionTraceMarkers.length;
      this._updatePointObject(this.positionTraceMarkersObject, this.positionTraceMarkers, DEFAULT_MARKER_Z);
    }
    const viewportHeight = Math.max(1, this.canvas?.clientHeight || this.canvas?.height || 1);
    for (let i = 0; i < this.positionTraceMarkers.length; i += 1) {
      const marker = this.positionTraceMarkers[i];
      const label = marker?.label || '';
      let sign = this.positionTraceMarkerLabels[i];
      if (!sign) {
        sign = createPillSprite('trace', label, { renderOrder: 936 });
        this.positionTraceMarkerLabels[i] = sign;
        this.scene.add(sign);
      }
      updatePillSprite(sign, label, 'trace');
      this._positionTraceLabelAt(sign, marker, viewportHeight);
      sign.visible = Boolean(label);
    }
    for (let i = this.positionTraceMarkers.length; i < this.positionTraceMarkerLabels.length; i += 1) {
      const sign = this.positionTraceMarkerLabels[i];
      if (sign) { this.scene.remove(sign); disposeObject(sign); }
    }
    this.positionTraceMarkerLabels.length = this.positionTraceMarkers.length;
  }

  _syncPositionTracePreview() {
    if (!this.positionTracePreview) {
      if (this.positionTracePreviewObject.visible) this._updatePointObject(this.positionTracePreviewObject, [], DEFAULT_MARKER_Z);
      if (this.positionTracePreviewLabel) this.positionTracePreviewLabel.visible = false;
      return;
    }
    this._updatePointObject(this.positionTracePreviewObject, [this.positionTracePreview], DEFAULT_MARKER_Z);
    const label = this.positionTracePreview.label || '';
    if (!this.positionTracePreviewLabel) {
      this.positionTracePreviewLabel = createPillSprite('preview', label, { renderOrder: 936, opacity: 0.82 });
      this.scene.add(this.positionTracePreviewLabel);
    }
    updatePillSprite(this.positionTracePreviewLabel, label, 'preview');
    this._positionTraceLabelAt(this.positionTracePreviewLabel, this.positionTracePreview, Math.max(1, this.canvas?.clientHeight || this.canvas?.height || 1));
    this.positionTracePreviewLabel.visible = Boolean(label);
  }

  _positionTraceLabelAt(sign, marker, viewportHeight) {
    if (!sign || !marker) return;
    const worldPos = this._rayPlanePoint.set(marker.x, marker.y, finiteOr(marker.z, DEFAULT_MARKER_Z));
    const wupp = getWorldUnitsPerScreenPixel(this.camera, worldPos, viewportHeight) ?? (1.0 / Math.max(1, viewportHeight));
    const right = this._traceLabelRight.set(1, 0, 0).applyQuaternion(this.camera.quaternion).normalize();
    const up = this._traceLabelUp.set(0, 1, 0).applyQuaternion(this.camera.quaternion).normalize();
    sign.position.copy(worldPos)
      .addScaledVector(right, (TRACE_LABEL_WIDTH_PX * 0.5 + TRACE_LABEL_OFFSET_PX) * wupp)
      .addScaledVector(up, TRACE_LABEL_HEIGHT_PX * 0.15 * wupp);
    sign.scale.set(TRACE_LABEL_WIDTH_PX * wupp, TRACE_LABEL_HEIGHT_PX * wupp, 1.0);
  }

  _clearPositionTraceMarkerLabels() {
    for (const sign of this.positionTraceMarkerLabels) {
      if (sign) { this.scene.remove(sign); disposeObject(sign); }
    }
    this.positionTraceMarkerLabels = [];
  }

  _syncExtruder(world) {
    const [entity] = world.query([ExtruderComponent]);
    if (entity == null) return;
    const ext = world.getComponent(entity, ExtruderComponent);
    const start = ext?.coldEndPos || ext?.centerPos;
    const end = ext?.tipPos || ext?.centerPos;
    if (!start || !end) return;
    const p = this._lineScratch;
    p[0] = start.x; p[1] = start.y; p[2] = start.z || 0.0;
    p[3] = end.x; p[4] = end.y; p[5] = end.z || 0.0;
    this.cableLines.addPolyline(p, 2, DEFAULT_EXTRUDER_COLOR);
  }

  _applyColorTheme(themeId) {
    this.colorThemeId = themeId;
    const theme = resolveColorTheme(themeId);
    this.colorTheme = theme;
    this.stage.setColors(this.workshop?.backdrop ?? theme.backdrop, theme.floor, theme.eyelet, theme.axesOpacity);
    const axisColors = this.axes.geometry.attributes.color;
    const color = new THREE.Color();
    theme.axes.forEach((hex, axis) => {
      color.set(hex);
      axisColors.setXYZ(axis * 2, color.r, color.g, color.b);
      axisColors.setXYZ(axis * 2 + 1, color.r, color.g, color.b);
    });
    axisColors.needsUpdate = true;
    this.axes.material.opacity = theme.axesOpacity;
    this.machineDetails.setTheme(this.workshop
      ? { frame: '#c4c6c6', frameTint: .05, eyelet: '#dcdbd6' } : theme);
    const contrast = themeId === 'contrast';
    this.orientedSphereMaterial.roughness = contrast ? 0.85 : 0.3;
    this.orientedSphereMaterial.metalness = contrast ? 0 : 0.65;
    this.extrusionPointCloud.setShading(theme.printShading);
    this.clearExtrusions();
    this.requestRender();
  }

  measureRenderBlock(world, name, fn) {
    const perf = world?.getResource?.('performanceMonitor');
    return perf?.enabled && typeof perf.measureBlock === 'function' ? perf.measureBlock(`RenderSystem3D.${name}`, fn) : fn();
  }

  update(world, dt = 0) {
    const perf = world?.getResource?.('performanceMonitor');
    if (!perf?.enabled) return this._updateImpl(world, dt);
    const t0 = performance.now();
    try { return this._updateImpl(world, dt); }
    finally { perf.measureSample?.('RenderSystem3D.update.inner', performance.now() - t0); }
  }

  _updateImpl(world, dt) {
    if (world) {
      this._lastWorld = world;
      const themeId = world.getResource?.('colorTheme') ?? DEFAULT_COLOR_THEME;
      if (themeId !== this.colorThemeId) this._applyColorTheme(themeId);
    }
    if (this.drawingSuspended || (!this.renderOnSimulationStep && Number.isFinite(dt) && dt > 0)) return;

    world = this.replayWorld ?? world;
    this.followPart?.(world);
    this.cameraMove?.();
    this.measureRenderBlock(world, '_syncStage', () => this._syncStage(world));
    this.measureRenderBlock(world, '_syncMachineDetails', () => this.machineDetails.update(world));
    this.measureRenderBlock(world, '_syncCircles', () => this._syncCircles(world));
    this.workshop?.update(world);
    if (!this.workshop) {
      this.cableLines.begin();
      this.measureRenderBlock(world, '_syncExtruder', () => this._syncExtruder(world));
    }
    this.measureRenderBlock(world, '_syncCable', () => this._syncCable(world));
    if (this.workshop) { this.workshop.lines.flush(); this.workshop.turns.end(); }
    else this.cableLines.end();
    this.measureRenderBlock(world, '_syncReferencePaths', () => this._syncReferencePaths());
    this.measureRenderBlock(world, '_syncExtrusions', () => this._syncExtrusions(world));
    if (!this.replayWorld) this.measureRenderBlock(world, '_syncPositionTrace', () => this._syncPositionTrace(world));
    this.measureRenderBlock(world, '_syncPositionTraceMarkers', () => this._syncPositionTraceMarkers());
    this.measureRenderBlock(world, '_syncPositionTracePreview', () => this._syncPositionTracePreview());
    this.measureRenderBlock(world, 'the_rest', () => {
      this.camera.position.copy(this._fixedCameraPosition);
      this.camera.quaternion.copy(this._fixedCameraQuaternion);
      this.camera.updateMatrixWorld();
    });
    this._governResolution();
    this.measureRenderBlock(world, 'this.renderer.render', () => this.renderer.render(this.scene, this.camera));
    this.onFrame?.();
    if (this.cameraMove) this.requestRender();
  }

  resetVisuals() {
    this.machineDetails.reset();
    for (const mesh of this.circleMeshes.values()) this.root.remove(mesh);
    this.circleMeshes.clear();
    this._clearPool(this.knotMarkers, false);
    this._clearPool(this.forceSigns, true);
    this._clearPool(this.forceSignConnectors, true);
    this.clearExtrusions();
    this.clearPositionTrace({ keepMarkers: true });
    this.positionTraceEntity = null;
    this.referencePaths = [];
    this.referenceVisible = false;
    this.referenceRequestedVisible = false;
    this.referenceDirty = true;
    this._syncReferencePaths();
  }

  dispose() {
    clearTimeout(this._stillTimer);
    this.clearAnimationLoop();
    this.resetVisuals();
    for (const cache of [this.sphereMaterialCache, this.orientedSphereGeometryCache, this.orientedCylinderGeometryCache]) {
      for (const item of cache.values()) item.dispose();
      cache.clear();
    }
    this.orientedSphereMaterial.dispose();
    this.knotMarkerMaterial.dispose();
    this.sharedSphereGeometry.dispose();
    this.sharedCylinderGeometry.dispose();
    this.workshop?.dispose();
    this.stage.dispose();
    this.cableLines.dispose();
    this.machineDetails.dispose();
    this.extrusionPointCloud.dispose();
    if (this._onWindowResize && typeof window !== 'undefined') window.removeEventListener('resize', this._onWindowResize);
    this.renderer.dispose();
    for (const overlay of this._ownedOverlays) {
      this.scene.remove(overlay);
      disposeObject(overlay);
    }
    this._clearPositionTraceMarkerLabels();
    if (this.positionTracePreviewLabel) {
      this.scene.remove(this.positionTracePreviewLabel);
      disposeObject(this.positionTracePreviewLabel);
      this.positionTracePreviewLabel = null;
    }
  }

  _resizeToDisplaySize() {
    const rect = this.canvas.getBoundingClientRect();
    const width = Math.max(1, Math.round(rect.width || this.canvas.clientWidth || this.canvas.width || 1));
    const height = Math.max(1, Math.round(rect.height || this.canvas.clientHeight || this.canvas.height || 1));
    if (width !== this._lastWidth || height !== this._lastHeight) this.setCanvasSize(width, height);
  }

  _syncStage(world) {
    const moving = this._stageMovingMembers;
    moving.clear();
    for (const groupId of world.query([RigidBodyComponent])) {
      for (const memberId of world.getComponent(groupId, RigidBodyComponent)?.members ?? []) moving.add(memberId);
    }
    let lowestZ = PRINT_SURFACE_Z;
    let maxAbs = MACHINE_MIN_HALF_EXTENT;
    for (const entityId of world.query([PositionComponent, RadiusComponent])) {
      const pos = world.getComponent(entityId, PositionComponent)?.pos;
      if (!pos) continue;
      const radius = world.getComponent(entityId, RadiusComponent)?.radius;
      const pad = Number.isFinite(radius) && radius > 0 ? radius : 0.0;
      maxAbs = Math.max(maxAbs, Math.abs(pos.x) + pad, Math.abs(pos.y) + pad);
      if (!moving.has(entityId)) lowestZ = Math.min(lowestZ, (pos.z || 0.0) - pad);
    }
    this.stage.setLayout({ reach: maxAbs + MACHINE_EXTENT_MARGIN, floorZ: lowestZ - STAGE_FLOOR_CLEARANCE });
    if (this.workshop) return;
    if (!linesTouch(world)) {
      this.stage.setBed(null);
      return;
    }
    // Lines that bend over the bed's edge in thin air would only confuse.
    const bounds = this.referenceMetadata?.bounds;
    this.stage.setBed(bedSize(bounds));
    this.surfaces.update(this.stage.floor.position.z, bounds, LINE_RADIUS, printRelief(world).after(world.visibleExtrusions ?? Infinity));
  }

  _syncCircles(world) {
    this._activeCircleIds.clear();
    for (const entityId of world.query([PositionComponent, RadiusComponent, RenderableComponent])) {
      const renderComp = world.getComponent(entityId, RenderableComponent);
      if (!renderComp || (renderComp.shape !== 'circle' && renderComp.shape !== 'cylinder') || this.machineDetails.handles(entityId)) continue;
      this._activeCircleIds.add(entityId);

      const pos = world.getComponent(entityId, PositionComponent)?.pos;
      const radius = world.getComponent(entityId, RadiusComponent)?.radius;
      if (!pos || !Number.isFinite(radius) || radius <= 0) continue;

      const spoolState = world.getComponent(entityId, SpoolStateComponent);
      const q = world.getComponent(entityId, OrientationComponent)?.quaternion;
      const isCylinder = renderComp.shape === 'cylinder';
      const detailed = isCylinder && this.workshop;
      const geometry = detailed ? detailed.wheel : isCylinder
        ? this._getCachedDualGeometry(this.orientedCylinderGeometryCache, this.sharedCylinderGeometry, this.colorTheme.rotor ?? renderComp.color, this.colorTheme.rotorBack)
        : q
          ? this._getCachedDualGeometry(this.orientedSphereGeometryCache, this.sharedSphereGeometry, renderComp.color, ORIENTATION_BACK_COLOR)
          : this.sharedSphereGeometry;
      const material = detailed ? detailed.metal : (isCylinder || q) ? this.orientedSphereMaterial : this._getSphereMaterial(renderComp.color);

      let mesh = this.circleMeshes.get(entityId);
      if (!mesh) {
        mesh = new THREE.Mesh(geometry, material);
        this.circleMeshes.set(entityId, mesh);
        this.root.add(mesh);
      } else {
        if (mesh.geometry !== geometry) mesh.geometry = geometry;
        if (mesh.material !== material) mesh.material = material;
      }

      mesh.castShadow = Boolean(this.workshop);
      mesh.position.set(pos.x, pos.y, pos.z);
      const height = Number.isFinite(renderComp.height) && renderComp.height > 0 ? renderComp.height : radius;
      mesh.scale.set(radius, isCylinder ? height : radius, radius);

      const swivelNormal = world.getComponent(entityId, SwivelPulleyComponent)
        ? world.getComponent(entityId, CableLinkComponent)?.cablePlaneNormal : null;
      if (swivelNormal) {
        mesh.quaternion.setFromUnitVectors(CYLINDER_LOCAL_UP, new THREE.Vector3(swivelNormal.x, swivelNormal.y, swivelNormal.z).normalize());
      } else if (isCylinder) {
        const axisLocal = getSpoolLocalAxis(spoolState);
        const align = new THREE.Quaternion().setFromUnitVectors(CYLINDER_LOCAL_UP, new THREE.Vector3(axisLocal.x, axisLocal.y, axisLocal.z).normalize());
        if (q) mesh.quaternion.set(q.x, q.y, q.z, q.w).multiply(align);
        else mesh.quaternion.copy(align);
      } else if (q) {
        mesh.quaternion.set(q.x, q.y, q.z, q.w);
      } else {
        mesh.quaternion.identity();
      }
    }

    for (const [entityId, mesh] of this.circleMeshes.entries()) {
      if (!this._activeCircleIds.has(entityId)) {
        this.root.remove(mesh);
        this.circleMeshes.delete(entityId);
      }
    }
  }

  // The free span of a line as it is drawn: straight when taut, sagging when
  // slack. Realistic also rests it on the print, the bed and the floor, and
  // Simple does when the solver lets lines touch things.
  // Writes xyz triples and returns the number of points, at most MAX_DRAPE_POINTS.
  writeSpan(world, jointId, positions) {
    const joint = world.getComponent(jointId, CableJointComponent);
    const bends = drawnBends(world, this.workshop)?.get(jointId);
    if (this.workshop) return this.workshop.writeSpan(joint, bends, positions);
    const a = joint.attachmentPointA_world, b = joint.attachmentPointB_world;
    if (linesTouch(world)) {
      const around = this.surfaces.around(joint, this._stageMovingMembers, this.surfaces.touch, bends);
      return writeDrapedCable(positions, this._spanLengths, a, b, joint.restLength, around);
    }
    const segments = a.distanceTo(b) > joint.restLength + 1e-6 ? 1 : JOINT_LINE_SEGMENTS;
    writeSlackCablePositions(positions, a, b, joint.restLength, getUpDirection(world), segments);
    return segments + 1;
  }

  _syncCable(world) {
    const pathEntities = world.query([CablePathComponent]);
    if (pathEntities.length === 0) {
      setAllVisible(this.knotMarkers, false);
      setAllVisible(this.forceSigns, false);
      setAllVisible(this.forceSignConnectors, false);
      return;
    }

    const layering = layeringEnabled(world) && world.getResource('layeringRenderWraps') !== false;
    const showForceSigns = world.getResource('showConstraintForces') !== false;
    const highlightSlack = world.getResource('highlightSlackLines') === true;
    const theme = this.colorTheme;
    const lines = this.workshop?.lines ?? this.cableLines;
    const lineColor = (entityId, pathId) => pathId === this.highlightedPath ? HIGHLIGHT_COLOR : this.workshop ? WORKSHOP_LINE_COLOR : theme.line ?? world.getComponent(entityId, RenderableComponent)?.color ?? DEFAULT_CABLE_COLOR;
    const upDirection = getUpDirection(world);
    const bends = drawnBends(world, this.workshop), solverBends = world.getResource('cableSolverBackend')?.lineContacts?.();

    const jointSpecs = [], arcSpecs = [], knotSpecs = [], forceSignSpecs = [];

    for (const pathId of pathEntities) {
      const path = world.getComponent(pathId, CablePathComponent);
      if (!path || !Array.isArray(path.jointEntities) || path.jointEntities.length === 0) continue;

      const radiusOnLine = path.cableHalfWidth;
      let material = path.stored?.[0] || 0;
      const guideStarts = this.workshop ? [] : null;
      for (let index = 0; index < path.jointEntities.length; ++index) {
        const jointId = path.jointEntities[index];
        const joint = world.getComponent(jointId, CableJointComponent);
        if (!joint) continue;
        const taut = spanLength(joint, solverBends?.get(jointId)) > joint.restLength + 1e-6;
        const spec = { joint, jointId, straight: path.touchesNothing, color: taut || !highlightSlack ? lineColor(jointId, pathId) : theme.slack, taut };
        jointSpecs.push(spec);
        if (guideStarts) {
          spec.radiusOnLine = radiusOnLine;
          spec.stiffness = path.stiffnessPerUnitLength;
          spec.start = material;
          material += joint.restLength;
          spec.end = material;
          guideStarts[index + 1] = material;
          material += path.stored[index + 1] || 0;
        }
        if (showForceSigns) {
          forceSignSpecs.push({ joint, text: formatConstraintForce(totalConstraintForceMagnitude(joint)), upDirection });
        }
      }

      for (let i = 1; i < path.linkTypes.length - 1; i += 1) {
        if ((path.linkTypes[i] !== 'rolling' && path.linkTypes[i] !== 'hybrid') || i >= path.jointEntities.length) continue;
        const prevJoint = world.getComponent(path.jointEntities[i - 1], CableJointComponent);
        const nextJoint = world.getComponent(path.jointEntities[i], CableJointComponent);
        if (!prevJoint || !nextJoint) continue;
        const rollerId = prevJoint.entityB;
        const center = world.getComponent(rollerId, PositionComponent)?.pos;
        const bodyRadius = world.getComponent(rollerId, RadiusComponent)?.radius;
        const radius = Number.isFinite(bodyRadius) ? bodyRadius + (layering ? Math.max(0.0, path.cableHalfWidth ?? 0.0) : 0.0) : bodyRadius;
        if (!center || !Number.isFinite(radius) || radius <= EPSILON) continue;
        const basis = buildPlaneBasis(getRenderPlaneNormal(world, rollerId, this.defaultPlaneNormal));
        const tautBoth = [[prevJoint, i - 1], [nextJoint, i]]
          .every(([joint, k]) => spanLength(joint, solverBends?.get(path.jointEntities[k])) > joint.restLength + 1e-6);
        arcSpecs.push({
          center, radius, basis, radiusOnLine, start: guideStarts?.[i], end: guideStarts ? guideStarts[i] + path.stored[i] : 0,
          startAngle: angleOnPlane(prevJoint.attachmentPointB_world, center, basis),
          endAngle: angleOnPlane(nextJoint.attachmentPointA_world, center, basis),
          cw: Boolean(path.cw[i]),
          color: tautBoth || !highlightSlack ? lineColor(path.jointEntities[i], pathId) : theme.slack,
        });
      }

      const nLinks = path.linkTypes.length;
      const endpoints = nLinks > 1 ? [0, nLinks - 1] : [0];
      for (const endIdx of endpoints) {
        if (path.linkTypes[endIdx] === 'hybrid') {
          const isStart = endIdx === 0;
          const jointId = path.jointEntities[isStart ? 0 : nLinks - 2];
          const joint = world.getComponent(jointId, CableJointComponent);
          if (joint) {
            const rollerId = isStart ? joint.entityA : joint.entityB;
            const center = world.getComponent(rollerId, PositionComponent)?.pos;
            const bodyRadius = world.getComponent(rollerId, RadiusComponent)?.radius;
            if (center && Number.isFinite(bodyRadius) && bodyRadius > EPSILON) {
              const normal = getRenderPlaneNormal(world, rollerId, this.defaultPlaneNormal);
              const basis = buildPlaneBasis(normal);
              const first = arcSpecs.length;
              appendStoredWrapArcSpecs(world, arcSpecs, path, endIdx, center, bodyRadius, isStart ? joint.attachmentPointA_world : joint.attachmentPointB_world, basis, lineColor(jointId, pathId), layering, this.workshop?.turns, normal);
              if (this.workshop) {
                for (let j = first; j < arcSpecs.length; ++j) {
                  const arc = arcSpecs[j];
                  arc.radiusOnLine = radiusOnLine;
                  // Wound turns have geometry but no per-turn material coordinates.
                  arc.start = arc.end = .08;
                }
              }
            }
          }
        }
        const knotSpec = this._buildKnotMarkerSpec(world, path, endIdx);
        if (knotSpec) knotSpecs.push(knotSpec);
      }
    }

    this._ensurePool(this.knotMarkers, knotSpecs.length, () => {
      const marker = new THREE.Mesh(this.sharedSphereGeometry, this.knotMarkerMaterial);
      marker.frustumCulled = false;
      return marker;
    });
    this._ensurePool(this.forceSigns, forceSignSpecs.length, () => {
      const sign = createPillSprite('force', '0.00 N', { renderOrder: 950, sizeAttenuation: false, fallbackColor: 0xffd34d });
      sign.scale.set(FORCE_SIGN_WIDTH, FORCE_SIGN_HEIGHT, 1.0);
      return sign;
    });
    this._ensurePool(this.forceSignConnectors, forceSignSpecs.length, () => this._createForceSignConnector());

    const viewportHeight = this._viewportHeight();
    spreadForceSignSpecs(forceSignSpecs, this.camera, viewportHeight);

    const positions = this._lineScratch, spanPoints = this._spanPoints;
    const time = world.getResource('researchClock')?.time ?? 0;
    for (const spec of jointSpecs) {
      if (spec.straight) {
        const { attachmentPointA_world: a, attachmentPointB_world: b } = spec.joint;
        positions.set([a.x, a.y, a.z, b.x, b.y, b.z]);
        lines.addPolyline(positions, 2, spec.color, spec.radiusOnLine, spec.start, spec.end);
        continue;
      }
      if (this.workshop) {
        this.workshop.moveSpan(spec.joint, spec.start, time, spec.stiffness, totalConstraintForceMagnitude(spec.joint), bends?.get(spec.jointId));
      }
      const count = this.writeSpan(world, spec.jointId, spanPoints);
      lines.addPolyline(spanPoints, count, spec.color, spec.radiusOnLine, spec.start, spec.end, this.workshop?.spanLengths);
    }
    for (const spec of arcSpecs) {
      const count = writeArcPositions(positions, spec.center, spec.radius, spec.basis, spec.startAngle, spec.endAngle, spec.cw);
      lines.addPolyline(positions, count, spec.color, spec.radiusOnLine, spec.start, spec.end);
    }
    // A knot is a lump in the line. Simple marks it in red instead.
    this.knotMarkerMaterial.color.set(this.workshop ? WORKSHOP_LINE_COLOR : KNOT_MARKER_COLOR).multiplyScalar(this.workshop ? .7 : 1);
    for (let i = 0; i < this.knotMarkers.length; i += 1) {
      const marker = this.knotMarkers[i], spec = knotSpecs[i];
      marker.visible = Boolean(spec);
      if (spec) { marker.position.set(spec.position.x, spec.position.y, spec.position.z); marker.scale.setScalar(spec.radius); }
    }

    const signScale = getForceSignScreenScale(this.camera, viewportHeight);
    for (let i = 0; i < this.forceSigns.length; i += 1) {
      const sign = this.forceSigns[i], conn = this.forceSignConnectors[i], spec = forceSignSpecs[i];
      const show = Boolean(spec?.position && spec?.jointPosition);
      sign.visible = show;
      if (conn) conn.visible = show;
      if (!show) continue;
      updatePillSprite(sign, spec.text, 'force');
      sign.position.copy(spec.position);
      sign.scale.set(signScale.width, signScale.height, 1.0);
      if (conn) {
        const p = conn.geometry.attributes.position.array;
        p[0] = spec.jointPosition.x; p[1] = spec.jointPosition.y; p[2] = spec.jointPosition.z;
        p[3] = spec.position.x; p[4] = spec.position.y; p[5] = spec.position.z;
        conn.geometry.attributes.position.needsUpdate = true;
      }
    }
  }

  _buildKnotMarkerSpec(world, path, endpointIndex) {
    const linkType = path.linkTypes[endpointIndex];
    if (linkType !== 'hybrid' && linkType !== 'hybrid-attachment') return null;
    const isStart = endpointIndex === 0;
    const joint = world.getComponent(path.jointEntities[isStart ? 0 : path.jointEntities.length - 1], CableJointComponent);
    if (!joint) return null;
    const entityId = isStart ? joint.entityA : joint.entityB;
    const attachmentPoint = isStart ? joint.attachmentPointA_world : joint.attachmentPointB_world;
    if (!attachmentPoint) return null;
    if (linkType === 'hybrid-attachment') return { position: attachmentPoint.clone(), radius: KNOT_MARKER_RADIUS };

    const center = world.getComponent(entityId, PositionComponent)?.pos;
    const baseRadius = world.getComponent(entityId, RadiusComponent)?.radius;
    if (!center || !Number.isFinite(baseRadius) || !(baseRadius > EPSILON)) return null;

    const basis = buildPlaneBasis(getRenderPlaneNormal(world, entityId, this.defaultPlaneNormal));
    const layering = layeringEnabled(world);
    const halfWidth = layering ? Math.max(0.0, path.cableHalfWidth ?? 0.0) : 0.0;
    const stored = Math.max(0.0, cableGeometricStoredLength(world, path, endpointIndex));
    const baseRenderRadius = baseRadius + halfWidth;
    const deltaAngle = storedToRadiusAndTheta(stored, baseRadius, halfWidth, 0.0).phi;
    const worldAngle = angleOnPlane(attachmentPoint, center, basis) + (path.cw?.[endpointIndex] ? -deltaAngle : deltaAngle);
    const cos = Math.cos(worldAngle), sin = Math.sin(worldAngle);
    return {
      position: new Vector3(
        center.x + basis.u.x * baseRenderRadius * cos + basis.v.x * baseRenderRadius * sin,
        center.y + basis.u.y * baseRenderRadius * cos + basis.v.y * baseRenderRadius * sin,
        center.z + basis.u.z * baseRenderRadius * cos + basis.v.z * baseRenderRadius * sin,
      ),
      radius: KNOT_MARKER_RADIUS,
    };
  }

  _createForceSignConnector() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
    const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({
      color: FORCE_SIGN_CONNECTOR_COLOR, transparent: true, opacity: 0.72, depthTest: false, depthWrite: false, toneMapped: false,
    }));
    line.renderOrder = 949;
    line.frustumCulled = false;
    line.userData.ownsGeometry = true;
    line.userData.ownsMaterial = true;
    return line;
  }

  _getCachedDualGeometry(cache, baseGeometry, primaryColor, backColor) {
    const primary = typeof primaryColor === 'string' && primaryColor.length > 0 ? primaryColor : '#a0a0a0';
    const key = `${primary}|${backColor}`;
    let geometry = cache.get(key);
    if (!geometry) {
      geometry = createDualColorGeometry(baseGeometry, primary, backColor);
      cache.set(key, geometry);
    }
    return geometry;
  }

  _getSphereMaterial(color) {
    const key = typeof color === 'string' && color.length > 0 ? color : '#a0a0a0';
    let material = this.sphereMaterialCache.get(key);
    if (!material) {
      material = new THREE.MeshStandardMaterial({ color: key, roughness: 0.42, metalness: 0.1 });
      this.sphereMaterialCache.set(key, material);
    }
    return material;
  }

  _getViewTarget() {
    return this._baseViewTarget.clone().add(new THREE.Vector3(finiteOr(this.viewOffsetX, 0.0), finiteOr(this.viewOffsetY, 0.0), finiteOr(this.viewOffsetZ, 0.0)));
  }

  getViewPlaneMetrics(scaleMultiplier = this.viewScaleMultiplier) {
    const height = Math.max(1, this.canvas.height || this.canvas.clientHeight || 1);
    const distance = this._baseCameraDistance / scaleMultiplier;
    const worldUnitsPerPixel = (2 * distance * Math.tan(THREE.MathUtils.degToRad(this.camera.fov) * 0.5)) / height;
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion).normalize();
    const up = new THREE.Vector3(0, 1, 0).applyQuaternion(this.camera.quaternion).normalize();
    const target = this._getViewTarget();
    return {
      target: new Vector3(target.x, target.y, target.z),
      right: new Vector3(right.x, right.y, right.z),
      up: new Vector3(up.x, up.y, up.z),
      worldUnitsPerPixel,
    };
  }

  _applyCameraFromViewTransform() {
    const target = this._getViewTarget();
    const distance = this._baseCameraDistance / this.viewScaleMultiplier;
    const radialXY = Math.sin(this.orbitPolar) * distance;
    this.camera.near = Math.max(CAMERA_MIN_NEAR, distance * CAMERA_NEAR_PER_DISTANCE);
    this.camera.updateProjectionMatrix();
    this.camera.up.set(0, 0, 1);
    this.camera.position.copy(target).add(new THREE.Vector3(
      Math.cos(this.orbitAzimuth) * radialXY,
      Math.sin(this.orbitAzimuth) * radialXY,
      Math.cos(this.orbitPolar) * distance,
    ));
    this.camera.lookAt(target);
    this.camera.updateMatrixWorld();

    if (this.navigationCursorObject) {
      const size = Math.max(DEFAULT_NAV_CURSOR_MIN_SIZE, this.getViewPlaneMetrics().worldUnitsPerPixel * DEFAULT_NAV_CURSOR_PIXEL_SIZE);
      this.navigationCursorObject.position.copy(target);
      this.navigationCursorObject.scale.setScalar(size);
      this.navigationCursorObject.visible = this.navigationCursorVisible;
    }
    this._fixedCameraPosition = this.camera.position.clone();
    this._fixedCameraQuaternion = this.camera.quaternion.clone();
  }

  rotateOrbitByPixels(deltaX, deltaY) {
    if (!Number.isFinite(deltaX) || !Number.isFinite(deltaY)) return;
    this.onUserOrbit?.();
    const width = Math.max(1, this.canvas.clientWidth || this.canvas.width || 1);
    const height = Math.max(1, this.canvas.clientHeight || this.canvas.height || 1);
    this.orbitAzimuth -= (deltaX / width) * Math.PI * this.orbitRotateSpeed;
    this.orbitPolar = THREE.MathUtils.clamp(
      this.orbitPolar + (-deltaY / height) * Math.PI * this.orbitRotateSpeed,
      this.orbitMinPolarAngle,
      this.orbitMaxPolarAngle,
    );
    this._applyCameraFromViewTransform();
    this.requestRender();
  }
}

// Joint to the points where its span is drawn bent over something. Realistic
// keeps lines out of things always, and Simple when the solver does.
function drawnBends(world, realistic) {
  const backend = world.getResource('cableSolverBackend');
  return realistic || linesTouch(world) ? backend?.lineBends?.() : backend?.lineContacts?.();
}

function getExtrusionPoint(extrusion, extruderComp = null) {
  if (!extrusion) return null;
  const tip = extrusion.machineId
    ? extruderComp?.machineTips?.[extrusion.machineId] || extruderComp?.machineCenters?.[extrusion.machineId]
    : extruderComp?.tipPos || extruderComp?.centerPos;
  if (extrusion.landedPos) {
    const [x, y, z] = extrusion.landedPos;
    return { x, y, z };
  }
  if (Array.isArray(extrusion.pos) && extrusion.pos.length >= 2) {
    return {
      x: finiteOr(extrusion.pos[0], finiteOr(tip?.x, 0.0)),
      y: finiteOr(extrusion.pos[1], finiteOr(tip?.y, 0.0)),
      z: finiteOr(extrusion.pos[2], finiteOr(tip?.z, DEFAULT_TRACE_Z)),
    };
  }
  if (finiteVec3(extrusion)) return extrusion;
  const point = extrusion.position || extrusion.point || extrusion.tipPos;
  if (finiteVec3(point)) return point;
  return tip && Number.isFinite(tip.x) && Number.isFinite(tip.y)
    ? { x: finiteOr(tip.x, 0.0), y: finiteOr(tip.y, 0.0), z: finiteOr(tip.z, DEFAULT_TRACE_Z) }
    : null;
}

const BEAD_VERTEX_SHADER = `
uniform float uBeadWidth;
uniform float uMinPixelSize;
uniform float uViewportHeight;
varying vec3 vColor;
void main() {
  vColor = color;
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPosition;
  float pixelsPerUnit = projectionMatrix[1][1] * 0.5 * uViewportHeight / max(-mvPosition.z, 1e-6);
  gl_PointSize = max(uMinPixelSize, uBeadWidth * pixelsPerUnit);
}`;

const BEAD_FRAGMENT_SHADER = `
uniform float uShading;
varying vec3 vColor;
void main() {
  vec2 p = gl_PointCoord * 2.0 - 1.0;
  float r = length(p);
  float coverage = 1.0 - smoothstep(1.0 - min(fwidth(r), 0.5), 1.0, r);
  if (coverage <= 0.0) discard;
  vec3 normal = vec3(p.x, -p.y, sqrt(max(0.0, 1.0 - r * r)));
  float diffuse = max(dot(normal, normalize(vec3(-0.35, 0.55, 0.75))), 0.0);
  gl_FragColor = vec4(vColor * mix(1.0, 0.42 + 0.68 * diffuse, uShading), coverage);
  #include <colorspace_fragment>
}`;

class AppendOnlyPointCloud {
  constructor(scene, { chunkSize, color, beadWidth, minPixelSize, zOffset }) {
    this.scene = scene;
    this.chunkSize = chunkSize;
    this.color = color;
    this.zOffset = zOffset;
    this._minPixelSize = minPixelSize;
    this.material = new THREE.ShaderMaterial({
      uniforms: {
        uBeadWidth: { value: beadWidth },
        uMinPixelSize: { value: minPixelSize },
        uViewportHeight: { value: 1 },
        uShading: { value: 1 },
      },
      vertexShader: BEAD_VERTEX_SHADER,
      fragmentShader: BEAD_FRAGMENT_SHADER,
      vertexColors: true,
      alphaToCoverage: true,
      // Coverage already selects the samples to paint. Preserve the opaque
      // stage alpha so the browser doesn't add the page background a second
      // time along every bead, washing out thin trails on light themes.
      blending: THREE.CustomBlending,
      blendSrc: THREE.OneFactor,
      blendDst: THREE.ZeroFactor,
      blendSrcAlpha: THREE.ZeroFactor,
      blendDstAlpha: THREE.OneFactor,
    });
    this.chunks = [];
    this.totalPoints = 0;
    this._color = new THREE.Color(color);
  }

  setShading(amount) { this.material.uniforms.uShading.value = amount; }

  setViewport(cssHeight, pixelRatio) {
    this.material.uniforms.uViewportHeight.value = cssHeight * pixelRatio;
    this.material.uniforms.uMinPixelSize.value = this._minPixelSize * pixelRatio;
  }

  dispose() { this.clear(); this.material.dispose(); }

  clear() {
    for (const chunk of this.chunks) { this.scene.remove(chunk.points); chunk.geometry.dispose(); }
    this.chunks.length = 0;
    this.totalPoints = 0;
  }

  appendPoint(x, y, z, color = this.color) {
    let chunk = this.chunks.at(-1);
    if (!chunk || chunk.count >= this.chunkSize) {
      chunk = this._createChunk();
      this.chunks.push(chunk);
    }
    const base = chunk.count * 3;
    chunk.positions[base] = x;
    chunk.positions[base + 1] = y;
    chunk.positions[base + 2] = z + this.zOffset;
    this._color.set(color || this.color);
    chunk.colors[base] = this._color.r;
    chunk.colors[base + 1] = this._color.g;
    chunk.colors[base + 2] = this._color.b;
    chunk.count += 1;
    this.totalPoints += 1;
    chunk.geometry.setDrawRange(0, chunk.count);
    chunk.dirtyStart = Math.min(chunk.dirtyStart, base);
    chunk.dirtyEnd = Math.max(chunk.dirtyEnd, base + 3);
  }

  showPrefix(count) {
    for (const chunk of this.chunks) {
      chunk.points.visible = count > 0;
      chunk.geometry.setDrawRange(0, Math.max(0, Math.min(chunk.count, count)));
      count -= chunk.count;
    }
  }

  flushUpdates() {
    for (const chunk of this.chunks) {
      if (!(chunk.dirtyEnd > chunk.dirtyStart)) continue;
      for (const attr of [chunk.geometry.attributes.position, chunk.geometry.attributes.color]) {
        const count = Math.max(0, chunk.dirtyEnd - chunk.dirtyStart);
        if (typeof attr.addUpdateRange === 'function') attr.addUpdateRange(chunk.dirtyStart, count);
        else if (attr.updateRange) { attr.updateRange.offset = chunk.dirtyStart; attr.updateRange.count = count; }
        attr.needsUpdate = true;
      }
      chunk.dirtyStart = Infinity;
      chunk.dirtyEnd = -Infinity;
    }
  }

  _createChunk() {
    const positions = new Float32Array(this.chunkSize * 3);
    const colors = new Float32Array(this.chunkSize * 3);
    const geometry = new THREE.BufferGeometry();
    const posAttr = new THREE.BufferAttribute(positions, 3).setUsage(THREE.DynamicDrawUsage);
    const colAttr = new THREE.BufferAttribute(colors, 3).setUsage(THREE.DynamicDrawUsage);
    geometry.setAttribute('position', posAttr);
    geometry.setAttribute('color', colAttr);
    geometry.setDrawRange(0, 0);
    const points = new THREE.Points(geometry, this.material);
    points.frustumCulled = false;
    points.renderOrder = 850;
    points.userData.ownsGeometry = true;
    this.scene.add(points);
    return { geometry, points, positions, colors, count: 0, dirtyStart: Infinity, dirtyEnd: -Infinity };
  }
}
