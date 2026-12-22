import { PositionComponent, RadiusComponent, RigidBodyComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';

// Where to put the camera so that a subject fills the frame. No motion here.

export const OPENING_AZIMUTH = -Math.PI * 0.3;
// Low enough to see that the machine hangs, high enough to see the print.
export const OPENING_POLAR = 1.2;
export const WORK_POLAR = 1.05;

// The closest camera with this heading that keeps every point inside the
// margins (shares of the half frame). Exact for a perspective camera: each
// edge of the frame is a plane, and the furthest point along it decides.
export function fitCamera(points, { azimuth, polar, fov, aspect, margins = {}, pivot = { x: 0, y: 0, z: 0 } }) {
  if (!points.length) return null;
  const back = { x: Math.cos(azimuth) * Math.sin(polar), y: Math.sin(azimuth) * Math.sin(polar), z: Math.cos(polar) };
  const right = { x: -Math.sin(azimuth), y: Math.cos(azimuth), z: 0 };
  const up = {
    x: back.y * right.z - back.z * right.y,
    y: back.z * right.x - back.x * right.z,
    z: back.x * right.y - back.y * right.x,
  };
  const dot = (a, b) => a.x * b.x + a.y * b.y + a.z * b.z;
  const { left: l = .06, right: r = .06, top: t = .06, bottom: b = .06 } = margins;
  const tanY = Math.tan(fov * Math.PI / 360), tanX = tanY * aspect;
  const solve = (axis, high, low) => {
    let above = -Infinity, below = -Infinity;
    for (const p of points) {
      const along = dot(p, axis), depth = dot(p, back);
      above = Math.max(above, along + high * depth);
      below = Math.max(below, -along + low * depth);
    }
    return { above, below, high, low, distance: (above + below) / (high + low) };
  };
  const x = solve(right, tanX * (1 - r), tanX * (1 - l));
  const y = solve(up, tanY * (1 - t), tanY * (1 - b));
  const cameraDepth = Math.max(x.distance, y.distance);
  // Where there is room to spare, leave as much of it on both sides, as seen
  // in the picture. Nearer points shift faster, so search for the balance.
  const centre = (axis, { above, below, high, low }) => {
    let from = above - high * cameraDepth, to = low * cameraDepth - below;
    for (let i = 0; i < 40; ++i) {
      const c = (from + to) / 2;
      let over = Infinity, under = Infinity;
      for (const p of points) {
        const seen = (dot(p, axis) - c) / (cameraDepth - dot(p, back));
        over = Math.min(over, high - seen);
        under = Math.min(under, low + seen);
      }
      if (over < under) from = c; else to = c;
    }
    return (from + to) / 2;
  };
  const cx = centre(right, x), cy = centre(up, y);
  // Orbit around the depth of the pivot, not some point in the air in front of it.
  const depth = Math.min(dot(pivot, back), cameraDepth - 1e-3);
  return {
    target: {
      x: cx * right.x + cy * up.x + depth * back.x,
      y: cx * right.y + cy * up.y + depth * back.y,
      z: cx * right.z + cy * up.z + depth * back.z,
    },
    distance: cameraDepth - depth,
  };
}

// Every authored part: winches, anchors, guides and the tool frame.
export function installationPoints(world) {
  const points = [];
  for (const id of world.query([SceneEntityInfoComponent, PositionComponent])) {
    const pos = world.getComponent(id, PositionComponent).pos;
    if (![pos?.x, pos?.y, pos?.z].every(Number.isFinite)) continue;
    const r = world.getComponent(id, RadiusComponent)?.radius || 0;
    for (const s of [-r, r]) {
      points.push({ x: pos.x + s, y: pos.y, z: pos.z }, { x: pos.x, y: pos.y + s, z: pos.z }, { x: pos.x, y: pos.y, z: pos.z + s });
    }
  }
  return points;
}

// The moving frames, and the volume they are about to fill or have filled.
export function workPoints(world, bounds = null) {
  const points = [];
  for (const id of world.query([RigidBodyComponent])) {
    for (const member of world.getComponent(id, RigidBodyComponent).members ?? []) {
      const pos = world.getComponent(member, PositionComponent)?.pos;
      if (pos) points.push({ x: pos.x, y: pos.y, z: pos.z });
    }
  }
  if (bounds) {
    for (const x of [bounds.minX, bounds.maxX]) {
      for (const y of [bounds.minY, bounds.maxY]) {
        for (const z of [Math.min(0, bounds.minZ), bounds.maxZ]) points.push({ x, y, z });
      }
    }
  }
  return points;
}

const wrapAngle = a => Math.atan2(Math.sin(a), Math.cos(a));

// Longer moves take longer, up to a limit where they start to feel slow.
export function moveDuration(from, to, baseDistance) {
  const zoom = Math.abs(Math.log2(to.scale / from.scale));
  const nearest = baseDistance / Math.min(from.scale, to.scale);
  const travel = Math.hypot(to.offsetX - from.offsetX, to.offsetY - from.offsetY, to.offsetZ - from.offsetZ) / nearest;
  const turn = Math.abs(wrapAngle(to.azimuth - from.azimuth)) + Math.abs(to.polar - from.polar);
  return Math.min(900, 260 + 130 * zoom + 260 * travel + 260 * turn);
}

// Between two framings the camera travels in a straight line, like a dolly.
// Distance changes by equal ratios, so the zoom looks steady.
export function interpolateCamera(from, to, t) {
  const start = 1 / from.scale, stop = 1 / to.scale;
  const distance = start * (stop / start) ** t;
  const along = Math.abs(stop - start) > .02 * start ? (distance - start) / (stop - start) : t;
  const mix = (a, b, s) => a + (b - a) * s;
  return {
    scale: 1 / distance,
    offsetX: mix(from.offsetX, to.offsetX, along),
    offsetY: mix(from.offsetY, to.offsetY, along),
    offsetZ: mix(from.offsetZ, to.offsetZ, along),
    azimuth: from.azimuth + wrapAngle(to.azimuth - from.azimuth) * t,
    polar: mix(from.polar, to.polar, t),
  };
}
