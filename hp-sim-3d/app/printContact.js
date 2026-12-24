import { AngularVelocityComponent, VelocityComponent, OrientationComponent, PositionComponent, RadiusComponent, RigidBodyComponent, RigidBodyMemberComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent, ExtruderSystem } from './hangprinter_extruder.js';

// Effective normal stiffness and Coulomb sliding friction of one nozzle
// footprint. These are illustrative, unvalidated parameters in N/m, s and
// dimensionless μ, independent of render and playback rates.
export const defaultMaterial = { hot: 1000, solid: 50000, setTime: 3, friction: 0.2, bedFriction: 0.2 };

// Signed normal codes shared with the solver (layout.rs).
function project(point, face) {
  const axis = Math.abs(face);
  return Math.sign(face) * (axis === 2 ? point.x : axis === 3 ? point.y : point.z);
}

// A nozzle that has dropped below a bridge can still print on the bed.
function atOrBelow(layer, z) {
  while (layer && layer.bottom > z) layer = layer.below;
  return layer;
}

export class PrintSurface {
  constructor(bead = {}, material = defaultMaterial) {
    this.inferDimensions = !bead.width && !bead.firstWidth && !bead.height && !bead.firstHeight;
    this.width = bead.width || .0008;
    this.height = bead.height || bead.firstHeight || .0004;
    this.firstWidth = bead.firstWidth || this.width;
    this.firstHeight = bead.firstHeight || this.height;
    // Bound the stencil for anomalous width ratios in uploaded slicer metadata.
    this.pitch = Math.max(Math.min(this.width, this.firstWidth) / 3, Math.max(this.width, this.firstWidth) / 24);
    this.columns = new Map();
    this.distance = 0;
    this.material = { ...defaultMaterial, ...material };
  }

  at(x, y) {
    return this.columns.get(Math.round(x / this.pitch))?.get(Math.round(y / this.pitch));
  }

  // Connected courses form one solid interval. A bridge leaves a gap,
  // so retain the disjoint interval below it without storing every course.
  inside(i, j, z) {
    const layer = atOrBelow(this.columns.get(i)?.get(j), z);
    return layer && z < layer.top ? layer : undefined;
  }

  // Walk the exact half-pitch boundaries of the same cells used by at().
  // Clip the segment against each occupied Z interval during its time in
  // that cell. Only an exposed face can start a new contact.
  sweep(a, b, support) {
    const p = this.pitch;
    const dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    const sx = Math.sign(dx), sy = Math.sign(dy);
    let i = Math.round(a.x / p), j = Math.round(a.y / p);
    let entry = 0, face = 0, plane = 0, fromI = i, fromJ = j;
    // Bound the walk by the number of grid lines crossed, even when
    // rounding puts a start point infinitesimally beyond a boundary.
    const crossings = Math.abs(Math.round(b.x / p) - i) + Math.abs(Math.round(b.y / p) - j);
    for (let step = 0; step <= crossings && entry < 1; step++) {
      const x = (i + sx * .5) * p, y = (j + sy * .5) * p;
      const tx = sx ? (x - a.x) / dx : Infinity;
      const ty = sy ? (y - a.y) / dy : Infinity;
      const exit = Math.min(1, tx, ty);
      const z = a.z + entry * dz;
      // Spans are ordered from highest to lowest. On ascent the last
      // crossed underside is the first one reached.
      let underside;
      for (let layer = this.columns.get(i)?.get(j); layer && exit > entry; layer = layer.below) {
        if (z >= layer.top && dz < 0 && (layer.top - a.z) / dz <= exit) {
          return { face: 1, plane: layer.top, layer };
        }
        if (z <= layer.bottom && dz > 0 && layer.bottom > 0 && (layer.bottom - a.z) / dz <= exit) {
          underside = { face: -1, plane: -layer.bottom, layer };
        }
        if (face && z >= layer.bottom && z < layer.top) {
          const from = this.inside(fromI, fromJ, z);
          if (!from) return { face, plane, layer };
          // Measure the exposed step from the uncompressed support,
          // including a pillar projecting down from a bridge.
          if (support?.layer === from && Math.abs(support.face) === 1) {
            const underside = support.face === -1;
            const lip = underside ? from.bottom - layer.bottom : layer.top - from.top;
            if (lip > 0) {
              const edge = underside ? -layer.bottom : layer.top;
              return { face, plane, layer, lip: edge - (support.rest ?? support.plane), support: support.face };
            }
            support = { ...support, layer };
          }
        }
      }
      if (underside) return underside;
      if (exit >= 1) break;
      entry = Math.max(entry, exit);
      fromI = i; fromJ = j;
      const crossX = tx <= ty, crossY = ty <= tx;
      if (crossX) i += sx;
      if (crossY) j += sy;
      face = crossX ? -2 * sx : -3 * sy;
      plane = crossX ? -sx * x : -sy * y;
    }
  }

  // When collisions are enabled inside an existing print there may be no
  // entry segment. Find the nearest exit, ignoring internal cell seams.
  nearest(tip, layer) {
    const p = this.pitch;
    const i = Math.round(tip.x / p), j = Math.round(tip.y / p);
    let best = { face: 1, plane: layer.top, layer };
    let depth = layer.top - tip.z;
    if (layer.bottom > 0 && tip.z - layer.bottom < depth) {
      best = { face: -1, plane: -layer.bottom, layer };
      depth = tip.z - layer.bottom;
    }
    for (const face of [2, -2, 3, -3]) {
      const sign = Math.sign(face), alongX = Math.abs(face) === 2;
      let plane = (sign * (alongX ? i : j) + .5) * p;
      const coordinate = project(tip, face);
      let edge = layer;
      for (let n = 1; plane - coordinate < depth; n++, plane += p) {
        const next = this.inside(alongX ? i + sign * n : i, alongX ? j : j + sign * n, tip.z);
        if (!next) {
          best = { face, plane, layer: edge };
          depth = plane - coordinate;
          break;
        }
        edge = next;
      }
    }
    return best;
  }

  // At a lip, the tip can clear the material by compressing the top
  // less than the side. Use the smaller indentation so a micron-high
  // step between adjacent samples cannot snag a sliding tool.
  contact(tip, predicted, previous, last) {
    const hit = this.entryFace(tip, predicted, previous, last);
    if (!hit || Math.abs(hit.face) === 1) return hit;
    const { face, plane, layer } = hit;
    // Only round the local edge. Sweeping through a thin wall in one
    // substep must still resolve against its entry face.
    const depth = Math.min(this.pitch / 2, plane - project(predicted, face));
    if (depth <= 0) return hit;
    const above = Math.min(layer.top - predicted.z, hit.support === 1 ? hit.lip : Infinity);
    const below = layer.bottom > 0
      ? Math.min(predicted.z - layer.bottom, hit.support === -1 ? hit.lip : Infinity) : Infinity;
    if (above < depth && above <= below) return { face: 1, plane: layer.top, layer };
    if (below < depth) {
      return { face: -1, plane: -layer.bottom, layer };
    }
    return hit;
  }

  // Follow a compressed wall only through contiguous material. At an
  // inside corner the old plane becomes internal. Sweep just outside it
  // to find the perpendicular face obscured by the existing indentation.
  followWall(tip, predicted, previous, last, i, j) {
    const { face, plane } = last;
    const p = this.pitch, sign = Math.sign(face);
    const axis = Math.abs(face) === 2 ? 'x' : 'y';
    const at = n => axis === 'x' ? this.inside(n, j, tip.z) : this.inside(i, n, tip.z);
    const cell = Math.round(sign * (plane / p - .5));
    const current = axis === 'x' ? i : j;
    if ((cell - current) * sign < 0) return;
    for (let n = current; n !== cell; n += sign) {
      if (!at(n)) return;
    }
    const layer = at(cell);
    if (!layer) return;
    const internal = at(cell + sign);
    const a = internal ? previous : tip, b = internal ? tip : predicted;
    if (a && (axis === 'x' ? a.y !== b.y : a.x !== b.x)) {
      const outside = (cell + sign) * p;
      const corner = this.sweep({ ...a, [axis]: outside }, { ...b, [axis]: outside });
      if (corner && Math.abs(corner.face) > 1) return corner;
    }
    if (!internal) return { face, plane, layer, rest: last.rest };
  }

  entryFace(tip, predicted, previous, last) {
    if (!this.columns.size) return;
    const p = this.pitch;
    const i = Math.round(tip.x / p), j = Math.round(tip.y / p);
    const inside = this.inside(i, j, tip.z);
    if (inside && last && Math.abs(last.face) > 1 && project(tip, last.face) <= last.plane) {
      const wall = this.followWall(tip, predicted, previous, last, i, j);
      if (wall) return wall;
    }
    if (inside && last?.layer === inside && Math.abs(last.face) === 1) {
      return this.sweep(tip, predicted, last) ?? last;
    }
    // Cable impulses can change the predicted path. Check the actual motion
    // too before recovering an already embedded tool from the nearest face.
    if (previous && inside) {
      const hit = this.sweep(previous, tip, last);
      if (hit) return hit;
    }
    // Material placed directly under a stationary tip starts in top
    // compression. There is no lateral entry path on that first sample.
    if (inside && inside === this.lastDeposit && tip.z >= inside.base) {
      return { face: 1, plane: inside.top, layer: inside };
    }
    if (inside) {
      const hit = this.nearest(tip, inside);
      // Recovery inside a solid has no observed entry through this face.
      // A change of normal must not turn existing overlap into stored
      // spring energy. Carry compression across coplanar cells, otherwise
      // start at zero load and resist further motion at full stiffness.
      hit.rest = last?.face === hit.face
        ? Math.min(hit.plane, last.rest ?? last.plane)
        : project(tip, hit.face);
      return hit;
    }
    const hit = this.sweep(tip, predicted);
    if (hit) return hit;
    // Keep an open top row for gravity and cable motion during this solve.
    for (let layer = this.at(tip.x, tip.y); layer; layer = layer.below) {
      if (layer.top <= tip.z) return { face: 1, plane: layer.top, layer };
    }
  }

  stiffness(depositedAt, time) {
    const { hot, solid, setTime } = this.material;
    const t = Math.min(1, Math.max(0, (time - depositedAt) / setTime));
    return hot + (solid - hot) * t * t * (3 - 2 * t);
  }

  deposit(event, time, collisions = true) {
    const [x, y, z] = event.pos;
    if (![x, y, z].every(Number.isFinite)) return;
    // Standalone CAN streams omit slicer dimensions. Estimate a conventional
    // flattened strand from the first positive feed near the bed.
    if (!this.previous && this.inferDimensions && z >= .0001 && z <= .0015) {
      this.height = this.firstHeight = Math.round(z * 20000) / 20000;
      this.width = this.firstWidth = 3.5 * this.height;
      this.pitch = this.width / 3;
    }
    const travel = this.previous ? Math.hypot(x - this.previous[0], y - this.previous[1]) : Infinity;
    if (this.previous) this.distance += travel;
    this.previous = event.pos;
    const level = collisions ? Math.max(0, z) : z;
    const support = atOrBelow(this.at(x, y), level);
    // Compare with deposition Z, since a strand can land far below the tip.
    const samePass = (cell, width) => this.distance - cell.last < 2 * width
      && z - cell.nozzleZ < this.height / 2;
    const nextPass = support && !samePass(support, this.firstWidth);
    const width = nextPass || support?.base ? this.width : this.firstWidth;
    // Each column receives material only once per pass. Track travel instead
    // of time so a stationary, vibrating nozzle cannot climb its own bead.
    const r = Math.max(.75, width / (2 * this.pitch));
    const u = x / this.pitch, v = y / this.pitch;
    // A strand spans its footprint. A new wall need only overlap the last
    // course at one edge. Following the lowest cell drops sloping perimeters
    // and bridges all the way back onto the bed.
    const nominal = support || (travel <= width && this.previousBase > 0) ? this.height : this.firstHeight;
    let supportTop = travel <= width && Math.abs(z - this.previousZ) <= nominal
      ? this.previousBase : 0;
    for (let i = Math.ceil(u - r); i <= u + r; i++) {
      const column = this.columns.get(i);
      if (!column) continue;
      const dy = Math.sqrt(Math.max(0, r*r - (u-i)**2));
      for (let j = Math.ceil(v - dy); j <= v + dy; j++) {
        const old = atOrBelow(column.get(j), level);
        if (!old) continue;
        const top = samePass(old, width) ? old.base : old.top;
        supportTop = Math.max(supportTop, top);
      }
    }
    // Never propagate a high spot sideways beyond the measured nozzle gap.
    const bridge = Math.max(0, Math.min(supportTop, z - nominal));
    this.previousBase = bridge;
    this.previousZ = z;
    for (let i = Math.ceil(u - r); i <= u + r; i++) {
      let column = this.columns.get(i);
      if (!column) this.columns.set(i, column = new Map());
      const dy = Math.sqrt(Math.max(0, r*r - (u-i)**2));
      for (let j = Math.ceil(v - dy); j <= v + dy; j++) {
        let above, old = column.get(j);
        while (old && old.bottom > level) {
          above = old;
          old = old.below;
        }
        // With no room for another course, the fresh extrusion spreads
        // alongside the existing strand. Never lift a hardened ridge on
        // every crossing of an infill line.
        if (old && (samePass(old, width) || z <= old.top + (collisions ? nominal * .2 : 0))) {
          old.last = this.distance;
          continue;
        }
        const base = collisions ? Math.max(old?.top || 0, bridge) : z - nominal;
        // A tight gap spreads fresh material sideways. Retain a thin course
        // even at zero gap, and never raise a column by more than one layer.
        const height = Math.min(nominal, Math.max(base ? 0 : nominal * .4, z - base));
        const joined = old && base <= old.top + 1e-12;
        const course = {
          base, top: base + height, nozzleZ: z, time, last: this.distance,
          previousTime: joined ? old.time : undefined,
          bottom: joined ? old.bottom : base,
          below: joined ? old.below : old,
        };
        if (above) above.below = course;
        else column.set(j, course);
      }
    }
    const layer = atOrBelow(this.at(x, y), level);
    this.lastDeposit = layer.time === time ? layer : undefined;
    // Feeding into a wall cannot place the visible strand on its roof.
    // Keep the existing solid and show the squeezed strand at the tip.
    const inWall = collisions && z < layer.base;
    event.beadHeight = inWall ? Math.min(nominal, Math.max(nominal * .4, z)) : layer.top - layer.base;
    const centre = inWall ? Math.max(0, z - event.beadHeight) + event.beadHeight / 2 : (layer.base + layer.top) / 2;
    event.landedPos = [x, y, collisions ? centre : z - nominal / 2];
    event.beadWidth = width;
  }
}

export class PrintContact {
  constructor(world, bead, material) {
    this.time = 0;
    this.tools = new Map();
    this.bedProbes = new Map();
    this.bedFriction = Number.isFinite(material?.bedFriction) ? material.bedFriction : defaultMaterial.bedFriction;
    this.stats = { peakBedN: 0, peakMaterialN: 0 };
    // At job reset the extruder system may not have had its first tick yet.
    new ExtruderSystem().update(world);
    for (const id of world.query([ExtruderComponent])) {
      const ext = world.getComponent(id, ExtruderComponent);
      for (const [machine, sources] of Object.entries(ext.centerSources)) {
        const parent = s => world.getComponent(s, RigidBodyMemberComponent)?.bodyEntity ?? s;
        const body = parent(sources[0]);
        const tip = ext.machineTips[machine];
        const orientation = world.getComponent(body, OrientationComponent)?.quaternion;
        if (!tip || !orientation || !sources.every(s => parent(s) === body)) continue;
        const position = world.getComponent(body, PositionComponent).pos;
        const local = orientation.clone().conjugate().transformVector(tip.clone().subtract(position));
        // The tip can act as a pivot when a user pulls a corner down. Also
        // support the frame at its attachments, rims and ceramic guides, and
        // at the spools of motors that ride on it. A spool is drawn as tall
        // as its radius, so its lower face lies half a radius below the line.
        for (const id of world.getComponent(body, RigidBodyComponent)?.members ?? []) {
          const tags = world.getComponent(id, SceneEntityInfoComponent)?.tags ?? [];
          const radius = world.getComponent(id, RadiusComponent)?.radius || 0;
          if (tags.includes('Pinhole')) this.bedProbes.set(id, .0036);
          else if (tags.includes('Wheel') || tags.includes('Attachment')) {
            this.bedProbes.set(id, radius || .004);
          } else if (tags.includes('Spool') && radius > 0) this.bedProbes.set(id, radius / 2);
        }
        const surface = new PrintSurface(bead, material);
        this.primarySurface ??= surface;
        this.tools.set(machine, {
          body, local, position, orientation, surface,
          velocity: world.getComponent(body, VelocityComponent)?.vel,
          omega: world.getComponent(body, AngularVelocityComponent)?.omega,
          bedN: 0, materialN: 0, friction: surface.material.friction, face: 1,
        });
      }
    }
  }

  deposit(event, collisions = true) {
    this.tools.get(event.machineId)?.surface.deposit(event, this.time, collisions);
  }

  prepare(dt = 0) {
    for (const tool of this.tools.values()) {
      const arm = tool.orientation.transformVector(tool.local);
      const tip = arm.clone().add(tool.position);
      const predicted = tip.clone();
      if (tool.velocity) predicted.add(tool.velocity, dt);
      if (tool.omega) predicted.add(tool.omega.cross(arm), dt);
      // The rigid bed limits downward travel at the foot of a wall.
      tip.z = Math.max(0, tip.z);
      predicted.z = Math.max(0, predicted.z);
      const last = tool.hit;
      const hit = tool.surface.contact(tip, predicted, tool.previousTip, last);
      tool.surface.lastDeposit = undefined;
      tool.previousTip = tip;
      tool.hit = hit;
      tool.face = hit?.face ?? 1;
      if (!hit) {
        tool.top = tool.base = tool.compliance = tool.backingCompliance = 0;
        continue;
      }
      const { layer, face, plane } = hit;
      if (face !== 1) {
        const inBacking = face === -1 || tip.z < layer.base;
        const deposited = inBacking ? layer.previousTime ?? layer.time : layer.time;
        const k = tool.surface.stiffness(deposited, this.time);
        const coordinate = project(tip, face);
        const same = last?.face === face && last.plane === plane;
        if (!same) tool.top = hit.rest ?? plane;
        if (same && tool.compliance * k > 1 && tool.top > coordinate) {
          tool.top = coordinate + (tool.top - coordinate) / (tool.compliance * k);
        }
        if (tool.top < plane) hit.rest = tool.top;
        tool.compliance = k ? 1 / k : 0;
        tool.base = tool.backingCompliance = 0;
        continue;
      }
      const k = tool.surface.stiffness(layer.time, this.time);
      // Once the fresh course is compressed to its base, the slope becomes
      // the older course's stiffness. Only add the difference in parallel.
      const backing = layer.previousTime != null
        ? Math.max(0, tool.surface.stiffness(layer.previousTime, this.time) - k) : 0;
      if (layer.effectiveTop === undefined) {
        layer.effectiveTop = layer.top;
        layer.effectiveBase = layer.base;
        layer.lastK = k;
        layer.lastBacking = backing;
      }
      // Curing stiffens only new compression: keep the resting force constant
      // when k increases while the nozzle is already indenting this column.
      if (last?.face === 1 && last.layer === layer && tip.z < layer.effectiveTop && (k > layer.lastK || backing > layer.lastBacking)) {
        const prevForce = layer.lastK * Math.max(0, layer.effectiveTop - tip.z)
          + layer.lastBacking * Math.max(0, layer.effectiveBase - tip.z);
        if (tip.z < layer.effectiveBase && backing > layer.lastBacking && backing > 0) {
          layer.effectiveBase = tip.z + (layer.effectiveBase - tip.z) * (layer.lastBacking / backing);
        }
        const backingForce = backing * Math.max(0, layer.effectiveBase - tip.z);
        layer.effectiveTop = Math.min(
          layer.effectiveTop,
          tip.z + (k > 0 ? Math.max(0, prevForce - backingForce) / k : 0),
        );
      }
      layer.lastK = k;
      layer.lastBacking = backing;
      tool.top = Math.min(layer.effectiveTop, hit.rest ?? plane);
      tool.base = Math.min(layer.effectiveBase, tool.top);
      tool.compliance = k ? 1 / k : 0;
      tool.backingCompliance = backing > 0 ? 1 / backing : 0;
    }
  }

  advance(dt) {
    this.time += dt;
    for (const tool of this.tools.values()) {
      this.stats.peakBedN = Math.max(this.stats.peakBedN, tool.bedN);
      this.stats.peakMaterialN = Math.max(this.stats.peakMaterialN, tool.materialN);
    }
  }
}
