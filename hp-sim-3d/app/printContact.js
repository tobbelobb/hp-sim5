import { OrientationComponent, PositionComponent, RadiusComponent, RigidBodyComponent, RigidBodyMemberComponent, SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent, ExtruderSystem } from './hangprinter_extruder.js';

// Effective normal stiffness of one nozzle footprint. These are illustrative
// parameters, in N/m and seconds, independent of render and playback rates.
export const defaultMaterial = { hot: 1000, solid: 50000, setTime: 3 };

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
    const support = this.at(x, y);
    const nextPass = support && this.distance - support.last >= 2 * this.firstWidth;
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
        const old = column.get(j);
        if (!old) continue;
        const top = this.distance - old.last < 2 * width ? old.base : old.top;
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
        const old = column.get(j);
        // With no room for another course, the fresh extrusion spreads
        // alongside the existing strand. Never lift a hardened ridge on
        // every crossing of an infill line.
        if (old && (this.distance - old.last < 2 * width || (collisions && z <= old.top + nominal * .2))) {
          old.last = this.distance;
          continue;
        }
        const base = collisions ? Math.max(old?.top || 0, bridge) : z - nominal;
        // A tight gap spreads fresh material sideways. Retain a thin course
        // even at zero gap, and never raise a column by more than one layer.
        const height = Math.min(nominal, Math.max(base ? 0 : nominal * .4, z - base));
        column.set(j, { base, top: base + height, time, previousTime: old?.top === base ? old.time : undefined, last: this.distance });
      }
    }
    const layer = this.at(x, y);
    event.landedPos = [x, y, collisions ? (layer.base + layer.top) / 2 : z - nominal / 2];
    event.beadHeight = layer.top - layer.base;
    event.beadWidth = width;
  }
}

export class PrintContact {
  constructor(world, bead, material) {
    this.time = 0;
    this.tools = new Map();
    this.bedProbes = new Map();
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
        // support the frame at its attachments, rims and ceramic guides.
        for (const id of world.getComponent(body, RigidBodyComponent)?.members ?? []) {
          const tags = world.getComponent(id, SceneEntityInfoComponent)?.tags ?? [];
          const radius = world.getComponent(id, RadiusComponent)?.radius || 0;
          if (tags.includes('Pinhole')) this.bedProbes.set(id, .0036);
          else if (tags.includes('Wheel') || tags.includes('Attachment')) {
            this.bedProbes.set(id, radius || .004);
          }
        }
        this.tools.set(machine, {
          body, local, position, orientation, surface: new PrintSurface(bead, material),
          bedN: 0, materialN: 0,
        });
      }
    }
  }

  deposit(event, collisions = true) {
    this.tools.get(event.machineId)?.surface.deposit(event, this.time, collisions);
  }

  prepare() {
    for (const tool of this.tools.values()) {
      const tip = tool.orientation.transformVector(tool.local).add(tool.position);
      const layer = tool.surface.at(tip.x, tip.y);
      tool.top = layer?.top || 0;
      tool.base = layer?.base || 0;
      const k = layer ? tool.surface.stiffness(layer.time, this.time) : 0;
      tool.compliance = k ? 1 / k : 0;
      // Once the fresh course is compressed to its base, the slope becomes
      // the older course's stiffness. Only add the difference in parallel.
      const backing = layer?.previousTime != null ? tool.surface.stiffness(layer.previousTime, this.time) - k : 0;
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
