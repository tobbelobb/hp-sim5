import { OrientationComponent, PositionComponent, RigidBodyMemberComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { ExtruderComponent, ExtruderSystem } from './hangprinter_extruder.js';

// Effective normal stiffness of one nozzle footprint. These are illustrative
// parameters, in N/m and seconds, independent of render and playback rates.
export const defaultMaterial = { hot: 1000, solid: 50000, setTime: 3 };

export class PrintSurface {
  constructor(bead = {}, material = defaultMaterial) {
    this.width = bead.width || .0008;
    this.height = bead.height || .0004;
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

  deposit(event, time) {
    const [x, y, z] = event.pos;
    if (![x, y, z].every(Number.isFinite)) return;
    if (this.previous) this.distance += Math.hypot(x - this.previous[0], y - this.previous[1]);
    this.previous = event.pos;
    const support = this.at(x, y);
    const nextPass = support && this.distance - support.last >= 2 * this.firstWidth;
    const width = nextPass || support?.base ? this.width : this.firstWidth;
    // Each column receives material only once per pass. Track travel instead
    // of time so a stationary, vibrating nozzle cannot climb its own bead.
    const r = Math.max(.75, width / (2 * this.pitch));
    const u = x / this.pitch, v = y / this.pitch;
    for (let i = Math.ceil(u - r); i <= u + r; i++) {
      let column = this.columns.get(i);
      if (!column) this.columns.set(i, column = new Map());
      const dy = Math.sqrt(Math.max(0, r*r - (u-i)**2));
      for (let j = Math.ceil(v - dy); j <= v + dy; j++) {
        const old = column.get(j);
        if (old && this.distance - old.last < 2 * width) {
          old.last = this.distance;
          continue;
        }
        const base = old?.top || 0;
        const nominal = base ? this.height : this.firstHeight;
        // A tight gap spreads fresh material sideways. Retain a thin course
        // even at zero gap, and never raise a column by more than one layer.
        const height = Math.min(nominal, Math.max(nominal * .4, z - base));
        column.set(j, { base, top: base + height, time, previousTime: old?.time, last: this.distance });
      }
    }
    const layer = this.at(x, y);
    event.landedPos = [x, y, (layer.base + layer.top) / 2];
    event.beadHeight = layer.top - layer.base;
    event.beadWidth = width;
  }
}

export class PrintContact {
  constructor(world, bead, material) {
    this.time = 0;
    this.tools = new Map();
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
        this.tools.set(machine, {
          body, local, position, orientation, surface: new PrintSurface(bead, material),
          bedN: 0, materialN: 0,
        });
      }
    }
  }

  deposit(event) {
    this.tools.get(event.machineId)?.surface.deposit(event, this.time);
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
      const backing = tool.base ? tool.surface.stiffness(layer.previousTime, this.time) - k : 0;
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
