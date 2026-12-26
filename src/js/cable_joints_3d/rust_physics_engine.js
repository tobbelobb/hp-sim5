import * as ecs from './ecs.js';
import { bedSize, LINE_FRICTION, LINE_RADIUS } from './print_bed.js';
import { isPrint, printOn, printRelief, restorePrint, savePrint } from './print_relief.js';
import { CableLinkComponent, CableJointComponent, CablePathComponent, SwivelPulleyComponent } from './cable_joints_core.js';
import { SpoolStateComponent } from '../../../hp-sim-3d/app/hangprinter_spools.js';
import { SERVO_KEYS, StepperMotorComponent } from '../../../hp-sim-3d/app/hangprinter_stepper_motor.js';

// See engine.rs. Only scene preparation crosses this boundary; live numeric
// components are views of persistent Rust records, including interactive edits.
// See `Row` in lib.rs (built in engine/constraints.rs) for how the per-unit-length cable
// properties become per-row XPBD compliance and damping.
// Packed record layouts (entity, path header, link, segment): src/wasm/cable_solver/src/layout.rs.
// How many times faster and stronger closed-loop servos are than their drive
// (`servoSpeedup` resource, ≥ 1); Infinity, the default: perfect tracking.
export function closedLoopServoSpeedup(resources) {
  const s = resources?.closedLoopServoSpeedup;
  return typeof s === 'number' && s >= 1 ? s : Infinity;
}
const E = 183, H = 9, L = 5, J = 16;
export const ENTITY_LEN = E;
export const CONTACT_LAYOUT = Object.freeze({
  CONTACT_FRICTION: 61,
  NOZZLE_ACTIVE: 148,
  TIP_LOCAL: 149,
  MATERIAL_TOP: 152,
  MATERIAL_COMPLIANCE: 153,
  BED_FORCE: 154,
  MATERIAL_FORCE: 155,
  BACKING_TOP: 156,
  BACKING_COMPLIANCE: 157,
  BED_RADIUS: 158,
  CONTACT_LOAD: 159,
});
const kinds = ['attachment', 'rolling', 'pinhole', 'hybrid', 'hybrid-attachment'];
const putV = (a, o, v) => { if (v) a.set([v.x, v.y, v.z], o); };
const putQ = (a, o, q) => { if (q) a.set([q.x, q.y, q.z, q.w], o); };
// The solver takes in what is printed only when a line is this close beside or
// above it (m). It looks once in so many steps, and then more seldom, so that a
// run comes out the same however it is drawn or batched.
const BESIDE = .1, ABOVE = .03, LOOK_STEPS = 32, PRINT_STEPS = 128;
const NO_CONTACTS = { bends: new Map(), tensions: new Map() };
export class RustPhysicsEngine {
  fullEngine = true;
  update(world, dt = world.getResource('dt')) { this.stepPhysics(world, dt); }
  constructor(transport) {
    this.transport = transport;
    this.bindings = [];
    this.regions = [];
    this.revision = -1;
    this.dirty = false;
    this._spoolParamCache = null;
    this._lazyResourcesInstalled = false;
    this.lineBed = undefined;
    this.contactsRead = null; // see _readLineContacts
    this.bendsRead = null; // see lineBends
    this.print = null; // the one the solver looks at
    this.printSent = this.printShown = null; // see _sendPrint
    this.printDue = 0; // steps until the solver takes in the print again
  }
  refreshMemory() { this.transport.refresh?.(this.regions); }
  region(data, read) {
    const region = { data, read };
    this.regions.push(region);
    return region;
  }
  bind(object, key, offset, group = null, decode = x => x, encode = x => x, region = this.bindingRegion) {
    // Growing Wasm memory detaches the old views, which then read undefined.
    // Only then is a refresh needed: checking the buffer on every read is slow.
    const getter = () => {
      let value = region.data[offset];
      if (value === undefined) { this.refreshMemory(); value = region.data[offset]; }
      return decode(value);
    };
    Object.defineProperty(object, key, { enumerable: true, configurable: true,
      get: getter, set: value => {
        const encoded = encode(value);
        if (Object.getOwnPropertyDescriptor(object, key)?.get === getter) { this.refreshMemory(); region.data[offset] = encoded; }
      } });
    this.bindings.push({ object, key, getter, group });
  }
  vector(object, key, offset, group = null) {
    const value = object?.[key];
    if (!value) return;
    for (const [i, field] of (key.toLowerCase().includes('orientation') || key === 'quaternion'
      ? ['x', 'y', 'z', 'w'] : ['x', 'y', 'z']).entries()) this.bind(value, field, offset + i, group);
    // Replacing a vector is an edit too (common for reference orientations).
    const getter = () => value;
    Object.defineProperty(object, key, { configurable: true, enumerable: true, get: getter,
      set: input => { if (input) value.set(input); else { this.invalidate(); Object.defineProperty(object, key, { configurable: true, enumerable: true, writable: true, value: input }); } } });
    this.bindings.push({ object, key, getter, group });
  }
  unbind(group = undefined, copy = true) {
    const keep = [];
    for (const b of this.bindings) {
      if (group !== undefined && b.group !== group) { keep.push(b); continue; }
      if (Object.getOwnPropertyDescriptor(b.object, b.key)?.get !== b.getter) continue;
      const value = copy ? b.getter() : undefined;
      Object.defineProperty(b.object, b.key, { enumerable: true, configurable: true, writable: true, value });
    }
    this.bindings = keep;
  }
  invalidate() { this.unbind(); this.dirty = true; }
  syncSpoolHistory(world = this.world) {
    if (!world || !this.pathIds?.length || !this.transport.exportSpoolState) return;
    for (const [p, id] of this.pathIds.entries()) {
      const path = world.getComponent(id, CablePathComponent);
      if (!path) continue;
      const state = this.transport.exportSpoolState(p);
      if (state?.length) path.spoolHistory = state;
    }
  }
  pathIndexFor(path) {
    return this.pathIndices?.get(path) ?? -1;
  }
  spoolGeomStored(path, linkIndex) {
    if (!this.world || !this.transport.spoolGeomStored) return NaN;
    const p = this.pathIndexFor(path);
    if (p < 0 || !Array.isArray(path?.linkTypes)) return NaN;
    const last = path.linkTypes.length - 1;
    if (linkIndex !== 0 && linkIndex !== last) return NaN;
    return this.transport.spoolGeomStored(p, linkIndex === 0 ? 0 : 1);
  }
  predictSpoolStoredAfterRotation(path, linkIndex, deltaAngle, layering) {
    if (!this.world || !this.transport.predictSpoolStoredAfterRotation) return NaN;
    const p = this.pathIndexFor(path);
    if (p < 0 || !Array.isArray(path?.linkTypes)) return NaN;
    const last = path.linkTypes.length - 1;
    if (linkIndex !== 0 && linkIndex !== last) return NaN;
    return this.transport.predictSpoolStoredAfterRotation(p, linkIndex === 0 ? 0 : 1, deltaAngle, Boolean(layering));
  }
  // Export a full resumable numeric checkpoint (entity/options/path regions + per-cable spool histories).
  // Non-finite sentinel slots (NaN / ±Infinity) are stringified so plain JSON.stringify is lossless.
  // Note: flight-recorder snapshots and USDA files are observations/initial scenes, not resumable checkpoints.
  exportCheckpoint() {
    if (!this.world) throw new Error('Cannot export checkpoint before physics engine is prepared');
    this.refreshMemory();
    this.syncSpoolHistory(this.world);
    const encode = arr => Array.from(arr, v => Number.isFinite(v) ? v : String(v));
    const regions = this.regions.map(region => encode(region.data));
    const spoolStates = this.pathIds.map((_, p) => encode(this.transport.exportSpoolState?.(p) ?? []));
    return { formatVersion: 4, regions, spoolStates, print: this._savePrint() };
  }
  // Restore a checkpoint produced by `exportCheckpoint()`. Throws on mismatched shapes or corrupt spool state.
  importCheckpoint(checkpoint) {
    if (!this.world) throw new Error('Prepare physics engine before importing checkpoint');
    if (!checkpoint || ![3, 4].includes(checkpoint.formatVersion) || !Array.isArray(checkpoint.regions)) {
      throw new Error('Invalid physics checkpoint format (expected formatVersion 3 or 4)');
    }
    this.refreshMemory();
    if (checkpoint.regions.length !== this.regions.length) {
      throw new Error(`Checkpoint region count mismatch: ${checkpoint.regions.length} vs ${this.regions.length}`);
    }
    const { print } = checkpoint;
    if (print && !(isPrint(print) && Number.isInteger(print.due) && print.due >= 0 && print.due <= PRINT_STEPS)) {
      throw new Error('Invalid print in checkpoint');
    }
    const decode = arr => Float64Array.from(arr, v => typeof v === 'string' ? Number(v) : v);
    for (let i = 0; i < this.regions.length; i++) {
      if (checkpoint.regions[i].length !== this.regions[i].data.length) {
        throw new Error(`Checkpoint region ${i} length mismatch: ${checkpoint.regions[i].length} vs ${this.regions[i].data.length}`);
      }
      this.regions[i].data.set(decode(checkpoint.regions[i]));
    }
    // The records are from another time, when Collisions may have been set otherwise.
    const contact = this._touchable(this.world);
    this._syncActiveContact(contact);
    if (contact) this._writeContact(contact, true);
    else for (let o = 0; o < this.entityRegion.data.length; o += E) {
      for (const slot of ['NOZZLE_ACTIVE', 'BED_RADIUS', 'CONTACT_FRICTION']) this.entityRegion.data[o + CONTACT_LAYOUT[slot]] = 0;
    }
    // The spool states hold the contacts of lines with this bed and print.
    const { relief, count } = print ? restorePrint(this.world, print) : { relief: printOn(this.world), count: 0 };
    this._resumePrint(relief, count, print?.due ?? 0);
    if (Array.isArray(checkpoint.spoolStates)) {
      if (checkpoint.spoolStates.length !== this.pathIds.length) {
        throw new Error(`Checkpoint spoolStates count mismatch: ${checkpoint.spoolStates.length} vs ${this.pathIds.length}`);
      }
      for (const [p, id] of this.pathIds.entries()) {
        const raw = checkpoint.spoolStates[p];
        if (!raw?.length) continue;
        const buf = raw instanceof Float64Array ? raw : decode(raw);
        if (!this.transport.importSpoolState?.(p, buf, true)) {
          throw new Error(`Failed to import spool state for path entity ${id}`);
        }
        const path = this.world.getComponent(id, CablePathComponent);
        if (path) path.spoolHistory = buf.slice();
      }
    }
  }
  // Apply per-cable spool parameters (falling back to world resources). Runtime parameter-change
  // semantics follow engine/spool.rs. Disabling storage between runs clears coil history.
  applyCableSpoolParams(world = this.world) {
    if (!world || !this.pathIds?.length || !this.transport.setCableSpoolParams) return;
    const worldKrRaw = world.getResource('spoolRadialFlattening');
    const worldKr = Number.isFinite(worldKrRaw) && worldKrRaw >= 0 ? worldKrRaw : -1;
    const worldStrained = world.getResource('strainedSpoolStorage');
    const cache = this._spoolParamCache ?? (this._spoolParamCache = []);
    const shapes = this.pathShapes;
    const count = this.pathIds.length;
    for (let p = 0; p < count; p++) {
      const path = shapes?.[p]?.path ?? world.getComponent(this.pathIds[p], CablePathComponent);
      if (!path) continue;
      const kr = Number.isFinite(path.spoolRadialFlattening) && path.spoolRadialFlattening >= 0
        ? path.spoolRadialFlattening : worldKr;
      const strained = +(path.strainedSpoolStorage ?? worldStrained ?? -1);
      const initF = Number.isFinite(path.initialStorageTension) && path.initialStorageTension > 0
        ? path.initialStorageTension : 0;
      const seriesCompliance = Number.isFinite(path.seriesCompliance) && path.seriesCompliance > 0
        ? path.seriesCompliance : 0;
      const prev = cache[p];
      if (!prev || prev[0] !== kr || prev[1] !== strained || prev[2] !== initF) {
        this.transport.setCableSpoolParams(p, kr, strained, initF);
        if (prev) { prev[0] = kr; prev[1] = strained; prev[2] = initF; }
        else cache[p] = [kr, strained, initF, NaN];
      }
      if (cache[p][3] !== seriesCompliance) {
        this.transport.setCableSeriesCompliance?.(p, seriesCompliance);
        cache[p][3] = seriesCompliance;
      }
    }
  }
  dispose() {
    this.syncSpoolHistory(this.world);
    this.unbind();
    this.transport.destroy();
    this.activeContact = null; this.lineBed = undefined; this.contactsRead = this.bendsRead = this.print = this.printSent = this.printShown = null; this.printDue = 0;
    this.regions = []; this.revision = -1; this.world = null; this.pathIds = []; this.pathIndices = new WeakMap();
    this._spoolParamCache = null; this._lazyResourcesInstalled = false;
  }
  prepare(world) {
    const { print, lineBed, printDue, printSent } = this, goesOn = world === this.world && print && print === printOn(world) && lineBed !== undefined;
    this.dispose(); this.world = world;
    // Cable/path entities have no body record. All physical entities, including
    // bodies, sensors and potential splitters, belong to the Rust world.
    this.ids = [...world.entities.keys()].filter(id => world.hasComponent(id, ecs.PositionComponent)
      || world.hasComponent(id, ecs.OrientationComponent) || world.hasComponent(id, CableLinkComponent));
    this.index = new Map(this.ids.map((id, i) => [id, i]));
    const bodies = new Float64Array(this.ids.length * E);
    const get = (id, Type) => world.getComponent(id, Type);
    const machines = new Map();
    this.entityObjects = this.ids.map((id, i) => {
      const a = bodies.subarray(i * E, (i + 1) * E);
      const types = { position: ecs.PositionComponent, orientation: ecs.OrientationComponent,
        prevPosition: ecs.PrevFinalPosComponent, prevOrientation: ecs.PrevFinalOrientationComponent,
        velocity: ecs.VelocityComponent, angular: ecs.AngularVelocityComponent, mass: ecs.MassComponent,
        inertia: ecs.MomentOfInertiaComponent, encoder: ecs.EncoderComponent, member: ecs.RigidBodyMemberComponent,
        body: ecs.RigidBodyComponent, radius: ecs.RadiusComponent, friction: ecs.CoefficientOfFrictionComponent,
        bearing: ecs.BearingFrictionComponent, swivel: SwivelPulleyComponent,
        link: CableLinkComponent, spool: SpoolStateComponent, motor: StepperMotorComponent };
      const c = Object.fromEntries(Object.entries(types).map(([key, Type]) => [key, get(id, Type)]));
      putV(a, 0, c.position?.pos); putQ(a, 3, c.orientation?.quaternion);
      putV(a, 7, c.prevPosition?.pos); putQ(a, 10, c.prevOrientation?.quaternion);
      putV(a, 14, c.member?.localPosition); putQ(a, 17, c.member?.localOrientation);
      for (let r = 0; r < 3; r++) for (let t = 0; t < 3; t++) {
        a[25 + r * 3 + t] = c.inertia?.inertiaTensor?.[r]?.[t] ?? 0;
        a[34 + r * 3 + t] = c.inertia?.invInertiaTensor?.[r]?.[t] ?? 0;
      }
      a[43] = c.mass?.mass > 0 ? 1 / c.mass.mass : 0;
      putV(a, 44, c.link?.cablePlaneNormalLocal);
      a[49] = (c.member?.localPosition ? 1 : 0) | (c.member?.localOrientation ? 2 : 0);
      a[50] = c.member ? this.index.get(c.member.bodyEntity) : -1;
      if (!Number.isFinite(a[50])) throw new Error(`Missing rigid body for entity ${id}`);
      a[51] = +Boolean(c.position); a[52] = +Boolean(c.orientation);
      a[53] = +Boolean(c.prevPosition); a[54] = +Boolean(c.prevOrientation);
      a[55] = +Boolean(c.inertia && c.orientation && !(c.spool && c.link?.cablePlaneNormalLocal));
      a[56] = +Boolean(c.link?.cablePlaneNormalLocal && c.inertia?.invInertiaTensor.flat().some(x => Math.abs(x) > 1e-12));
      a[57] = +Boolean(c.motor?.torqueMode); a[66] = c.encoder?.angle ?? 0; a[67] = +Boolean(c.encoder);
      putV(a, 69, c.velocity?.vel); putV(a, 72, c.angular?.omega);
      a[75] = (c.velocity ? 1 : 0) | (c.angular ? 2 : 0) | (get(id, ecs.GravityAffectedComponent) ? 4 : 0)
        | (c.spool ? 8 : 0) | (c.motor ? 16 : 0) | (c.body ? 32 : 0) | (c.inertia ? 64 : 0)
        | (c.mass ? 128 : 0) | (c.link ? 256 : 0) | (c.link?.cablePlaneNormalLocal ? 512 : 0) | (c.radius ? 1024 : 0)
        | (c.bearing ? 2048 : 0) | (c.swivel ? 4096 : 0);
      putV(a, 76, c.spool?.axisLocal); putQ(a, 79, c.spool?.referenceOrientation);
      putV(a, 83, c.body?.syncedPosition); putQ(a, 86, c.body?.syncedOrientation);
      putV(a, 90, c.link?.prevCableAttachmentTimePos); putQ(a, 93, c.link?.prevCableAttachmentTimeOrientation);
      putQ(a, 97, c.link?.prevCableAttachmentTimeLocalOrientation); putV(a, 101, c.link?.cablePlaneNormal);
      a[104] = c.radius?.radius ?? NaN; a[105] = c.friction?.mu ?? 0; a[106] = c.member?.physicalMass ?? NaN;
      a[137] = c.bearing?.torque ?? 0;
      putV(a, 138, c.swivel?.entry); putV(a, 141, c.swivel?.axis);
      const m = c.motor;
      a.set([m?.commandedAngle ?? 0, m?.deltaAngle ?? 0, m?.holdingTorque ?? 0,
        m?.numPolePairs ?? 50, m?.dampingCoeff ?? 0, m?.maxSpeedRad ?? 600, +Boolean(m?.closedLoop),
        m?.targetTorque ?? 0, m?.windageCoeff ?? NaN, m?.coulombFriction ?? NaN, m?.stictionTorque ?? NaN,
        m?.stictionSpeed ?? NaN, m?.coggingTorque ?? NaN, m?.coggingFreq ?? NaN], 107);
      a.set([m?.driveCurrent ?? NaN, m?.phaseResistance ?? NaN, m?.phaseInductance ?? NaN, m?.supplyVoltage ?? NaN,
        m?.coreLossResistance ?? NaN, m?.windingCurrentA ?? NaN, m?.windingCurrentB ?? NaN], 160);
      a.set([...SERVO_KEYS.map(key => m?.[key] ?? NaN), m?.servoTorque ?? 0], 167);
      putV(a, 121, c.encoder?.axis); a[124] = c.mass?.mass ?? 0;
      a[125] = m?.missedSteps ?? 0; a[126] = m?.currentMissedSteps ?? 0; a[127] = m?.missedStepEncoderOffset ?? NaN;
      a[130] = m?.servoIntegralTorque ?? 0; a[134] = m?.driveTorque ?? 0; a[132] = m?.servoError ?? 0; a[136] = +Boolean(m?.servoEngaged);
      a[133] = +Boolean(get(id, ecs.HybridKnotAngleComponent));
      a[135] = Object.keys(get(id, ecs.HybridKnotAngleComponent)?.pathAngles ?? {}).filter(k => k !== '__default__').length;
      a[128] = id;
      const machine = get(id, ecs.MachineTagComponent)?.id ?? null;
      if (!machines.has(machine)) machines.set(machine, machines.size);
      a[129] = machines.get(machine);
      a[131] = c.member ? (get(c.member.bodyEntity, ecs.RigidBodyComponent)?.members.indexOf(id) ?? -1) : 0;
      return c;
    });
    this.pathIds = world.query([CablePathComponent]);
    const paths = [];
    for (const id of this.pathIds) {
      const c = get(id, CablePathComponent), n = c.jointEntities.length;
      const data = new Float64Array(H + (n + 1) * L + n * J);
      const machine = get(id, ecs.MachineTagComponent)?.id ?? null;
      if (!machines.has(machine)) machines.set(machine, machines.size);
      data.set([n, id, c.stiffnessPerUnitLength, c.compliancePerUnitLength, c.dampingPerUnitLength, c.touchesNothing ? -1 : 0, c.cableHalfWidth, c.totalRestLength, machines.get(machine)]);
      for (let li = 0; li <= n; li++) {
        const j = n ? get(c.jointEntities[li === n ? n - 1 : li], CableJointComponent) : null;
        const entity = j ? (li === n ? j.entityB : j.entityA) : null;
        const knot = get(entity, ecs.HybridKnotAngleComponent);
        // The generated default angle assumes unloaded storage. Let Rust derive a new
        // knot from geometric occupancy once it initializes the preloaded winding.
        const copyDefault = knot && !(c.initialStorageTension > 0) && !Number.isFinite(knot.pathAngles?.[id])
          && Number.isFinite(knot.pathAngles?.__default__)
          && Object.keys(knot.pathAngles).every(k => k === '__default__');
        data.set([kinds.indexOf(c.linkTypes[li]), +Boolean(c.cw[li]), c.stored[li],
          knot?.pathAngles?.[id] ?? (copyDefault ? knot.pathAngles.__default__ : NaN), copyDefault ? 2 : 0], H + li * L);
      }
      for (let i = 0; i < n; i++) {
        const jointId = c.jointEntities[i], j = get(jointId, CableJointComponent), o = H + (n + 1) * L + i * J;
        if (!this.index.has(j.entityA) || !this.index.has(j.entityB)) throw new Error(`Missing cable endpoint for joint ${jointId}`);
        data.set([jointId, this.index.get(j.entityA), this.index.get(j.entityB), j.restLength], o);
        putV(data, o + 4, j.attachmentPointA_world); putV(data, o + 7, j.attachmentPointB_world);
      }
      paths.push(data.length, ...data);
    }
    this.transport.create(bodies, new Float64Array(paths), this.pathIds.length);
    if (this.transport.importSpoolState) {
      for (const [p, id] of this.pathIds.entries()) {
        const path = get(id, CablePathComponent);
        if (path?.spoolHistory?.length) {
          const buf = path.spoolHistory instanceof Float64Array
            ? path.spoolHistory : Float64Array.from(path.spoolHistory);
          if (!this.transport.importSpoolState(p, buf)) {
            throw new Error(`Invalid or corrupted spoolHistory for cable path entity ${id}`);
          }
        }
      }
    }
    this.applyCableSpoolParams(world);
    this.entityRegion = this.region(this.transport.entities(), () => this.transport.entities());
    this.optionsRegion = this.region(this.transport.options(), () => this.transport.options());
    this.bindingRegion = this.entityRegion;
    this.bindEntities(); this.syncPaths(world);
    if (goesOn) this._resumePrint(print, printSent?.count ?? 0, lineBed === (world.resources.partBounds ?? null) ? printDue : 0);
    this.topologyVersion = 0;
    this.revision = world.structureVersion; this.dirty = false;
  }
  bindEntities() {
    for (const [i, c] of this.entityObjects.entries()) {
      const o = i * E;
      for (const [key, field, offset] of [['position', 'pos', 0], ['orientation', 'quaternion', 3],
        ['prevPosition', 'pos', 7], ['prevOrientation', 'quaternion', 10], ['member', 'localPosition', 14],
        ['member', 'localOrientation', 17], ['velocity', 'vel', 69], ['angular', 'omega', 72],
        ['spool', 'axisLocal', 76], ['spool', 'referenceOrientation', 79], ['body', 'syncedPosition', 83],
        ['body', 'syncedOrientation', 86], ['link', 'prevCableAttachmentTimePos', 90],
        ['link', 'prevCableAttachmentTimeOrientation', 93], ['link', 'prevCableAttachmentTimeLocalOrientation', 97],
        ['link', 'cablePlaneNormal', 101], ['link', 'cablePlaneNormalLocal', 44], ['encoder', 'axis', 121]]) {
        if (c[key]) this.vector(c[key], field, o + offset);
      }
      for (const [key, field, offset] of [['encoder', 'angle', 66], ['radius', 'radius', 104], ['friction', 'mu', 105],
        ['bearing', 'torque', 137], ['member', 'physicalMass', 106], ['mass', 'mass', 124]]) if (c[key]) this.bind(c[key], field, o + offset, null,
          field === 'physicalMass' ? x => Number.isNaN(x) ? null : x : x => x, x => x ?? NaN);
      if (c.inertia) for (let r = 0; r < 3; r++) for (let col = 0; col < 3; col++) {
        this.bind(c.inertia.inertiaTensor[r], col, o + 25 + r * 3 + col);
        this.bind(c.inertia.invInertiaTensor[r], col, o + 34 + r * 3 + col);
      }
      if (c.motor) {
        const fields = ['commandedAngle', 'deltaAngle', 'holdingTorque', 'numPolePairs', 'dampingCoeff', 'maxSpeedRad',
          'closedLoop', 'targetTorque', 'windageCoeff', 'coulombFriction', 'stictionTorque', 'stictionSpeed', 'coggingTorque', 'coggingFreq'];
        fields.forEach((key, j) => this.bind(c.motor, key, o + 107 + j, null,
          key === 'closedLoop' ? Boolean : j >= 8 ? x => Number.isNaN(x) ? undefined : x : x => x,
          key === 'closedLoop' ? Number : j >= 8 ? x => x ?? NaN : x => x));
        this.bind(c.motor, 'torqueMode', o + 57, null, Boolean, Number);
        this.bind(c.motor, 'missedSteps', o + 125); this.bind(c.motor, 'currentMissedSteps', o + 126);
        this.bind(c.motor, 'missedStepEncoderOffset', o + 127, null, x => Number.isNaN(x) ? null : x, x => x ?? NaN);
        this.bind(c.motor, 'servoIntegralTorque', o + 130); this.bind(c.motor, 'servoError', o + 132);
        this.bind(c.motor, 'servoEngaged', o + 136, null, Boolean, Number);
        this.bind(c.motor, 'driveTorque', o + 134);
        ['driveCurrent', 'phaseResistance', 'phaseInductance', 'supplyVoltage', 'coreLossResistance',
          'windingCurrentA', 'windingCurrentB', ...SERVO_KEYS].forEach((key, j) => this.bind(c.motor, key, o + 160 + j,
          null, x => Number.isNaN(x) ? undefined : x, x => x ?? NaN));
        this.bind(c.motor, 'servoTorque', o + 179);
      }
    }
  }
  syncPaths(world) {
    this.regions = [this.entityRegion, this.optionsRegion];
    this.pathShapes = [];
    this.pathIndices = new WeakMap();
    for (const [p, id] of this.pathIds.entries()) {
      const group = `path:${id}`;
      this.unbind(group, false); this.refreshMemory();
      const region = this.region(this.transport.path(p), () => this.transport.path(p));
      this.bindingRegion = region;
      const data = region.data, o = 0, n = data[o];
      const path = world.getComponent(id, CablePathComponent), oldJoints = path.jointEntities;
      this.pathIndices.set(path, p);
      const newJoints = Array.from({ length: n }, (_, i) => data[o + H + (n + 1) * L + i * J]);
      for (const removed of oldJoints) if (!newJoints.includes(removed)) world.destroyEntity(removed);
      path.jointEntities = newJoints;
      path.linkTypes = Array.from({ length: n + 1 }, (_, i) => kinds[data[o + H + i * L]]);
      path.cw = Array.from({ length: n + 1 }, (_, i) => Boolean(data[o + H + i * L + 1]));
      path.stored = Array.from({ length: n + 1 }, (_, i) => data[o + H + i * L + 2]);
      this.pathShapes.push({ path, arrays: [path.jointEntities, path.linkTypes, path.cw, path.stored], count: n });
      for (const [slot, key] of [[2, 'stiffnessPerUnitLength'], [3, 'compliancePerUnitLength'], [4, 'dampingPerUnitLength'], [6, 'cableHalfWidth'], [7, 'totalRestLength']]) this.bind(path, key, o + slot, group);
      for (let li = 0; li <= n; li++) {
        this.bind(path.linkTypes, li, o + H + li * L, group, x => kinds[x], x => kinds.indexOf(x));
        this.bind(path.cw, li, o + H + li * L + 1, group, Boolean, Number);
        this.bind(path.stored, li, o + H + li * L + 2, group);
      }
      for (let i = 0; i < n; i++) {
        const jo = o + H + (n + 1) * L + i * J, jointId = newJoints[i];
        if (!world.entities.has(jointId)) {
          world.entities.set(jointId, new Set()); world.nextEntityId = Math.max(world.nextEntityId, jointId + 1);
          world.addComponent(jointId, new CableJointComponent(this.ids[data[jo + 1]], this.ids[data[jo + 2]],
            data[jo + 3], new ecs.PositionComponent(...data.slice(jo + 4, jo + 7)).pos,
            new ecs.PositionComponent(...data.slice(jo + 7, jo + 10)).pos));
          const machine = world.getComponent(id, ecs.MachineTagComponent);
          if (machine) world.addComponent(jointId, new ecs.MachineTagComponent(machine.id));
        }
        const joint = world.getComponent(jointId, CableJointComponent);
        for (const [side, key] of ['entityA', 'entityB'].entries()) this.bind(joint, key, jo + 1 + side, group, x => this.ids[x], x => {
          if (!this.index.has(x)) { this.invalidate(); joint[key] = x; return NaN; }
          return this.index.get(x);
        });
        this.bind(joint, 'restLength', jo + 3, group); this.bind(joint, 'constraintLambda', jo + 10, group);
        this.bind(joint, 'constraintForceMagnitude', jo + 11, group); this.bind(joint, 'transferredConstraintForceMagnitude', jo + 12, group);
        // Recreate detached vectors after a topology change invalidates offsets.
        joint.attachmentPointA_world = new ecs.PositionComponent(...data.slice(jo + 4, jo + 7)).pos;
        joint.attachmentPointB_world = new ecs.PositionComponent(...data.slice(jo + 7, jo + 10)).pos;
        joint.constraintForce = new ecs.PositionComponent(...data.slice(jo + 13, jo + 16)).pos;
        this.vector(joint, 'attachmentPointA_world', jo + 4, group); this.vector(joint, 'attachmentPointB_world', jo + 7, group);
        this.vector(joint, 'constraintForce', jo + 13, group);
      }
      for (const li of [0, n]) {
        if (!n || !Number.isFinite(data[o + H + li * L + 3]) || data[o + H + li * L + 4] === 2) continue;
        const joint = world.getComponent(newJoints[li === 0 ? 0 : n - 1], CableJointComponent);
        const entity = li === 0 ? joint.entityA : joint.entityB;
        let knot = world.getComponent(entity, ecs.HybridKnotAngleComponent);
        if (!knot) { knot = new ecs.HybridKnotAngleComponent(data[o + H + li * L + 3]); world.addComponent(entity, knot); }
        if (data[o + H + li * L + 4]) knot.angle = data[o + H + li * L + 3];
        data[o + H + li * L + 4] = 0;
        this.bind(knot.pathAngles, id, o + H + li * L + 3, group);
      }
    }
  }
  _prepareStepOptions(world) {
    let shapeChanged = false;
    const shapes = this.pathShapes;
    if (shapes) {
      for (let i = 0; i < shapes.length; i++) {
        const shape = shapes[i];
        const { path, arrays, count } = shape;
        if (path.jointEntities !== arrays[0] || path.jointEntities.length !== count
            || path.linkTypes !== arrays[1] || path.linkTypes.length !== count + 1
            || path.cw !== arrays[2] || path.cw.length !== count + 1
            || path.stored !== arrays[3] || path.stored.length !== count + 1) { shapeChanged = true; break; }
      }
    }
    if (this.world !== world || this.revision !== world.structureVersion || this.dirty || shapeChanged) this.prepare(world);
    this.refreshMemory();
    const data = this.optionsRegion.data;
    const res = world.resources;
    const g = res.gravity;
    if (g) { data[0] = g.x; data[1] = g.y; data[2] = g.z; } else { data[0] = 0; data[1] = 0; data[2] = 0; }
    let hystFrac = 0, hystRec = 0;
    if (this.pathShapes) {
      for (let i = 0; i < this.pathShapes.length; i++) {
        const path = this.pathShapes[i].path;
        const f = path.hysteresisFraction;
        if (Number.isFinite(f) && f > hystFrac) {
          hystFrac = f;
          hystRec = Number.isFinite(path.hysteresisRecoveryTime) ? Math.max(0, path.hysteresisRecoveryTime) : 0;
        }
      }
    }
    data[3] = typeof res.enableLayering === 'boolean' ? +res.enableLayering : 1;
    data[4] = typeof res.layeringAttachmentUpdatePoints === 'boolean' ? +res.layeringAttachmentUpdatePoints : 1;
    data[5] = typeof res.layeringClampJointRestLength === 'boolean' ? +res.layeringClampJointRestLength : 1;
    data[6] = typeof res.layeringMergeJoints === 'boolean' ? +res.layeringMergeJoints : 0;
    data[7] = typeof res.layeringSplitJoints === 'boolean' ? +res.layeringSplitJoints : 0;
    data[8] = typeof res.layeringHybridLinkStates === 'boolean' ? +res.layeringHybridLinkStates : 1;
    data[9] = -1; // reserved: a grabbed body stays dynamic
    data[10] = world.nextEntityId;
    data[11] = hystFrac;
    data[12] = hystRec;
    data[13] = Number.isFinite(res.openLoopStepperHoldingTorqueScale) ? res.openLoopStepperHoldingTorqueScale : 1;
    data[14] = typeof res.closedLoopMotorsEnabled === 'boolean' ? +res.closedLoopMotorsEnabled : 0;
    data[15] = res.dt ?? -1;
    data[20] = closedLoopServoSpeedup(res);
    const dpn = res.defaultPlaneNormal;
    if (dpn) { data[16] = dpn.x; data[17] = dpn.y; data[18] = dpn.z; } else { data[16] = 0; data[17] = 0; data[18] = 1; }
    this.applyCableSpoolParams(world);
  }
  _ensureLazyResources(world) {
    if (this._lazyResourcesInstalled) return;
    // Maps are observations, assembled lazily when explicitly requested.
    for (const [key, slot, mask] of [['torqueModeCableLoadTorques', 59, 1], ['torqueModeCableLoadStiffnesses', 60, 2], ['torqueModeCableLoadDampings', 58, 4]]) {
      if (!Object.getOwnPropertyDescriptor(world.resources, key)?.get) {
        let version = -1, map;
        Object.defineProperty(world.resources, key, {
          configurable: true, enumerable: true, get: () => {
            if (version !== this.observationVersion) {
              this.refreshMemory(); map = new Map(this.ids.flatMap((id, i) => {
                const e = i * E, entities = this.entityRegion.data; return (entities[e + 68] & mask) ? [[id, entities[e + slot]]] : [];
              })); version = this.observationVersion;
            }
            return map;
          }, set: value => {
            Object.defineProperty(world.resources, key, { configurable: true, enumerable: true, writable: true, value });
          },
        });
      }
    }
    this._lazyResourcesInstalled = true;
  }
  // Whether the tools and probes of `contact` feel anything, in the entity
  // records. Each step switches on the tools itself.
  _writeContact(contact, on) {
    const data = this.entityRegion.data;
    for (const tool of on ? [] : contact?.tools.values() ?? []) {
      const index = this.index.get(tool.body);
      if (index != null) {
        data[index * E + CONTACT_LAYOUT.NOZZLE_ACTIVE] = 0;
        data[index * E + CONTACT_LAYOUT.CONTACT_FRICTION] = 0;
      }
    }
    const bedFriction = Number.isFinite(contact?.bedFriction) ? contact.bedFriction : 0.2;
    for (const [id, radius] of contact?.bedProbes ?? []) {
      const index = this.index.get(id);
      if (index != null) {
        data[index * E + CONTACT_LAYOUT.BED_RADIUS] = on ? radius : 0;
        data[index * E + CONTACT_LAYOUT.CONTACT_FRICTION] = on ? bedFriction : 0;
      }
    }
  }
  _syncActiveContact(contact) {
    if (contact === this.activeContact) return;
    for (const tool of this.activeContact?.tools.values() ?? []) {
      tool.bedN = tool.materialN = 0;
      tool.hit = tool.previousTip = undefined;
    }
    this._writeContact(this.activeContact, false);
    this._writeContact(contact, true);
    this.activeContact = contact;
  }
  _touchable(world) { return world.resources.collisionsEnabled === false ? null : world.resources.printContact; }
  // Lines touch the bed and the print when tools do. The engine finds and holds the
  // contacts itself (line_contact.rs), so this only has to tell it of them. `lineBed`
  // is the bounds of the part the bed is made for, or undefined without a bed.
  _syncLineContact(world, contact) {
    const bounds = contact ? world.resources.partBounds ?? null : undefined;
    if (bounds === this.lineBed) return;
    this.lineBed = bounds;
    this.printDue = 0;
    this.bendsRead = null;
    const { x, y } = contact ? bedSize(bounds) : { x: 0, y: 0 };
    this.transport.setLineContact?.(contact ? x / 2 + LINE_RADIUS : 0, contact ? y / 2 + LINE_RADIUS : 0, LINE_RADIUS, LINE_FRICTION);
  }
  // Before a step in which lines touch things.
  _syncPrint(world) {
    if (this.printDue > 0 && !this.print?.replaced) return;
    if (!this.print?.extruder || this.print.replaced) this.print = printOn(world);
    const { print, printSent } = this, [x0, y0, x1, y1, top] = print.glance();
    const near = top > 0 && this.transport.linesInside?.(x0 - BESIDE, y0 - BESIDE, x1 + BESIDE, y1 + BESIDE, top + ABOVE);
    this.printDue = near ? PRINT_STEPS : LOOK_STEPS;
    if (near || (printSent && printSent.relief !== print)) this._sendPrint(print.follow());
  }
  // Brings a print in the engine up to the first `count` raises of this one:
  // the solver's, or the one shown.
  _sendPrint(relief, shown = false, count = relief.count) {
    const { transport } = this, key = shown ? 'printShown' : 'printSent', sent = this[key], known = sent?.relief === relief;
    if (!transport.raisePrint) return;
    if (sent && !known) transport.clearPrint(shown);
    const from = known ? sent.count : 0;
    if (count > from) {
      transport.raisePrint(relief.since(from, count), shown);
      this.refreshMemory();
    }
    if (!known || count > from) this[key] = { relief, count };
  }
  // The whole print, and how many steps are left until the solver looks at it.
  _savePrint() {
    if (!this.world.resources.printContact) return undefined;
    const relief = printRelief(this.world), count = this.printSent?.relief === relief ? this.printSent.count : 0;
    return { ...savePrint(relief, count), due: this.lineBed === undefined || this.print?.replaced ? 0 : this.printDue };
  }
  // Goes on from where another engine had the first `count` raises of this print.
  _resumePrint(relief, count, due) {
    this._syncLineContact(this.world, this._touchable(this.world));
    if (this.printSent) this.transport.clearPrint(false);
    if (this.printShown) this.transport.clearPrint(true);
    this.contactsRead = this.bendsRead = this.printSent = this.printShown = null;
    this.print = relief;
    if (this.lineBed === undefined) return;
    this.printDue = due;
    if (count > 0) this._sendPrint(relief, false, count);
  }
  // Where the solver bends free spans over things they touch: by joint, the
  // points in order from end A to end B as flat xyz. Never changed afterwards.
  lineContacts() { return this._readLineContacts().bends; }
  // The tension at end A and at end B of the same spans. The joint itself
  // holds the largest one along the span.
  lineTensions() { return this._readLineContacts().tensions; }
  _readLineContacts() {
    if (!this.world || this.lineBed === undefined) return NO_CONTACTS;
    if (this.contactsRead?.version !== this.observationVersion) {
      this.contactsRead = { version: this.observationVersion, ...this._decodeBends(this.transport.lineContacts?.() ?? []) };
    }
    return this.contactsRead;
  }
  _decodeBends(values) {
    const bends = new Map(), tensions = new Map();
    for (let i = 0; i < values.length; i += 7) {
      const [path, segment, x, y, z, before, after] = values.subarray(i, i + 7);
      const joint = this.pathShapes[path].path.jointEntities[segment];
      if (!bends.has(joint)) { bends.set(joint, []); tensions.set(joint, [before, after]); }
      bends.get(joint).push(x, y, z);
      tensions.get(joint)[1] = after;
    }
    return { bends, tensions };
  }
  // Like lineContacts, for pictures: where lines bend over the bed and the
  // print as they are now, also when they touch nothing in the solver. It costs
  // nothing until asked for, and changes no physics.
  lineBends() {
    const { world, observationVersion: version, transport } = this;
    if (!world || !transport.lineBends) return NO_CONTACTS.bends;
    const bounds = world.resources.partBounds ?? null, relief = printRelief(world), { count } = relief, last = this.bendsRead;
    if (last?.version === version && last.bounds === bounds && last.relief === relief && last.count === count) return last.bends;
    if (this.lineBed === undefined && (!last || last.bounds !== bounds)) {
      const { x, y } = bedSize(bounds);
      if (!last) transport.showLineContact(0, 0, 0, 0);
      transport.showLineContact(x / 2 + LINE_RADIUS, y / 2 + LINE_RADIUS, LINE_RADIUS, LINE_FRICTION);
    }
    this._sendPrint(relief, true);
    const { bends } = this._decodeBends(transport.lineBends());
    this.refreshMemory();
    this.bendsRead = { version, bounds, relief, count, bends };
    return bends;
  }
  stepPhysics(world, dt) {
    this._prepareStepOptions(world);
    // Optional tool rows use the contact slots of the packed entity (layout.rs).
    const model = world.resources.printContact;
    const contact = this._touchable(world);
    this._syncActiveContact(contact);
    this._syncLineContact(world, contact);
    if (contact) {
      this._syncPrint(world);
      this.printDue -= 1;
      contact.prepare(dt);
      this.optionsRegion.data[19] = contact.bedFriction;
      const data = this.entityRegion.data;
      for (const tool of contact.tools.values()) {
        const index = this.index.get(tool.body);
        if (index == null) continue;
        const o = index * E;
        data[o + CONTACT_LAYOUT.NOZZLE_ACTIVE] = tool.face;
        data[o + CONTACT_LAYOUT.TIP_LOCAL] = tool.local.x;
        data[o + CONTACT_LAYOUT.TIP_LOCAL + 1] = tool.local.y;
        data[o + CONTACT_LAYOUT.TIP_LOCAL + 2] = tool.local.z;
        data[o + CONTACT_LAYOUT.MATERIAL_TOP] = tool.top;
        data[o + CONTACT_LAYOUT.MATERIAL_COMPLIANCE] = tool.compliance;
        data[o + CONTACT_LAYOUT.BACKING_TOP] = tool.base;
        data[o + CONTACT_LAYOUT.BACKING_COMPLIANCE] = tool.backingCompliance;
        data[o + CONTACT_LAYOUT.CONTACT_FRICTION] = Number.isFinite(tool.friction) ? tool.friction : 0.2;
      }
    }
    const topology = this.transport.step(dt);
    this.observationVersion = (this.observationVersion ?? 0) + 1;
    this.refreshMemory();
    if (contact) {
      for (const tool of contact.tools.values()) {
        const index = this.index.get(tool.body);
        if (index == null) continue;
        const o = index * E;
        tool.bedN = this.entityRegion.data[o + CONTACT_LAYOUT.BED_FORCE];
        tool.materialN = this.entityRegion.data[o + CONTACT_LAYOUT.MATERIAL_FORCE];
      }
    }
    model?.advance(dt);
    if (topology !== this.topologyVersion) {
      this.syncPaths(world); this.topologyVersion = topology; this.revision = world.structureVersion;
      world.nextEntityId = Math.max(world.nextEntityId, this.optionsRegion.data[10]);
    }
    world.resources.cableHybridTransitionStep = (world.resources.cableHybridTransitionStep ?? 0) + 1;
    this._ensureLazyResources(world);
  }
  stepBatch(world, dt, count) {
    if (count <= 0) return 0;
    const model = world.resources.printContact;
    const contact = this._touchable(world);
    const contactActive = Boolean(contact && (contact.tools.size > 0 || contact.bedProbes.size > 0));
    if (count === 1 || contactActive || !this.transport.stepMany) {
      for (let i = 0; i < count; i++) this.stepPhysics(world, dt);
      return count;
    }
    let remaining = count;
    let totalDone = 0;
    while (remaining > 0) {
      this._prepareStepOptions(world);
      if (this.activeContact) this._syncActiveContact(null);
      this._syncLineContact(world, contact);
      if (contact) this._syncPrint(world);
      const batchResult = this.transport.stepMany(dt, contact ? Math.min(remaining, this.printDue) : remaining);
      if (!batchResult) {
        for (let i = 0; i < remaining; i++) this.stepPhysics(world, dt);
        return totalDone + remaining;
      }
      const { steps, topology } = batchResult;
      totalDone += steps;
      this.printDue -= steps;
      remaining -= steps;
      this.observationVersion = (this.observationVersion ?? 0) + steps;
      this.refreshMemory();
      model?.advance(dt * steps);
      if (topology !== this.topologyVersion) {
        this.syncPaths(world); this.topologyVersion = topology; this.revision = world.structureVersion;
        world.nextEntityId = Math.max(world.nextEntityId, this.optionsRegion.data[10]);
      }
      world.resources.cableHybridTransitionStep = (world.resources.cableHybridTransitionStep ?? 0) + steps;
      if (steps === 0) break;
    }
    this._ensureLazyResources(world);
    return totalDone;
  }
}

export class RustPhysicsSystem {
  runInPause = false;
  constructor(backend) { this.backend = backend; }
  update(world, dt) { this.backend.stepPhysics(world, dt); }
}
