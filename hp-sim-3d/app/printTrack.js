import { PositionComponent, OrientationComponent } from '../../src/js/cable_joints_3d/ecs.js';
import {
  CableJointComponent, CablePathComponent, CableLinkComponent, cableGeometricStoredLength,
} from '../../src/js/cable_joints_3d/cable_joints_core.js';
import { ExtruderComponent } from './hangprinter_extruder.js';
import { StepperMotorComponent } from './hangprinter_stepper_motor.js';

// A grab adds a temporary pointer, joint and path. The sampled poses of the
// machine already include their effect, even if the grab outlasts the job.
function machineIds(world) {
  const ids = new Set(world.entities.keys());
  for (const { grabSpring } of world.systems) {
    if (!grabSpring) continue;
    ids.delete(grabSpring.ptrE);
    ids.delete(grabSpring.jointE);
    ids.delete(grabSpring.pathE);
  }
  return ids;
}

// A recording owns only display data. Static topology and the append-only
// extrusion list stay in the current scene. Never seek the solver itself.
export class PrintTrack {
  constructor(world, budget = 112 * 1024 * 1024) {
    this.world = world;
    this.structureVersion = world.structureVersion;
    this.stopped = false;
    this.frames = [];
    this.interval = .04;
    const copies = new Map(), bindings = [];
    const snapshotIds = machineIds(world);
    // Bindings retain component instances. Check their identity only on edits.
    const layout = new Map();
    for (const id of snapshotIds) {
      layout.set(id, Array.from(world.entities.get(id), type => [type, world.getComponent(id,type)]));
    }
    this.layoutMatches = () => {
      const ids = machineIds(world);
      if (ids.size !== layout.size) return false;
      for (const [id, components] of layout) {
        if (!ids.has(id) || world.entities.get(id).size !== components.length) return false;
        if (components.some(([type, src]) => world.getComponent(id,type) !== src)) return false;
      }
      return true;
    };
    this.display = {
      structureVersion: world.structureVersion,
      query: types => world.query(types).filter(id => snapshotIds.has(id)),
      getComponent: (id, type) => copies.get(type)?.get(id) ?? world.getComponent(id,type),
      getResource: key => key === 'cableSolverBackend' ? this.backend : key === 'researchClock' ? this.clock
        : key === 'collisionsEnabled' ? this.collisions : world.getResource(key),
      visibleExtrusions: 0,
    };
    this.clock = { time: 0 }; // Of the frame on display
    const occupancy = new Map();
    const none = new Map();
    this.backend = {
      spoolGeomStored: (path, i) => occupancy.get(path)?.[i],
      lineContacts: () => this.contacts ?? none,
      lineBends: () => this.bends ?? none,
    };

    // Compile the layout once per scene. Read each vector via its owner,
    // since the tool and solver can replace vectors between steps.
    const scalar = (src, dst, key) => bindings.push([() => src[key], x => { dst[key] = x; }]);
    const vector = (src, dst, key, fields = 'xyz') => {
      if (!src[key]) return;
      const out = dst[key] = src[key].clone();
      for (const k of fields) bindings.push([() => src[key][k], x => { out[k] = x; }]);
    };
    const bind = (type, setup) => {
      const byId = new Map();
      copies.set(type, byId);
      for (const id of this.display.query([type])) {
        const src = world.getComponent(id,type);
        const dst = { ...src };
        byId.set(id,dst);
        setup(src,dst);
      }
    };
    bind(PositionComponent, (s,d) => vector(s,d,'pos'));
    bind(OrientationComponent, (s,d) => vector(s,d,'quaternion','xyzw'));
    bind(CableLinkComponent, (s,d) => vector(s,d,'cablePlaneNormal'));
    bind(CableJointComponent, (s,d) => {
      vector(s,d,'attachmentPointA_world');
      vector(s,d,'attachmentPointB_world');
      scalar(s,d,'restLength');
      scalar(s,d,'constraintForceMagnitude');
      scalar(s,d,'transferredConstraintForceMagnitude');
    });
    bind(CablePathComponent, (s,d) => {
      d.stored = s.stored.slice();
      const lengths = [];
      occupancy.set(d,lengths);
      for (let i=0; i<s.stored.length; ++i) {
        bindings.push([() => s.stored[i], x => { d.stored[i] = x; }]);
        if (s.linkTypes[i] === 'hybrid') {
          bindings.push([() => cableGeometricStoredLength(world,s,i), x => { lengths[i] = x; }]);
        }
      }
    });
    // What the motors sound like.
    bind(StepperMotorComponent, (s,d) => {
      for (const key of ['commandedAngle','deltaAngle','driveTorque','missedSteps']) scalar(s,d,key);
    });
    bind(ExtruderComponent, (s,d) => {
      this.extruder = s;
      for (const key of ['tipPos','coldEndPos','centerPos','effectorCenterPos']) vector(s,d,key);
      for (const key of ['machineTips','machineColdEnds','machineCenters','machineEffectorCenters']) {
        d[key] = {};
        for (const id of Object.keys(s[key])) {
          const out = d[key][id] = s[key][id].clone();
          for (const k of 'xyz') bindings.push([() => s[key][id][k], x => { out[k] = x; }]);
        }
      }
    });
    this.bindings = bindings;
    this.limit = Math.max(4, Math.floor(budget / (4*bindings.length + 128)));
    this.capture(world.getResource?.('researchClock')?.time ?? 0);
  }

  capture(time, final = false) {
    if (this.stopped) return;
    if (this.world.structureVersion !== this.structureVersion) {
      if (!this.layoutMatches()) {
        this.stopped = true;
        this.onInvalidated?.();
        return;
      }
      this.structureVersion = this.world.structureVersion;
    }
    const previous = this.frames.at(-1);
    if (previous && (time <= previous.time || (!final && time - previous.time < this.interval - 1e-8))) return;
    if (this.frames.length >= this.limit) {
      // Preserve the entire time span on long jobs by halving sample density.
      this.frames = this.frames.filter((_,i) => i % 2 === 0);
      this.interval *= 2;
      const kept = this.frames.at(-1);
      if (kept && !final && time - kept.time < this.interval - 1e-8) return;
    }
    const data = new Float32Array(this.bindings.length);
    for (let i=0; i<data.length; ++i) data[i] = this.bindings[i][0]();
    // Where lines bend over things, in the solver and in pictures. Usually nowhere.
    const backend = this.world.getResource?.('cableSolverBackend');
    const [contacts, bends] = [backend?.lineContacts?.(), backend?.lineBends?.()].map(map => (map?.size ? map : null));
    this.frames.push({ time, data, count: this.extruder?.extrusions.length ?? 0, contacts, bends,
      collisions: this.world.getResource?.('collisionsEnabled') });
  }

  seek(index) {
    const { time, data, count, contacts, bends, collisions } = this.frames[index];
    Object.assign(this, { contacts, bends, collisions });
    this.clock.time = time;
    for (let i=0; i<data.length; ++i) this.bindings[i][1](data[i]);
    this.display.visibleExtrusions = count;
    return this.display;
  }
}
