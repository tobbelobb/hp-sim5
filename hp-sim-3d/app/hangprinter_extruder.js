import Vector3 from '../../src/js/cable_joints_3d/vector3.js';
import Quaternion from '../../src/js/cable_joints_3d/quaternion.js';
import { PositionComponent, MachineTagComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { SpoolTagComponent } from './hangprinter_spools.js';
import { getEntityWorldPosition } from '../../src/js/cable_joints_3d/rigid_bodies.js';

const EPS = 1e-12;

const isFiniteVec = (v) => Boolean(v) && Number.isFinite(v.x) && Number.isFinite(v.y) && Number.isFinite(v.z);

function chooseReferenceTriangle(points) {
  for (let i = 0; i < points.length - 2; i += 1) {
    if (!isFiniteVec(points[i])) continue;
    for (let j = i + 1; j < points.length - 1; j += 1) {
      if (!isFiniteVec(points[j])) continue;
      const edge = points[j].clone().subtract(points[i]);
      if (edge.lengthSq() <= EPS) continue;
      for (let k = j + 1; k < points.length; k += 1) {
        if (!isFiniteVec(points[k])) continue;
        if (edge.clone().cross(points[k].clone().subtract(points[i])).lengthSq() > EPS) return [i, j, k];
      }
    }
  }
  return null;
}

function buildOrthonormalFrame(a, b, c) {
  const x = b.clone().subtract(a);
  if (x.lengthSq() <= EPS) return null;
  x.normalize();
  const z = x.clone().cross(c.clone().subtract(a));
  if (z.lengthSq() <= EPS) return null;
  z.normalize();
  return [x, z.clone().cross(x).normalize(), z];
}

function quaternionFromRotationMatrix(m) {
  const [m00, m01, m02, m10, m11, m12, m20, m21, m22] = m;
  const trace = m00 + m11 + m22;
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    return new Quaternion((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s).normalize();
  }
  if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    return new Quaternion(0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s).normalize();
  }
  if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    return new Quaternion((m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s).normalize();
  }
  const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
  return new Quaternion((m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s).normalize();
}

export function estimateEffectorRotation(referenceOffsets, currentCenter, entityIds, world) {
  if (!Array.isArray(referenceOffsets) || referenceOffsets.length < 3 || !isFiniteVec(currentCenter)) {
    return new Quaternion();
  }
  const currentOffsets = entityIds.map((id) => {
    const pos = getEntityWorldPosition(world, id);
    return pos ? pos.clone().subtract(currentCenter) : null;
  });
  if (currentOffsets.length !== referenceOffsets.length || currentOffsets.some((o) => !isFiniteVec(o))) {
    return new Quaternion();
  }
  const triangle = chooseReferenceTriangle(referenceOffsets);
  if (!triangle) return new Quaternion();
  const [i, j, k] = triangle;
  const rest = buildOrthonormalFrame(referenceOffsets[i], referenceOffsets[j], referenceOffsets[k]);
  const curr = buildOrthonormalFrame(currentOffsets[i], currentOffsets[j], currentOffsets[k]);
  if (!rest || !curr) return new Quaternion();

  const axes = ['x', 'y', 'z'];
  const m = [];
  for (const r of axes) {
    for (const c of axes) {
      m.push(curr[0][r] * rest[0][c] + curr[1][r] * rest[1][c] + curr[2][r] * rest[2][c]);
    }
  }
  return quaternionFromRotationMatrix(m);
}

export class ExtruderComponent {
  constructor() {
    this.extrusions = [];
    this.effectorCenterPos = new Vector3(0.0, 0.0, 0.0);
    this.centerPos = new Vector3(0.0, 0.0, 0.0);
    this.tipPos = null;
    this.coldEndPos = null;
    this.machineEffectorCenters = {};
    this.machineCenters = {};
    this.machineTips = {};
    this.machineColdEnds = {};
    this.centerSources = {};
    this.centerSourceOffsets = {};
    this.centerOffsets = {};
    this.tipOffsets = {};
    this.coldEndOffsets = {};
  }
}

export class ExtruderSystem {
  update(world, dt) {
    const entity = world.query([ExtruderComponent])[0];
    const extruderComp = entity !== undefined ? world.getComponent(entity, ExtruderComponent) : null;
    if (!extruderComp) return;

    const spoolEntities = world.query([SpoolTagComponent, PositionComponent]);
    const spoolMachineId = (id) => world.getComponent(id, MachineTagComponent)?.id || 'default';
    let spoolSums = null;
    const getSpoolSums = () => {
      if (spoolSums) return spoolSums;
      const sumByMachine = {};
      const countByMachine = {};
      for (const id of spoolEntities) {
        const pos = getEntityWorldPosition(world, id);
        if (!pos) continue;
        const machineId = spoolMachineId(id);
        sumByMachine[machineId] = (sumByMachine[machineId] ?? new Vector3()).add(pos);
        countByMachine[machineId] = (countByMachine[machineId] ?? 0) + 1;
      }
      spoolSums = { sumByMachine, countByMachine };
      return spoolSums;
    };

    const obj = (v) => (v && typeof v === 'object' ? v : {});
    const centerSources = obj(extruderComp.centerSources);
    const centerOffsets = extruderComp.centerOffsets && typeof extruderComp.centerOffsets === 'object'
      ? extruderComp.centerOffsets
      : obj(extruderComp.extruderOffsets);
    const centerSourceOffsets = obj(extruderComp.centerSourceOffsets);
    const tipOffsets = obj(extruderComp.tipOffsets);
    const coldEndOffsets = obj(extruderComp.coldEndOffsets);

    const machineEffectorCenters = {};
    const machineCenters = {};
    const machineTips = {};
    const machineColdEnds = {};

    const recordMachinePose = (machineId, effectorCenter, rotation = null) => {
      const xform = (v) => (rotation ? rotation.transformVector(v) : v);
      machineEffectorCenters[machineId] = effectorCenter.clone();
      const rootPos = effectorCenter.clone();
      if (isFiniteVec(centerOffsets[machineId])) rootPos.add(xform(centerOffsets[machineId]));
      machineCenters[machineId] = rootPos;
      const tipPos = rootPos.clone();
      if (isFiniteVec(tipOffsets[machineId])) tipPos.add(xform(tipOffsets[machineId]));
      machineTips[machineId] = tipPos;
      if (isFiniteVec(coldEndOffsets[machineId])) {
        machineColdEnds[machineId] = rootPos.clone().add(xform(coldEndOffsets[machineId]));
      }
    };

    const averageEntities = (entityIds) => {
      if (!Array.isArray(entityIds) || entityIds.length === 0) return null;
      const sum = new Vector3();
      let count = 0;
      for (const id of entityIds) {
        const pos = getEntityWorldPosition(world, id);
        if (pos) { sum.add(pos); count += 1; }
      }
      return count > 0 ? sum.scale(1.0 / count) : null;
    };

    const sourceMachineIds = Object.keys(centerSources);
    for (const machineId of sourceMachineIds) {
      const entityIds = centerSources[machineId];
      let effectorCenter = averageEntities(entityIds);
      if (!effectorCenter) {
        const { sumByMachine, countByMachine } = getSpoolSums();
        if (sumByMachine[machineId] && countByMachine[machineId] > 0) {
          effectorCenter = sumByMachine[machineId].clone().scale(1.0 / countByMachine[machineId]);
        }
      }
      if (effectorCenter) {
        const rotation = estimateEffectorRotation(centerSourceOffsets[machineId], effectorCenter, entityIds, world);
        recordMachinePose(machineId, effectorCenter, rotation);
      }
    }

    if (sourceMachineIds.length === 0 || spoolEntities.some((id) => !machineCenters[spoolMachineId(id)])) {
      const { sumByMachine, countByMachine } = getSpoolSums();
      for (const machineId of Object.keys(sumByMachine)) {
        if (!machineCenters[machineId] && countByMachine[machineId] > 0) {
          recordMachinePose(machineId, sumByMachine[machineId].clone().scale(1.0 / countByMachine[machineId]));
        }
      }
    }

    const machineIds = Object.keys(machineCenters);
    if (machineIds.length > 0) {
      extruderComp.machineEffectorCenters = machineEffectorCenters;
      extruderComp.machineCenters = machineCenters;
      extruderComp.machineTips = machineTips;
      extruderComp.machineColdEnds = machineColdEnds;
      const chosenId = (sourceMachineIds.length > 0 ? sourceMachineIds : machineIds).find((id) => machineCenters[id]) || machineIds[0];
      extruderComp.effectorCenterPos = (machineEffectorCenters[chosenId] || machineCenters[chosenId]).clone();
      extruderComp.centerPos = machineCenters[chosenId].clone();
      extruderComp.tipPos = (machineTips[chosenId] || machineCenters[chosenId]).clone();
      extruderComp.coldEndPos = machineColdEnds[chosenId]?.clone?.() || null;
    }
  }
}
