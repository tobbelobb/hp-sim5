// Run from the repository root. See report.md for scene generation and invocation.
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import { createHeadlessWorld } from '../../../../hp-sim-3d/app/headlessWorld.js';
import {
  EncoderComponent, PositionComponent, RigidBodyComponent, SceneEntityInfoComponent,
} from '../../../../src/js/cable_joints_3d/ecs.js';
import {
  CablePathComponent, CableJointComponent,
} from '../../../../src/js/cable_joints_3d/cable_joints_core.js';

const [sceneFile, pose, schedule] = process.argv.slice(2);
if (!['archive', 'shorter'].includes(pose) || !['single', 'split'].includes(schedule)) {
  throw new Error('Expected SCENE (archive|shorter) (single|split)');
}
const scene = fs.readFileSync(sceneFile, 'utf8');
const { world, remote, dt } = createHeadlessWorld(scene, {
  physicsSubsteps: 1, lineLayeringEnabled: false, closedLoopMotorsEnabled: true, solverIterations: 20,
});
const axes = ['A', 'B', 'C', 'D', 'I'];
const targetDeg = [-1539.57, 208.57, 1603.915, 180.425, 0.01].map(x => x * (pose === 'archive' ? 1 : 0.65));
const pathIds = world.query([CablePathComponent]);
const bodyId = world.query([RigidBodyComponent])[0];
const name = id => world.getComponent(id, SceneEntityInfoComponent)?.name;
const ropes = pathIds.map(id => world.getComponent(id, CablePathComponent).jointEntities)
  .map(ids => ids.map(id => world.getComponent(id, CableJointComponent)));
const sensorPaths = ropes.filter(joints => name(joints[0].entityA) === 'SpoolD');
if (sensorPaths.length !== 2 || sensorPaths.some(row => row.length !== 6)) {
  throw new Error('Unexpected D routing');
}
function sample(torque) {
  const pos = world.getComponent(bodyId, PositionComponent).pos;
  const anglesDeg = axes.map(axis =>
    world.getComponent(remote.axisToEntity[axis][0], EncoderComponent).angle * 180 / Math.PI);
  const paths = sensorPaths.map(joints => joints.map(joint => ({
    end: name(joint.entityB), forceN: joint.constraintForceMagnitude,
    spanM: joint.attachmentPointA_world.distanceTo(joint.attachmentPointB_world), restM: joint.restLength,
  })));
  const axisForces = axes.map(axis => ropes.filter(path => name(path[0].entityA) === 'Spool' + axis)
    .map(path => path.map(joint => joint.constraintForceMagnitude)));
  return { torque, anglesDeg, xyzM: [pos.x, pos.y, pos.z], paths, axisForces };
}

for (let i = 1; i <= 15000; i++) {
  const targets = axes.map((axis, k) => [axis, targetDeg[k] * Math.PI / 180 * i / 15000]);
  remote.addCommand({ type: 'Move', ...Object.fromEntries(targets) });
  world.update(dt);
}
const base = -0.335903, top = -0.489085;
const fractions = schedule === 'split' ? [0, 1 / 3, 2 / 3, 1, 0] : [0, 1, 0];
const samples = [];
for (const fraction of fractions) {
  const torque = base + fraction * (top - base);
  remote.addCommand({ type: 'Frame', commands: axes.map(axis => axis === 'C' || axis === 'D'
    ? { type: 'SetTorqueMode', axis, torqueNm: axis === 'C' ? -0.125502 : torque }
    : { type: 'SetPositionMode', axis }) });
  const steps = samples.length ? 750 : 1500;
  let before;
  for (let n = 1; n <= steps; n++) {
    world.update(dt);
    if (n === steps - 50) before = sample(torque).anglesDeg;
  }
  const row = sample(torque);
  row.last100msTravelDeg = row.anglesDeg.map((v, i) => v - before[i]);
  samples.push(row);
}
const artifact = world.getResource('physicsArtifact');
world.getResource('cableSolverBackend')?.dispose();
console.log(JSON.stringify({ sceneSha256: createHash('sha256').update(scene).digest('hex'),
  nativeSha256: artifact?.sha256 ?? artifact?.artifactSha256, dt, pose, schedule, targetDeg, samples }));
