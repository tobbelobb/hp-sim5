import fs from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import {
  EncoderComponent, PositionComponent, RigidBodyComponent, SceneEntityInfoComponent,
} from '../../../src/js/cable_joints_3d/ecs.js';
import {
  CablePathComponent, CableJointComponent,
} from '../../../src/js/cable_joints_3d/cable_joints_core.js';

const scene = fs.readFileSync(process.argv[2], 'utf8');
const { world, remote, dt } = createHeadlessWorld(scene, {
  physicsSubsteps: 1, lineLayeringEnabled: false, closedLoopMotorsEnabled: true, solverIterations: 20,
});
const axes = ['A', 'B', 'C', 'D', 'I'];
const targetDeg = [-1539.57, 208.57, 1603.915, 180.425, 0.01];
const rampSteps = 15000;
const pathIds = world.query([CablePathComponent]);
const bodyId = world.query([RigidBodyComponent])[0];
const name = id => world.getComponent(id, SceneEntityInfoComponent)?.name;

function sample(at, sensorTorqueNm) {
  const pos = world.getComponent(bodyId, PositionComponent).pos;
  const anglesDeg = axes.map(axis =>
    world.getComponent(remote.axisToEntity[axis][0], EncoderComponent).angle * 180 / Math.PI);
  const sensorPaths = pathIds.map(id => world.getComponent(id, CablePathComponent).jointEntities)
    .map(ids => ids.map(id => world.getComponent(id, CableJointComponent)))
    .filter(joints => name(joints[0].entityA) === 'SpoolD')
    .map(joints => joints.map(joint => ({
      end: name(joint.entityB),
      forceN: joint.constraintForceMagnitude,
      spanM: joint.attachmentPointA_world.distanceTo(joint.attachmentPointB_world),
      restM: joint.restLength,
    })));
  return { at, sensorTorqueNm, positionM: [pos.x, pos.y, pos.z], anglesDeg, sensorPaths };
}

function step(count) {
  for (let i = 0; i < count; i++) world.update(dt);
}

function setForces(sensorTorqueNm) {
  remote.addCommand({
    type: 'Frame',
    commands: axes.map(axis => axis === 'C' || axis === 'D'
      ? { type: 'SetTorqueMode', axis, torqueNm: axis === 'C' ? -0.125502 : sensorTorqueNm }
      : { type: 'SetPositionMode', axis }),
  });
}

for (let i = 1; i <= rampSteps; i++) {
  const targets = axes.map((axis, k) => [axis, targetDeg[k] * Math.PI / 180 * i / rampSteps]);
  remote.addCommand({ type: 'Move', ...Object.fromEntries(targets) });
  world.update(dt);
}
setForces(-0.335903);
step(1500);
const samples = [sample('baseline', -0.335903)];
setForces(-0.489085);
step(2);
samples.push(sample('rise +4 ms', -0.489085));
step(748);
samples.push(sample('rise settled', -0.489085));
setForces(-0.55);
step(750);
samples.push(sample('continuation settled', -0.55));
world.getResource('cableSolverBackend')?.dispose();
console.log(JSON.stringify(samples, null, 2));
