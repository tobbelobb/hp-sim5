// Adapted from tests/benchmark/hp4_pretension.test.mjs. Record all values even
// when a numerical candidate fails a gate.
import fs from 'node:fs';
import { parseArgs } from 'node:util';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { NativePhysicsEngine } from '../../../src/js/cable_joints_3d/native_physics_engine.js';
import { PositionComponent, RigidBodyComponent, SceneEntityInfoComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { CablePathComponent, CableJointComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';

const { values, positionals: [artifact] } = parseArgs({allowPositionals:true, options:{iterations:{type:'string'}}});
const scene = fs.readFileSync('public/usd_scenes/hp4.usda', 'utf8');
const backend = new NativePhysicsEngine({addonPath:artifact});
const { world, remote, dt } = createHeadlessWorld(scene, {
  cableSolverBackend:backend, lineLayeringEnabled:false, closedLoopMotorsEnabled:true,
  solverIterations: values.iterations ? Number(values.iterations) : undefined,
});
try {
  const pos = () => world.getComponent(world.query([RigidBodyComponent])[0], PositionComponent).pos.clone();
  for (let step=0; step<500; step++) world.update(dt);
  const start = pos();
  const target = [-.56587,-.56587,-.56587,-.08332].map((x,i)=>x*[2,2,2,4][i]/30);
  remote.commands = Array.from({length:2500}, (_,step) => {
    const ramp = Math.min(1,(step+1)/500);
    return {type:'Move', ...Object.fromEntries(['A','B','C','D'].map((axis,i)=>[axis,target[i]*ramp]))};
  });
  const began = performance.now();
  for(let step=0;step<2500;step++) world.update(dt);
  const elapsedMs = performance.now()-began;
  const d=pos().subtract(start);
  const xyMm=Math.hypot(d.x,d.y)*1000, zMm=d.z*1000;
  let maxFractionalTensionError=0;
  const paths=world.query([CablePathComponent]).map(id=>{
    const route = world.getComponent(id,CablePathComponent);
    const name=world.getComponent(id,SceneEntityInfoComponent).name;
    const expected=name.startsWith('CablePathD')?.795:5;
    const measured=route.jointEntities.map(j=>world.getComponent(j,CableJointComponent).constraintForceMagnitude);
    maxFractionalTensionError=Math.max(maxFractionalTensionError,...measured.map(t=>Math.abs(t/expected-1)));
    return {name, expected, measured};
  });
  const passed=xyMm<.01 && Math.abs(zMm)<.02 && maxFractionalTensionError<.02 &&
    remote.getQueueLength()===0 && !world.getResource('errorState')?.hasError;
  console.log(JSON.stringify({artifact:backend.artifactInfo.sha256, iterations:values.iterations??10, dt, elapsedMs, passed,
    xyMm,zMm,maxFractionalTensionError,paths},null,2));
} finally { backend.dispose(); }
