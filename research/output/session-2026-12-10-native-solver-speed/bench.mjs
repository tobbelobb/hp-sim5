// Run from the repository root. See report.md for workload and timer boundaries.
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { createHash } from 'node:crypto';
import { parseArgs } from 'node:util';
import { findMachine } from '../../../machines/catalog.js';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { NativePhysicsEngine } from '../../../src/js/cable_joints_3d/native_physics_engine.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { parseRrfMotorAxisMapFromConfigText } from '../../../integrations/rrf/rrfFirmwareModel.js';
import { detectFileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount } from '../../../integrations/shared/scheduledCommands.js';

const { values: args } = parseArgs({options: {
  machine: {type:'string'}, artifact: {type:'string'}, steps: {type:'string', default:'4500'},
  iterations: {type:'string'}, probe: {type:'boolean'}, sample: {type:'boolean'},
  stress: {type:'boolean'},
}});
const n = Number(args.steps), machine = findMachine(args.machine);
const sha = data => createHash('sha256').update(data).digest('hex');
let scene = fs.readFileSync(machine.scene, 'utf8');
if (args.stress) {
  if (args.machine !== 'hp4') throw Error('Stress scene is defined for HP4 only');
  // Tighten one of the nine paths. Keep the asymmetry in both solvers'
  // inputs, including the scene bake. Lighten the three base corner masses.
  scene = scene.replace('cablePath:stiffnessPerUnitLength = 20000.0',
    'cablePath:stiffnessPerUnitLength = 20000000.0')
    .replaceAll('physics:mass = 0.0142', 'physics:mass = 0.000142');
}
let commands;
if (args.probe) {
  // Synthetic calibration-like encoder reversal with one motor on torque control.
  commands = Array.from({length: n}, (_, i) =>
    i === 0 ? {type:'SetTorqueMode', axis:'B', torqueNm:-0.04}
    : {type:'Move', A:0.14*Math.sin(i*.004), C:-0.06*Math.sin(i*.004)});
} else {
  const can = machine.compiled_commands['public/gcode/Hangprinter_logo6.gcode'].rrf;
  commands = await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(can)), detectFileFormat(can), {
    dt: .002, driverToAxis: parseRrfMotorAxisMapFromConfigText(fs.readFileSync(machine.rrf_config,'utf8')), maxSteps:n,
  });
}
if (scheduledStepCount(commands) !== n) throw Error('Wrong command prefix length');
const engine = new NativePhysicsEngine({addonPath:args.artifact});
const sim = createHeadlessWorld(scene,{cableSolverBackend:engine, physicsSubsteps:1,
  lineLayeringEnabled:machine.line_layering, closedLoopMotorsEnabled:!!args.probe,
  solverIterations: args.iterations ? Number(args.iterations) : args.probe ? 20 : undefined});
sim.remote.commands = structuredClone(commands);
const iters = sim.world.query([CablePathComponent]).map(id=>sim.world.getComponent(id,CablePathComponent).solverIterations);
const ticks = [], digest = createHash('sha256');
let wallMs=0, nativeMs=0;
const step = engine.transport.step;
engine.transport.step = dt => {
  const start = performance.now();
  const version = step(dt);
  nativeMs += performance.now() - start;
  return version;
};
function checkpoint(i) {
  for (const region of engine.regions) digest.update(Buffer.from(region.data.buffer,region.data.byteOffset,region.data.byteLength));
  if (!args.sample) return;
  const e = engine.entityRegion.data;
  const observation = {step:i, position_m:[], orientation:[], velocity_m_s:[], drive_Nm:[], cable_Nm:[], encoder_rad:[], force_N:[]};
  for(let o=0;o<e.length;o+=160) {
    if(e[o+75]&32) {
      observation.position_m.push(...e.slice(o,o+3)); observation.orientation.push(...e.slice(o+3,o+7));
      observation.velocity_m_s.push(...e.slice(o+69,o+72));
    }
    if(e[o+75]&16) {
      observation.drive_Nm.push(e[o+134]); observation.cable_Nm.push(e[o+59]); observation.encoder_rad.push(e[o+66]);
    }
  }
  for(const id of sim.world.query([CableJointComponent])) observation.force_N.push(sim.world.getComponent(id,CableJointComponent).constraintForceMagnitude);
  if (Object.values(observation).flat().some(x=>!Number.isFinite(x))) throw Error('Nonfinite observation');
  ticks.push(observation);
}
try {
  let i=0;
  while(i<n) {
    const end=Math.min(n,i+50);
    const start=performance.now();
    while(i<end) {sim.world.update(sim.dt);i++;}
    wallMs+=performance.now()-start;
    if(sim.world.getResource('errorState')?.hasError || sim.world.getResource('pauseState')?.paused) throw Error('Simulation stopped');
    checkpoint(i);
  }
  console.log(JSON.stringify({machine:args.machine,workload:args.stress?'stress':args.probe?'probe':'logo',steps:n,dt:sim.dt,iterations:[...new Set(iters)],
    wallMs,nativeMs,artifact:engine.artifactInfo.sha256,scene:sha(sim.bakedScene),commands:sha(JSON.stringify(commands)),digest:digest.digest('hex'),ticks}));
} finally {engine.dispose();}
