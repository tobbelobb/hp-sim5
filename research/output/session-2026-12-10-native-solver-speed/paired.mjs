// Alternate candidate order within one warmed Node process. Setup and the
// raw checkpoint hash are outside the headless and native timing boundaries.
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { parseArgs } from 'node:util';
import { createHash } from 'node:crypto';
import { findMachine } from '../../../machines/catalog.js';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { NativePhysicsEngine } from '../../../src/js/cable_joints_3d/native_physics_engine.js';
import { parseRrfMotorAxisMapFromConfigText } from '../../../integrations/rrf/rrfFirmwareModel.js';
import { detectFileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../../integrations/shared/scheduleFirmwareRecording.js';

const { values, positionals: [baseline, candidate] } = parseArgs({
  allowPositionals: true, options: { machine: { type: 'string' }, probe: {type:'boolean'},
    steps: {type:'string', default:'4500'}, repeats: {type:'string', default:'5'},
    tolerance: {type:'string'}, iterations: {type:'string'} },
});
const machine = findMachine(values.machine);
const steps = Number(values.steps);
const scene = fs.readFileSync(machine.scene, 'utf8');
let commands;
if (values.probe) {
  commands = Array.from({length:steps}, (_, i) =>
    i === 0 ? {type:'SetTorqueMode', axis:'B', torqueNm:-.04}
      : {type:'Move', A:.14*Math.sin(i*.004), C:-.06*Math.sin(i*.004)});
} else {
  const can = machine.compiled_commands['public/gcode/Hangprinter_logo6.gcode'].rrf;
  commands = await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(can)), detectFileFormat(can), {
    dt:.002, driverToAxis:parseRrfMotorAxisMapFromConfigText(fs.readFileSync(machine.rrf_config,'utf8')), maxSteps:steps,
  });
}
function measure(artifact, count) {
  const engine = new NativePhysicsEngine({addonPath:artifact});
  try {
    const {world,remote,dt} = createHeadlessWorld(scene,{cableSolverBackend:engine, physicsSubsteps:1,
      lineLayeringEnabled:machine.line_layering, closedLoopMotorsEnabled:!!values.probe,
      solverIterations:values.iterations ? Number(values.iterations) : values.probe ? 20 : undefined});
    remote.commands = structuredClone(commands);
    let nativeMs = 0;
    const nativeStep = engine.transport.step;
    engine.transport.step = dt => {
      const t = performance.now();
      const ret = nativeStep(dt);
      nativeMs += performance.now() - t;
      return ret;
    };
    const started = performance.now();
    for (let i=0; i<count; i++) world.update(dt);
    const wallMs = performance.now()-started;
    if (world.getResource('errorState')?.hasError || world.getResource('pauseState')?.paused) throw Error('Simulation stopped');
    const digest = createHash('sha256');
    for (const region of engine.regions) digest.update(Buffer.from(region.data.buffer,region.data.byteOffset,region.data.byteLength));
    return {wallMs,nativeMs,digest:digest.digest('hex'),artifact:engine.artifactInfo.sha256};
  } finally {engine.dispose();}
}
if(values.tolerance) process.env.NEDO_QUIET_FORCE_N=values.tolerance;
measure(baseline, Math.min(steps,1200));
measure(candidate, Math.min(steps,1200));
const pairs=[];
for(let i=0; i<Number(values.repeats); i++) {
  const baseFirst=!(i%2);
  const a=measure(baseFirst?baseline:candidate,steps);
  const b=measure(baseFirst?candidate:baseline,steps);
  pairs.push({baseFirst,baseline:baseFirst?a:b,candidate:baseFirst?b:a});
}
console.log(JSON.stringify({machine:values.machine,workload:values.probe?'probe':'logo',steps,tolerance:values.tolerance,pairs}));
