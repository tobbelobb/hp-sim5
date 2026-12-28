// Resume the physical plant after Autocal. RRF boots from the captured virtual
// SD settings and gets a real bidirectional drive link for encoder-based G28.
// No scene truth reaches firmware unless a research control explicitly sets it.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { createHash } from 'node:crypto';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { closedLoopServoSpeedupOf, normalizeServoSpeedup, reportedServoSpeedup } from '../hp-sim-3d/app/servo-tracking.js';
import { ExtruderComponent } from '../hp-sim-3d/app/hangprinter_extruder.js';
import { PositionComponent } from '../src/js/cable_joints_3d/ecs.js';
import { sampleForceObservation } from '../hp-sim-3d/app/forceObservation.js';
import { getMachineMotorDiagnostics, resetMachineMotorDiagnostics } from '../hp-sim-3d/app/motor-diagnostics.js';
import { SimulatedDrives, serveDriveLink } from '../integrations/shared/driveLink.mjs';
import { heightMap, ProbeContact, surveyBed } from './bed_plane.mjs';

const [source, out] = process.argv.slice(2).map(p => path.resolve(p));
const read = file => fs.readFileSync(path.join(source, file), 'utf8');
const spec = JSON.parse(fs.readFileSync(path.join(out, 'job.json'), 'utf8'));
const start = JSON.parse(read('print-start.json'));
const scene = read(start.baked_scene_file);
const hash = data => createHash('sha256').update(data).digest('hex');
if (hash(scene) !== start.baked_scene_sha256 || start.queue_length !== 0 || start.error) {
  throw new Error('Unusable calibration checkpoint or scene mismatch');
}
const sim = createHeadlessWorld(scene, {
  baked: true, printContact: !spec.planar, closedLoopMotorsEnabled: true,
  closedLoopServoSpeedup: normalizeServoSpeedup(spec.servo_tracking), physicsSubsteps: 16, lineLayeringEnabled: start.settings.enableLayering,
});
const { world, remote } = sim;
const engine = world.getResource('cableSolverBackend');
if (start.physics_artifact.sha256 !== world.getResource('physicsArtifact')?.sha256) {
  throw new Error('Physics binary differs from calibration');
}
world.update(0);
engine.importCheckpoint(start.checkpoint);
resetMachineMotorDiagnostics(world);
const [tool] = world.getResource('printContact')?.tools.values() ?? [];
// The planar fixture has one point carriage and no rigid nozzle/bed contact.
const [extruder] = world.query([ExtruderComponent]);
const carriage = spec.planar && world.getComponent(
  world.getComponent(extruder, ExtruderComponent).centerSources.default[0], PositionComponent).pos;
const tip = () => {
  const pos = carriage || tool.orientation.transformVector(tool.local).add(tool.position);
  return [pos.x * 1000, pos.y * 1000, pos.z * 1000];
};
const samples = [], deposits = [], loads = [], beads = [];
remote.setExtrusionListener(({ length, pos, landedPos, beadHeight }) => {
  deposits.push([samples.length, length, ...pos.map(v => v * 1000)]);
  if (landedPos) beads.push([samples.length, ...landedPos.map(v => v * 1000), beadHeight * 1000]);
});
const drives = new SimulatedDrives(sim, { onStep(time, motion) {
  if (time > 180) throw new Error('Drive link exceeded 180 simulated seconds');
  const xyz = tip();
  if (!xyz.every(Number.isFinite) || world.getResource('errorState')?.hasError || world.getResource('pauseState')?.paused) {
    throw new Error(`Invalid simulation at ${time}s`);
  }
  samples.push([time, ...xyz, motion ? 1 : 0, motion?.get('E') ?? 0, tool?.bedN ?? 0]);
  if (samples.length % 10 === 0) {
    const { motors } = sampleForceObservation(world, remote.axisToEntity, Object.keys(remote.axisToEntity),
      { step: samples.length, time });
    const forces = motors.flatMap(m => m.strands.filter(s => s.distal).map(s => s.tension_n));
    if (forces.length) loads.push([time, Math.min(...forces), Math.max(...forces)]);
  }
} });
const work = fs.mkdtempSync(path.join(os.tmpdir(), 'print-'));
const socket = path.join(work, 'link');
let server, failure;
try {
  for (const dir of ['sys', 'gcodes']) fs.mkdirSync(path.join(work, dir));
  // The three-line planar fixture can't run the four-line torque search.
  // It uses its own encoder origin, retaining the actual carriage displacement.
  if (spec.planar) {
    fs.writeFileSync(path.join(work, 'sys/homeall.g'), 'G92 X0 Y0 Z0\n');
    for (const drive of drives.drives.values()) drive.angle = drive.motor.commandedAngle;
  }
  let config = read('firmware-config.g');
  if (spec.reload) {
    fs.copyFileSync(path.join(source, 'vsd/sys/config-override.g'), path.join(work, 'sys/config-override.g'));
    config += '\nM501';
  }
  fs.writeFileSync(path.join(work, 'sys/config.g'), [config, ...spec.commands, 'M109 S200', ''].join('\n'));
  fs.copyFileSync(path.join(out, 'job.gcode'), path.join(work, 'gcodes/job.g'));
  const result = { initial_mm: tip(), dt_s: sim.dt, samples, deposits, loads, beads,
    servo_tracking: reportedServoSpeedup(closedLoopServoSpeedupOf(world)),
    print_contact: Boolean(tool), physics_substeps: world.getResource('physicsSubsteps') };
  // M375 is a synchronous boundary in the same RRF job. Process only the
  // motion sent so far and publish the probe result before RRF plans more.
  server = await serveDriveLink({ handle(line) {
    if (!line.startsWith('B ')) return drives.handle(line);
    if (!spec.probes?.length || result.bed_alignment || !drives.lastEncoderStep) {
      throw new Error('Unexpected bed map request');
    }
    drives.advanceTo(Number(line.slice(2)));
    result.bed_alignment = surveyBed(samples, sim.dt, drives.lastEncoderStep, spec.probes);
    const map = heightMap(result.bed_alignment.plane);
    fs.writeFileSync(path.join(work, 'sys/sim-probe.csv'), map);
    fs.writeFileSync(path.join(out, 'sim-probe.csv'), map);
    return 'ready';
  } }, socket, error => { failure = error; });
  const log = fs.openSync(path.join(out, 'rrf.log'), 'w');
  const child = spawn(spec.binary, ['--vsd', work, '-c', 'sys/config.g', '--gcode', 'gcodes/job.g',
    '--can-log', 'disable', '--drive-link', socket, ...(spec.probes.length ? ['--simulate-bed-probe'] : [])], { cwd: work, stdio: ['ignore', log, log], timeout: 180000 });
  fs.closeSync(log);
  result.exit_code = await new Promise((resolve, reject) => {
    child.once('error', reject);
    child.once('close', resolve);
  });
  // Drain even the last buffered CAN rows before finishing the motion.
  await new Promise(resolve => server.close(resolve));
  if (failure instanceof ProbeContact) {
    // The link closed at M375, before the print. Preserve the observed
    // survey even though the firmware couldn't load a height map.
    result.probing_failure = { reason: failure.message, readings: failure.readings };
  } else {
    if (failure) throw failure;
    if (result.bed_alignment) {
      fs.copyFileSync(path.join(work, 'sys/applied.csv'), path.join(out, 'applied.csv'));
    }
    drives.settle(.25);
    if (!remote.isDrained()) throw new Error('Incomplete drive queue');
  }
  result.drives = getMachineMotorDiagnostics(world);
  result.home_step = spec.planar ? 0 : drives.lastEncoderStep;
  result.drive_commands = drives.commands;
  fs.writeFileSync(path.join(out, 'trace.json'), JSON.stringify(result));
} finally {
  if (server?.listening) server.close();
  fs.rmSync(work, { recursive: true, force: true });
  engine.dispose();
}
