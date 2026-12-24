#!/usr/bin/env node
// Home a simulated Hangprinter with the real firmware: the ReprapFirmware host build or Klipper in
// batch mode, closed through simulated ODrives, slack lines, and a bed that the nozzle can hit.
//
//   node scripts/simulate_homing.mjs '{"firmware": "rrf", "machine": "hp3"}'
//
// Prints one JSON object. Options, all but the first two optional:
//   firmware    "rrf" or "klipper"
//   machine     "hp3", "hp4" or "hp5"
//   scene       a baked start scene, instead of `start`
//   start       options of displacedScene() in hp-sim-3d/app/scene/moverStart.mjs
//   layered     rope lies in layers on the spools, and the firmware is configured for that
//   weightKg    the mover weight that the firmware is told
//   motor       overrides for the simulated motors, for example their friction
//   servoSpeedup  closed-loop servo tracking: 1 for the scene's ODrive servos, a factor ≥ 1 for faster
//               and stronger ones, or "perfect" (the default). See hp-sim-3d/app/servo-tracking.js
//   files       RRF only: extra files for /sys, by name
//   config      extra lines at the end of the firmware's configuration
//   gcode       the job, "G28" by default
//   faults      what goes wrong on the CAN bus. See integrations/shared/driveLink.mjs
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { sampleForceObservation } from '../hp-sim-3d/app/forceObservation.js';
import { StepperMotorComponent } from '../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { normalizeServoSpeedup } from '../hp-sim-3d/app/servo-tracking.js';
import { displacedScene, spoolSettings } from '../hp-sim-3d/app/scene/moverStart.mjs';
import { SimulatedDrives, serveDriveLink } from '../integrations/shared/driveLink.mjs';

const ROOT = fileURLToPath(new URL('..', import.meta.url));
const AXES = { hp3: 'ABCD', hp4: 'ABCD', hp5: 'ABCDI' };
// Torque mode is not damped right by the usual coarse physics steps
const PHYSICS_SUBSTEPS = 16;

function rrfCommand(options, spools, directory, socket) {
  const config = [fs.readFileSync(path.join(ROOT, `RRF/run/vsd/sys/config_${options.machine}.g`), 'utf8')];
  if (options.layered) {
    config.push('M666 V0', `M666 R${spools.map(s => s.radiusMm.toFixed(3)).join(':')} Q${spools[0].buildup.toFixed(4)}`);
  }
  if (options.weightKg) config.push(`M666 W${options.weightKg}`);
  config.push(...options.config ?? []);
  for (const folder of ['sys', 'gcodes']) fs.mkdirSync(path.join(directory, folder));
  fs.writeFileSync(path.join(directory, 'sys/config.g'), `${config.join('\n')}\n`);
  for (const [name, text] of Object.entries(options.files ?? {})) fs.writeFileSync(path.join(directory, 'sys', name), text);
  fs.writeFileSync(path.join(directory, 'gcodes/job.g'), options.gcode);
  return [process.env.RRF_SIMULATOR ?? path.join(ROOT, 'RRF/build/rrf_simulator'),
    '--vsd', directory, '-c', 'sys/config.g', '--gcode', 'gcodes/job.g', '--can-log', 'disable', '--drive-link', socket];
}

function klipperCommand(options, spools, directory, socket) {
  const folder = path.join(ROOT, 'public/klipper');
  let config = fs.readFileSync(path.join(folder, options.machine, `printer-${options.machine}-linux-mcu.cfg`), 'utf8');
  const set = (option, value) => {
    const line = new RegExp(`^${option}:.*$`, 'm');
    if (!line.test(config)) throw new Error(`No ${option} in the Klipper configuration`);
    config = config.replace(line, `${option}: ${value}`);
  };
  if (options.layered) {
    let i = 0;
    const radii = [...config.matchAll(/^\[stepper_[a-z]\][^[]*?^rotation_distance: ([\d.]+)/gm)].map(match => Number(match[1]) / (2 * Math.PI));
    config = config.replace(/^(\[stepper_[a-z]\][^[]*?^rotation_distance: )[\d.]+/gm, (_, head) => {
      const advantage = Math.round(30 / radii[i]);
      return head + (2 * Math.PI * spools[i++].radiusMm / advantage).toFixed(6);
    });
    set('winch_strained_spool_storage', 'false');
    config = config.replace('[printer]\n', `[printer]\nwinch_buildup_factor: ${spools[0].buildup.toFixed(4)}\n`);
  }
  if (options.weightKg) set('winch_mover_weight', options.weightKg);
  config += `\n[hangprinter_drives]\nsimulation_link: ${socket}\n${(options.config ?? []).join('\n')}\n`;
  fs.writeFileSync(path.join(directory, 'printer.cfg'), config);
  fs.writeFileSync(path.join(directory, 'job.gcode'), options.gcode);
  return [process.env.PYTHON ?? path.join(ROOT, '.venv/bin/python'), path.join(ROOT, 'klipper/klippy/klippy.py'),
    path.join(directory, 'printer.cfg'), '-i', path.join(directory, 'job.gcode'), '-o', path.join(directory, 'serial'),
    '-d', path.join(folder, 'linux_mcu/klipper.dict')];
}

export async function simulateHoming(options) {
  options = { gcode: 'G28\n', layered: false, ...options };
  const axes = [...AXES[options.machine]];
  const original = fs.readFileSync(path.join(ROOT, `public/usd_scenes/${options.machine}.usda`), 'utf8');
  const spools = [...spoolSettings(original, { layered: options.layered }).values()];
  const scene = options.scene ? fs.readFileSync(options.scene, 'utf8')
    : displacedScene(original, { ...options.start, layered: options.layered });
  const sim = createHeadlessWorld(scene, { printContact: true, closedLoopMotorsEnabled: true,
    closedLoopServoSpeedup: normalizeServoSpeedup(options.servoSpeedup ?? 'perfect'),
    physicsSubsteps: PHYSICS_SUBSTEPS, lineLayeringEnabled: options.layered, baked: true });
  for (const id of axes.flatMap(axis => sim.remote.axisToEntity[axis])) {
    Object.assign(sim.world.getComponent(id, StepperMotorComponent), options.motor);
  }
  const [nozzle] = sim.world.getResource('printContact').tools.values();
  const tip = () => {
    const at = nozzle.orientation.transformVector(nozzle.local).add(nozzle.position);
    return [at.x * 1000, at.y * 1000, at.z * 1000];
  };
  // Total pull of the parallel lines towards each anchor
  const lineForces = () => sampleForceObservation(sim.world, sim.remote.axisToEntity, axes, { step: 1, time: 0 })
    .motors.map(motor => motor.strands.reduce((sum, strand) => sum + (strand.distal ? strand.tension_n : 0), 0));

  // Let the mover come to rest on the bed, or start falling
  for (let i = 0; i < 100; i++) sim.world.update(sim.dt);
  const result = { start: tip(), highestMm: 0, hardestHitMmS: 0 };
  let last = tip()[2], touching = true;
  const drives = new SimulatedDrives(sim, { faults: options.faults, onStep: () => {
    const z = tip()[2];
    if (nozzle.bedN > 0 && !touching) result.hardestHitMmS = Math.max(result.hardestHitMmS, (last - z) / sim.dt);
    touching = nozzle.bedN > 0;
    last = z;
    result.highestMm = Math.max(result.highestMm, z);
  } });

  const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'homing-'));
  let failure = null, server;
  try {
    const socket = path.join(directory, 'drives.sock');
    server = await serveDriveLink(drives, socket, error => { failure = error; });
    const [command, ...args] = (options.firmware === 'klipper' ? klipperCommand : rrfCommand)(options, spools, directory, socket);
    const child = spawn(command, args, { stdio: ['ignore', 'pipe', 'pipe'], cwd: directory });
    let output = '';
    for (const stream of [child.stdout, child.stderr]) stream.on('data', text => { output += text; });
    result.exitCode = await new Promise((resolve, reject) => { child.on('error', reject); child.on('exit', resolve); });
    if (failure) throw failure;
    result.output = output;
  } finally {
    server?.close();
    fs.rmSync(directory, { recursive: true, force: true });
  }
  drives.settle();
  result.machineTimeS = drives.timeS;
  // The mean over a tenth of a second hides any remaining vibration
  drives.settle(.3);
  const samples = 50, forces = axes.map(() => 0);
  for (let i = 0; i < samples; i++) {
    drives.step();
    lineForces().forEach((force, axis) => { forces[axis] += force / samples; });
  }
  result.commands = drives.commands;
  result.driveModes = [...drives.drives.values()].map(({ mode }) => ({ 1: 'torque', 3: 'position' })[mode]);
  return { ...result, nozzle: tip(), lineForcesN: forces, bedForceN: nozzle.bedN };
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  if (!process.argv[2]) throw new Error('Expected the options as JSON. See the top of this file');
  const result = await simulateHoming(JSON.parse(process.argv[2]));
  process.stdout.write(`${JSON.stringify(result)}\n`, () => process.exit(0));
}
