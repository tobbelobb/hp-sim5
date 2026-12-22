#!/usr/bin/env node
// Trace a simulated G28: nozzle path, drum-side tension and stored rope per axis, motor modes.
// Same options as scripts/simulate_homing.mjs, plus "traceEvery" (physics steps, default 10).
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../../../../hp-sim-3d/app/headlessWorld.js';
import { sampleForceObservation } from '../../../../hp-sim-3d/app/forceObservation.js';
import { StepperMotorComponent } from '../../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { displacedScene, spoolSettings } from '../../../../hp-sim-3d/app/scene/moverStart.mjs';
import { SimulatedDrives, serveDriveLink } from '../../../../integrations/shared/driveLink.mjs';

const ROOT = fileURLToPath(new URL('../../../..', import.meta.url));
const AXES = { hp3: 'ABCD', hp4: 'ABCD', hp5: 'ABCDI' };

function rrfCommand(options, spools, directory, socket) {
  const config = [fs.readFileSync(path.join(ROOT, `RRF/run/vsd/sys/config_${options.machine}.g`), 'utf8')];
  if (options.weightKg) config.push(`M666 W${options.weightKg}`);
  config.push(...options.config ?? []);
  for (const folder of ['sys', 'gcodes']) fs.mkdirSync(path.join(directory, folder));
  fs.writeFileSync(path.join(directory, 'sys/config.g'), `${config.join('\n')}\n`);
  fs.writeFileSync(path.join(directory, 'gcodes/job.g'), options.gcode);
  return [process.env.RRF_SIMULATOR ?? path.join(ROOT, 'RRF/build/rrf_simulator'),
    '--vsd', directory, '-c', 'sys/config.g', '--gcode', 'gcodes/job.g', '--can-log', 'disable', '--drive-link', socket];
}

function klipperCommand(options, spools, directory, socket) {
  const folder = path.join(ROOT, 'public/klipper');
  let config = fs.readFileSync(path.join(folder, options.machine, `printer-${options.machine}-linux-mcu.cfg`), 'utf8');
  if (options.weightKg) config = config.replace(/^winch_mover_weight:.*$/m, `winch_mover_weight: ${options.weightKg}`);
  config += `\n[hangprinter_drives]\nsimulation_link: ${socket}\n${(options.config ?? []).join('\n')}\n`;
  fs.writeFileSync(path.join(directory, 'printer.cfg'), config);
  fs.writeFileSync(path.join(directory, 'job.gcode'), options.gcode);
  return [path.join(ROOT, '.venv/bin/python'), path.join(ROOT, 'klipper/klippy/klippy.py'),
    path.join(directory, 'printer.cfg'), '-i', path.join(directory, 'job.gcode'), '-o', path.join(directory, 'serial'),
    '-d', path.join(folder, 'linux_mcu/klipper.dict')];
}

export async function traceHoming(options) {
  options = { gcode: 'G28\n', traceEvery: 10, ...options };
  const axes = [...AXES[options.machine]];
  let original = fs.readFileSync(path.join(ROOT, `public/usd_scenes/${options.machine}.usda`), 'utf8');
  if (options.prewindN) {
    // Rope on the drums was wound at this strand tension before the machine was switched off
    original = original.replace(/(custom double cablePath:stiffnessPerUnitLength = [\d.]+)/g,
      `$1\n            custom double cablePath:initialStorageTension = ${options.prewindN}`);
  }
  const spools = [...spoolSettings(original, { layered: false }).values()];
  const scene = displacedScene(original, { ...options.start, layered: false });
  const sim = createHeadlessWorld(scene, { printContact: true, closedLoopMotorsEnabled: true,
    physicsSubsteps: 16, lineLayeringEnabled: false, baked: true });
  const [nozzle] = sim.world.getResource('printContact').tools.values();
  const tip = () => {
    const at = nozzle.orientation.transformVector(nozzle.local).add(nozzle.position);
    return [at.x * 1000, at.y * 1000, at.z * 1000];
  };
  const observe = () => sampleForceObservation(sim.world, sim.remote.axisToEntity, axes, { step: 1, time: 0 }).motors.map(motor => {
    const proximal = motor.strands.filter(strand => strand.proximal);
    return {
      drumN: proximal.reduce((sum, strand) => sum + strand.tension_n, 0),
      nProx: proximal.length,
      storedMm: proximal.reduce((sum, strand) => sum + (strand.drum_stored_rest_m ?? 0), 0) * 1000,
      cmdNm: motor.commanded_torque_nm,
      torqueNm: motor.realized_motor_torque_nm,
    };
  });
  for (let i = 0; i < 100; i++) sim.world.update(sim.dt);
  const trace = [];
  let step = 0;
  const drives = new SimulatedDrives(sim, { onStep: time => {
    if (step++ % options.traceEvery) return;
    trace.push({ t: time, tip: tip(), bedN: nozzle.bedN, axes: observe(),
      modes: [...drives.drives.values()].map(d => d.mode) });
  } });
  const directory = fs.mkdtempSync(path.join(os.tmpdir(), 'trace-'));
  let failure = null, server, output = '';
  try {
    const socket = path.join(directory, 'drives.sock');
    server = await serveDriveLink(drives, socket, error => { failure = error; });
    const [command, ...args] = (options.firmware === 'klipper' ? klipperCommand : rrfCommand)(options, spools, directory, socket);
    const child = spawn(command, args, { stdio: ['ignore', 'pipe', 'pipe'], cwd: directory });
    for (const stream of [child.stdout, child.stderr]) stream.on('data', text => { output += text; });
    await new Promise((resolve, reject) => { child.on('error', reject); child.on('exit', resolve); });
    if (failure) throw failure;
  } finally {
    server?.close();
    fs.rmSync(directory, { recursive: true, force: true });
  }
  drives.settle(.3);
  const engine = sim.world.getResource('cableSolverBackend');
  engine.syncSpoolHistory?.(sim.world);
  return { trace, output, end: { tip: tip(), axes: observe() } };
}

if (process.argv[1] === fileURLToPath(import.meta.url)) {
  const result = await traceHoming(JSON.parse(process.argv[2]));
  process.stdout.write(`${JSON.stringify(result)}\n`, () => process.exit(0));
}
