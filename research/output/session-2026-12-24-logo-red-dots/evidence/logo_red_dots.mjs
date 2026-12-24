// Optional complete-logo replay: node tests/benchmark/logo_accuracy.mjs --machine hp4 [--substeps 1]
// [--scene PATH] replaces the machine's scene, e.g. one with injected motor losses.
// [--trace PATH] writes the effector position after every step as little-endian float64 x, y, z (m),
// so two runs of the same commands can be compared step by step.
// [--servo-speedup S] sets closed-loop servo tracking: 1 for the scene's servo drives (ODrive),
// a factor ≥ 1 for faster and stronger ones, or perfect (the default).
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { parseArgs } from 'node:util';
import { findMachine } from '../../../../machines/catalog.js';
import { createHeadlessWorld } from '../../../../hp-sim-3d/app/headlessWorld.js';
import { parseGcodeText } from '../../../../hp-sim-3d/app/inspectionToolsController.js';
import { QualityMonitor } from '../../../../hp-sim-3d/app/quality-monitor.js';
import { getMachineMotorDiagnostics } from '../../../../hp-sim-3d/app/motor-diagnostics.js';
import { StepperMotorComponent } from '../../../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { normalizeServoSpeedup } from '../../../../hp-sim-3d/app/servo-tracking.js';
import { parseRrfMotorAxisMapFromConfigText } from '../../../../integrations/rrf/rrfFirmwareModel.js';
import { detectFileFormat } from '../../../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount } from '../../../../integrations/shared/scheduledCommands.js';
import { WasmPhysicsEngine } from '../../../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { PositionComponent, VelocityComponent, AngularVelocityComponent, RigidBodyComponent } from '../../../../src/js/cable_joints_3d/ecs.js';

const { values: args } = parseArgs({ options: {
  solver: { type: 'string', default: 'native' },
  firmware: { type: 'string', default: 'rrf' }, gcode: { type: 'string', default: 'Hangprinter_logo6' },
  commands: { type: 'string' }, 'max-steps': { type: 'string' },
  machine: { type: 'string', default: 'hp4' }, substeps: { type: 'string' },
  'open-loop': { type: 'boolean', default: false }, 'servo-speedup': { type: 'string', default: 'perfect' }, scene: { type: 'string' }, trace: { type: 'string' }, dump: { type: 'string' }, contact: { type: 'boolean', default: false },
} });
const machine = findMachine(args.machine);
if (!machine) throw new Error(`Unknown machine: ${args.machine}`);
const root = new URL('../../../../', import.meta.url);
const read = path => fs.readFileSync(new URL(path, root), 'utf8');
const scene = args.scene ? fs.readFileSync(args.scene, 'utf8') : read(machine.scene);
const gcode = `public/gcode/${args.gcode}.gcode`;
const commandPath = args.commands ?? machine.compiled_commands[gcode][args.firmware];
const commandUrl = commandPath.startsWith('/') ? new URL(`file://${commandPath}`) : new URL(commandPath, root);
const commands = await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(commandUrl)), detectFileFormat(commandPath), {
  dt: .002, driverToAxis: parseRrfMotorAxisMapFromConfigText(read(machine.rrf_config)),
  maxSteps: args['max-steps'] ? Number(args['max-steps']) : Infinity,
});
const { world, remote, dt } = createHeadlessWorld(scene, {
  cableSolverBackend: args.solver === 'wasm'
    ? new WasmPhysicsEngine(new WebAssembly.Module(fs.readFileSync(new URL('public/wasm/cable_solver.wasm', root)))) : undefined,
  lineLayeringEnabled: machine.line_layering, closedLoopMotorsEnabled: !args['open-loop'],
  closedLoopServoSpeedup: normalizeServoSpeedup(args['servo-speedup']),
  printContact: args.contact ? {} : false,
  physicsSubsteps: args.substeps === undefined ? undefined : Number(args.substeps),
});
try {
  const monitor = new QualityMonitor();
  monitor.setReferenceSegments(parseGcodeText(read(gcode)).segments.map(segment => ({
    start: segment.start.map(v => v * .001), end: segment.end.map(v => v * .001), extrusion: segment.extrusion,
  })));
  monitor.setEnabled(false);
  monitor.setMotorDiagnosticsProvider(() => getMachineMotorDiagnostics(world));
  let curStep = 0;
  const extBuf = new Float64Array(9 * 8192); let extN = 0; let extFd = null;
  remote.setExtrusionListener(event => {
    const src = {};
    monitor.recordExtrusion({ pos: event.pos, length: event.length }, src);
    if (extFd !== null) {
      extBuf.set([curStep, event.pos[0], event.pos[1], event.pos[2], monitor._contourDistance, monitor._intendedX, monitor._intendedY, monitor._intendedZ, monitor.entryIndex], extN); extN += 9;
      if (extN === extBuf.length) { fs.writeSync(extFd, new Uint8Array(extBuf.buffer)); extN = 0; }
    }
  });
  const per = args.dump ? new Float32Array(15 * 1) : null;
  const perFd = args.dump ? (fs.mkdirSync(args.dump, { recursive: true }), fs.openSync(`${args.dump}/steps.f32`, 'w')) : null;
  if (args.dump) extFd = fs.openSync(`${args.dump}/extrusions.f64`, 'w');
  const perBuf = args.dump ? new Float32Array(15 * 8192) : null; let perN = 0;
  remote.commands = commands;
  const steps = scheduledStepCount(commands);
  const body = world.query([RigidBodyComponent])[0];
  const peaks = { speed: 0, omega: 0, heightFromStart: 0 };
  const startZ = world.getComponent(body, PositionComponent).pos.z;
  // The largest drive torque each motor needs, as a fraction of its holding torque.
  const steppers = world.query([StepperMotorComponent]).map(id => world.getComponent(id, StepperMotorComponent));
  const authority = steppers.map(() => 0);
  const trace = args.trace ? { fd: fs.openSync(args.trace, 'w'), buffer: new Float64Array(3 * 8192), n: 0 } : null;
  const flush = () => {
    fs.writeSync(trace.fd, new Uint8Array(trace.buffer.buffer, 0, 8 * trace.n));
    trace.n = 0;
  };
  const started = performance.now();
  for (let step = 0; step < steps; step++) {
    curStep = step;
    world.update(dt);
    const position = world.getComponent(body, PositionComponent).pos;
    if (trace) {
      trace.buffer.set([position.x, position.y, position.z], trace.n);
      trace.n += 3;
      if (trace.n === trace.buffer.length) flush();
    }
    if (perBuf) {
      perBuf.set([position.x, position.y, position.z, ...steppers.map(m => m.servoError), ...steppers.map(m => m.driveTorque), ...steppers.map(m => m.commandedAngle)], perN); perN += 15;
      if (perN === perBuf.length) { fs.writeSync(perFd, new Uint8Array(perBuf.buffer)); perN = 0; }
    }
    peaks.speed = Math.max(peaks.speed, world.getComponent(body, VelocityComponent).vel.length());
    peaks.omega = Math.max(peaks.omega, world.getComponent(body, AngularVelocityComponent).omega.length());
    peaks.heightFromStart = Math.max(peaks.heightFromStart, Math.abs(position.z - startZ));
    steppers.forEach((m, i) => { authority[i] = Math.max(authority[i], Math.abs(m.driveTorque) / m.holdingTorque); });
    if (![position.x, position.y, position.z, ...Object.values(peaks)].every(Number.isFinite)) {
      throw new Error(`Non-finite physics at step ${step}`);
    }
    if (world.getResource('errorState')?.hasError || world.getResource('pauseState')?.paused) {
      throw new Error(`Physics stopped at step ${step}`);
    }
  }
  if (trace) { flush(); fs.closeSync(trace.fd); }
  if (perBuf) { fs.writeSync(perFd, new Uint8Array(perBuf.buffer, 0, 4 * perN)); fs.closeSync(perFd); fs.writeSync(extFd, new Uint8Array(extBuf.buffer, 0, 8 * extN)); fs.closeSync(extFd); }
  const wallSeconds = (performance.now() - started) / 1000;
  monitor.setEnabled(true);
  monitor.runFinalCheck();
  console.log(JSON.stringify({ machine: args.machine, firmware: args.firmware, solver: args.solver, gcode, substeps: world.getResource('physicsSubsteps') ?? 1,
    scene: args.scene ?? machine.scene, closedLoop: !args['open-loop'], contact: args.contact, commands: commandPath, servoSpeedup: args['servo-speedup'], steps, wallSeconds, peaks, peakDriveFraction: authority,
    metrics: monitor.getMetrics(),
    motors: getMachineMotorDiagnostics(world) }));
} finally {
  world.getResource('cableSolverBackend')?.dispose();
}
