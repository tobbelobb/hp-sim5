// Optional complete-logo replay: node tests/benchmark/logo_accuracy.mjs --machine hp4 [--substeps 1]
// [--scene PATH] replaces the machine's scene, e.g. one with injected motor losses.
// [--trace PATH] writes the effector position after every step as little-endian float64 x, y, z (m),
// so two runs of the same commands can be compared step by step.
// [--servo-speedup S] sets closed-loop servo tracking: 1 for the scene's servo drives (ODrive),
// a factor ≥ 1 for faster and stronger ones, or perfect (the default).
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { parseArgs } from 'node:util';
import { findMachine } from '../../machines/catalog.js';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { parseGcodeText } from '../../hp-sim-3d/app/inspectionToolsController.js';
import { QualityMonitor } from '../../hp-sim-3d/app/quality-monitor.js';
import { getMachineMotorDiagnostics } from '../../hp-sim-3d/app/motor-diagnostics.js';
import { StepperMotorComponent } from '../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { normalizeServoSpeedup } from '../../hp-sim-3d/app/servo-tracking.js';
import { parseRrfMotorAxisMapFromConfigText } from '../../integrations/rrf/rrfFirmwareModel.js';
import { detectFileFormat } from '../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount } from '../../integrations/shared/scheduledCommands.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { PositionComponent, VelocityComponent, AngularVelocityComponent, RigidBodyComponent } from '../../src/js/cable_joints_3d/ecs.js';

const { values: args } = parseArgs({ options: {
  solver: { type: 'string', default: 'native' },
  firmware: { type: 'string', default: 'rrf' }, gcode: { type: 'string', default: 'Hangprinter_logo6' },
  commands: { type: 'string' }, 'max-steps': { type: 'string' },
  machine: { type: 'string', default: 'hp4' }, substeps: { type: 'string' },
  'open-loop': { type: 'boolean', default: false }, 'servo-speedup': { type: 'string', default: 'perfect' }, scene: { type: 'string' }, trace: { type: 'string' },
} });
const machine = findMachine(args.machine);
if (!machine) throw new Error(`Unknown machine: ${args.machine}`);
const root = new URL('../../', import.meta.url);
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
  closedLoopServoSpeedup: normalizeServoSpeedup(args['servo-speedup'] === 'perfect' ? 'perfect' : Number(args['servo-speedup'])),
  physicsSubsteps: args.substeps === undefined ? undefined : Number(args.substeps),
});
try {
  const monitor = new QualityMonitor();
  monitor.setReferenceSegments(parseGcodeText(read(gcode)).segments.map(segment => ({
    start: segment.start.map(v => v * .001), end: segment.end.map(v => v * .001), extrusion: segment.extrusion,
  })));
  monitor.setEnabled(false);
  monitor.setMotorDiagnosticsProvider(() => getMachineMotorDiagnostics(world));
  remote.setExtrusionListener(event => monitor.recordExtrusion({ pos: event.pos, length: event.length }));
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
    world.update(dt);
    const position = world.getComponent(body, PositionComponent).pos;
    if (trace) {
      trace.buffer.set([position.x, position.y, position.z], trace.n);
      trace.n += 3;
      if (trace.n === trace.buffer.length) flush();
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
  const wallSeconds = (performance.now() - started) / 1000;
  monitor.setEnabled(true);
  monitor.runFinalCheck();
  console.log(JSON.stringify({ machine: args.machine, firmware: args.firmware, solver: args.solver, gcode, substeps: world.getResource('physicsSubsteps') ?? 1,
    scene: args.scene ?? machine.scene, closedLoop: !args['open-loop'], servoSpeedup: args['servo-speedup'], steps, wallSeconds, peaks, peakDriveFraction: authority,
    metrics: monitor.getMetrics(),
    motors: getMachineMotorDiagnostics(world) }));
} finally {
  world.getResource('cableSolverBackend')?.dispose();
}
