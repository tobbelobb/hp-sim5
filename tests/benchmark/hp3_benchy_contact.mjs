// Opt-in full print. Run from the repository root with Node. Pass --drop-d
// to let the D rotor slip during a travel move across the hull.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { parseArgs } from 'node:util';
import { createHeadlessWorld } from '../../hp-sim-3d/app/headlessWorld.js';
import { printInstallation } from '../../hp-sim-3d/app/printInstallation.js';
import { readBeadDimensions } from '../../hp-sim-3d/app/inspectionToolsController.js';
import { getMachineMotorDiagnostics } from '../../hp-sim-3d/app/motor-diagnostics.js';
import { ExtruderComponent } from '../../hp-sim-3d/app/hangprinter_extruder.js';
import { StepperMotorComponent } from '../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { parseRrfMotorAxisMapFromConfigText, parseRrfDriverDirectionsFromConfigText } from '../../integrations/rrf/rrfFirmwareModel.js';
import { FileFormat } from '../../integrations/shared/fileFormatUtils.js';
import { playFirmwareRecording } from '../../integrations/shared/scheduleFirmwareRecording.js';
import { printRelief } from '../../src/js/cable_joints_3d/print_relief.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';
import { preparePhysicsArtifacts } from './physics_artifacts.mjs';

const { values } = parseArgs({ options: { 'drop-d': { type: 'boolean', default: false } } });
const drop = values['drop-d'];
const job = '3DBenchy_364x188x291_mm';
const config = fs.readFileSync('RRF/run/vsd/sys/config_hp3_w_line_layers.g', 'utf8');
const bead = readBeadDimensions(fs.readFileSync(`RRF/run/vsd/gcodes/${job}.gcode`, 'utf8'));
const scene = printInstallation('hp3.usda', fs.readFileSync('public/usd_scenes/hp3.usda', 'utf8'));
preparePhysicsArtifacts('wasm');
const backend = new WasmPhysicsEngine(new WebAssembly.Module(fs.readFileSync('public/wasm/cable_solver.wasm')));
const { world, remote, dt } = createHeadlessWorld(scene, { cableSolverBackend: backend, printContact: { bead } });
const motor = world.getComponent(remote.axisToEntity.D[0], StepperMotorComponent);
const holdingTorque = motor.holdingTorque;
const contact = world.getResource('printContact');
const [tool] = contact.tools.values();
// Keep the physical deposit history, discard rendering and command history.
remote.recordHistory = false;
const { extrusions } = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent);
let steps = 0, deposits = 0, sideSteps = 0, peakRise = 0, peakStep = 0;
let impactRise = 0, impactSideSteps = 0, impactPeakZ = 0;
// Find the slip and the strike by where the tip is, never by step number: the
// recording gets longer or shorter whenever firmware settings change.
let slipStep = Infinity, struck = false, tipX = 0;

function advance(entry, count = 1) {
  remote.addCommand(entry);
  for (let i = 0; i < count; i++) {
    // A 70 ms interruption loses a few D steps. The recording continues to
    // issue the same targets.
    if (steps === slipStep) motor.holdingTorque = 0;
    if (steps === slipStep + 35) motor.holdingTorque = holdingTorque;
    const before = tool.position.z;
    world.update(dt);
    steps++;
    const tip = tool.orientation.transformVector(tool.local).add(tool.position);
    const rise = tool.position.z - before;
    if (!Number.isFinite(tip.x + tip.y + tip.z + rise + tool.materialN + tool.bedN)
        || world.resources.errorState?.hasError || world.resources.pauseState?.paused) {
      throw Error(`Invalid physics at step ${steps}`);
    }
    const side = tool.materialN > 0 && Math.abs(tool.face) > 1;
    if (side) sideSteps++;
    if (rise > peakRise) {
      peakRise = rise;
      peakStep = steps;
    }
    // The first travel move from X = -158 to 85 mm above an 18.5 mm hull. D
    // slips on the way, and the tip strikes the far wall at X = 68 mm. The old
    // solver lifted the mover by 3.1 mm in one tick and launched the tip to 33 mm.
    if (drop && steps < slipStep && !extrusions.length && tip.z > .0188 && tipX < -.104 && tip.x >= -.104) slipStep = steps;
    if (steps > slipStep && !struck && tip.x > .06) {
      if (side) impactSideSteps++;
      impactRise = Math.max(impactRise, rise);
      impactPeakZ = Math.max(impactPeakZ, tip.z);
      struck = extrusions.length > 0;
    }
    tipX = tip.x;
    deposits += extrusions.length;
    printRelief(world); // Lines meet what was printed, also once the beads are gone.
    extrusions.length = 0;
  }
}

try {
  assert.equal(dt, .002);
  assert.equal(world.getResource('physicsSubsteps'), 1);
  const stream = fs.createReadStream(`public/RRF_CAN_commands/${job}_hp3_w_line_layers.can`);
  await playFirmwareRecording(Readable.toWeb(stream), FileFormat.RRF_CAN_BINARY, {
    command: entry => advance(entry),
    idle: count => advance({ type: 'Idle', steps: count }, count),
  }, {
    dt, driverToAxis: parseRrfMotorAxisMapFromConfigText(config),
    driverDirections: parseRrfDriverDirectionsFromConfigText(config),
  });
  assert(remote.isDrained());
  const { motors, totalMissedSteps } = getMachineMotorDiagnostics(world);
  const finalZ = tool.orientation.transformVector(tool.local).add(tool.position).z;
  console.log(JSON.stringify({ steps, deposits, sideSteps, finalZMm: finalZ * 1000, peakRiseMm: peakRise * 1000, peakStep,
    impact: drop ? { impactSideSteps, riseMm: impactRise * 1000, peakZMm: impactPeakZ * 1000 } : null,
    motors, ...contact.stats }, null, 2));
  // Both the original wall strike and an internal seam regression lifted the
  // mover by more than 1 mm in a single 2 ms tick.
  assert(peakRise < .001, `mover jumped at step ${peakStep}`);
  if (drop) {
    assert(motors.find(m => m.axis === 'D').missedSteps > 0, 'D never slipped');
    assert(impactSideSteps > 0, 'expected loaded side contact at the hull');
    assert(impactPeakZ < .022, 'mover launched at the hull wall');
  } else {
    assert.equal(totalMissedSteps, 0);
    // The final G1 Z291.6 should be reached to within one layer. This also
    // catches a truncated recording, which drains the queue just as well.
    assert(Math.abs(finalZ - .2916) < bead.height, 'tip missed the final layer');
  }
} finally {
  backend.dispose();
}
