// Replay a native collector's real firmware schedule through production browser physics and endpoint.
import fs from 'node:fs';
import { World } from '../../src/js/cable_joints_3d/ecs.js';
import { OpenText } from '../../src/js/usd/stage.js';
import { parseStage, readMachineSceneSpec, validateMachineSceneSpec, buildEntityPlan, applyEntityPlan } from '../../hp-sim-3d/app/scene/machineScenePipeline.js';
import { registerSimulationSystems } from '../../hp-sim-3d/app/simulationSystems.js';
import { RemoteSpoolSystem } from '../../hp-sim-3d/app/remoteSpoolSystem.js';
import { createExternalCommandController } from '../../hp-sim-3d/app/externalCommandSocket.js';
import { WasmPhysicsEngine } from '../../src/js/cable_joints_3d/wasm_physics_engine.js';

const [scenePath, eventsPath, outputPath] = process.argv.slice(2);
const world = new World();
const stage = OpenText(fs.readFileSync(scenePath, 'utf8'));
const checked = validateMachineSceneSpec(readMachineSceneSpec(parseStage(stage), '/World/HangprinterScene'));
if (!checked.valid) throw new Error(checked.warnings.join('\n'));
applyEntityPlan(world, buildEntityPlan(checked));
// This oracle intentionally targets the browser's Wasm build, independent of
// the local native default.
registerSimulationSystems(world, { cableSolverBackend: new WasmPhysicsEngine(new WebAssembly.Module(
  fs.readFileSync(new URL('../../public/wasm/cable_solver.wasm', import.meta.url)))) });
const remote = world.systems.find(system => system instanceof RemoteSpoolSystem);
class Socket {
  static OPEN = 1;
  readyState = 1;
  addEventListener() {}
  send() {}
}
const controller = createExternalCommandController({
  world, url: 'ws://replay', WebSocketCtor: Socket, logger: { info() {}, log() {} },
  commands: {
    getRemoteSystem: () => remote,
    pushExternalCommands(batch) { batch.forEach(command => remote.addCommand(command)); return true; },
    // A collection's opening reset finds the world untouched; this replay has no other.
    handleUserReset() {
      if (step > 0 || remote.getQueueLength() > 0) throw new Error(`Replay cannot follow a reset at step ${step}`);
      return true;
    },
  },
  runtime: { resume() {} },
});
controller.connect();
let step = 0;
const samples = [];
for (const line of fs.readFileSync(eventsPath, 'utf8').trim().split('\n')) {
  const event = JSON.parse(line);
  while (step < event.step) { world.update(.002); step += 1; }
  if (event.type === 'bridge_payload' && event.payload.type !== 'encoder_request') {
    const refused = (await controller.handlePayload(event.payload)).find(message => message.type === 'reset_rejected'
      || message.type === 'commands_rejected' || message.type === 'motion_session_invalidated');
    if (refused) throw new Error(`Replay cannot apply ${event.payload.type} (${refused.reason}) at step ${step}`);
  }
  if (event.type === 'encoder_response' && event.axes.length) {
    const replies = await controller.handlePayload({ type: 'encoder_request', requestId: event.request_id, axes: event.axes });
    const response = replies.find(message => message.type === 'encoder_response');
    samples.push({ step, axes: event.axes, native: event.angles_deg, browser: response.anglesDeg,
      max_abs_error_deg: Math.max(...event.angles_deg.map((value, i) => (Number.isFinite(value) && Number.isFinite(response.anglesDeg[i])
        ? Math.abs(value - response.anglesDeg[i]) : Infinity))) });
  }
}
const maxError = Math.max(...samples.map(s => s.max_abs_error_deg));
const result = { steps: step, encoder_reads: samples.length, max_abs_error_deg: maxError,
  tolerance_deg: .01, passed: samples.length > 0 && Number.isFinite(maxError) && maxError <= .01, samples };
fs.writeFileSync(outputPath, JSON.stringify(result));
console.log(JSON.stringify({ steps: step, encoder_reads: samples.length, max_abs_error_deg: maxError, passed: result.passed }));
if (!result.passed) process.exitCode = 1;
