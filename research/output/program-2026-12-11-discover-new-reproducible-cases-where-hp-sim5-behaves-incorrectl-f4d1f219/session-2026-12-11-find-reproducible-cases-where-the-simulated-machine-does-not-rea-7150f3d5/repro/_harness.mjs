// Minimal in-process copy of the production headless path (scripts/autocal_headless.mjs):
// RRF host simulator (HTTP server) -> RrfHttpBridge -> RrfCanPlayer -> external command
// controller -> RemoteSpoolSystem -> Rust physics world; M569.3 answered by the world's
// EncoderComponent through the same controller. Adds direct read access to simulator truth.
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import net from 'node:net';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
export const REPO = path.resolve(HERE, '../../../../..');
const MAIN = '/home/torbjorn/repos/hp-sim5';
const FW_ROOT = process.env.HP_SIM5_FW_ROOT || (fs.existsSync(path.join(REPO, 'RRF/build/rrf_simulator')) ? REPO : MAIN);
export const RRF_BIN = process.env.HP_SIM5_RRF_BINARY || path.join(FW_ROOT, 'RRF/build/rrf_simulator');
export const SYS_DIR = path.join(FW_ROOT, 'RRF/run/vsd/sys');
// Native physics: this checkout's build (npm run build:native); the loader rejects a stale one.
// A stale addon from another checkout silently produced zero cable forces in testing.

const { createHeadlessWorld } = await import(path.join(REPO, 'hp-sim-3d/app/headlessWorld.js'));
const { createExternalCommandController } = await import(path.join(REPO, 'hp-sim-3d/app/externalCommandSocket.js'));
const { RrfHttpBridge } = await import(path.join(REPO, 'integrations/rrf/rrfHttpBridge.js'));
const { parseRrfMotorAxisMapFromConfigText } = await import(path.join(REPO, 'integrations/rrf/rrfFirmwareModel.js'));
export const { EncoderComponent, PositionComponent } = await import(path.join(REPO, 'src/js/cable_joints_3d/ecs.js'));
export const { StepperMotorComponent } = await import(path.join(REPO, 'hp-sim-3d/app/hangprinter_stepper_motor.js'));
export const { STEP_ANGLE_RAD } = await import(path.join(REPO, 'integrations/rrf/rrfFirmwareModel.js'));

function freePort() {
  return new Promise((resolve, reject) => {
    const s = net.createServer();
    s.listen(0, '127.0.0.1', () => { const { port } = s.address(); s.close(() => resolve(port)); });
    s.on('error', reject);
  });
}

export async function startRrf(configName, edit = (t) => t) {
  const vsd = fs.mkdtempSync(path.join(os.tmpdir(), 'fh-rrf-'));
  fs.cpSync(SYS_DIR, path.join(vsd, 'sys'), { recursive: true });
  fs.mkdirSync(path.join(vsd, 'gcodes')); fs.mkdirSync(path.join(vsd, 'logs'));
  const configText = edit(fs.readFileSync(path.join(SYS_DIR, configName), 'utf8'));
  fs.writeFileSync(path.join(vsd, 'sys/fh.g'), configText);
  const port = await freePort();
  const proc = spawn(RRF_BIN, ['--vsd', vsd, '-c', 'sys/fh.g', '--server', '-p', String(port)], { stdio: ['ignore', 'ignore', 'ignore'] });
  const url = `http://127.0.0.1:${port}`;
  for (let i = 0; i < 100; i++) {
    try { const r = await fetch(`${url}/machine/code`, { method: 'POST', body: 'M115' }); if (r.ok) break; } catch {}
    await new Promise((r) => setTimeout(r, 100));
  }
  return { url, proc, configText, stop() { proc.kill('SIGKILL'); fs.rmSync(vsd, { recursive: true, force: true }); } };
}

class ObservationSocket { static OPEN = 1; readyState = 1; addEventListener() {} send() {} }

export async function startSim({ scene = 'public/usd_scenes/hp3.usda', config = 'config_hp3.g', editConfig, layering = false, closedLoop = false } = {}) {
  const rrf = await startRrf(config, editConfig);
  const sceneText = fs.readFileSync(path.join(REPO, scene), 'utf8');
  const { world, remote, dt } = createHeadlessWorld(sceneText, { lineLayeringEnabled: layering, closedLoopMotorsEnabled: closedLoop });
  let step = 0, failure = null;
  const controller = createExternalCommandController({ world, url: 'ws://observation', WebSocketCtor: ObservationSocket,
    commands: { getRemoteSystem: () => remote, pushExternalCommands(batch) { batch.forEach((c) => remote.addCommand(c)); return true; },
      handleUserReset() { throw new Error('reset not supported in harness'); }, applyTimeScaleChange() {} },
    runtime: { resume() {} }, logger: { info() {}, log() {}, warn() {} } });
  controller.connect();
  const advance = async (seconds = 0, drain = false) => {
    const count = Math.max(Math.ceil(seconds / dt - 1e-9), drain ? remote.getQueueLength() : 0);
    for (let i = 0; i < count; i++) { world.update(dt); step++; world.setResource('researchClock', { generation: 0, step, time: step * dt, source: 'harness' }); }
  };
  const apply = async (payload) => controller.handlePayload(payload);
  const driverToAxis = parseRrfMotorAxisMapFromConfigText(rrf.configText);
  const bridge = new RrfHttpBridge({ baseUrl: rrf.url, driverToAxis: driverToAxis.size ? driverToAxis : undefined,
    remoteSpoolSystem: { addCommand(command, { gcode } = {}) { if (command) apply({ type: 'command', command, gcode }).catch((e) => { failure ??= e.message; }); } },
    encoderResolver: async ({ axes }) => {
      if (axes.length) await advance(0, true);
      const replies = await apply({ type: 'encoder_request', requestId: Math.floor(Math.random() * 1e9), axes });
      return replies.find((m) => m.type === 'encoder_response');
    } });
  const gcode = async (line, { drain = true } = {}) => {
    if (/^M569\.3\b/i.test(line)) await advance(0, true);
    const result = await bridge.sendGCode(line, { timeout: 120000, context: { gcode: line } });
    if (drain) await advance(0, true);
    if (failure) throw new Error(failure);
    return result.reply;
  };
  const entity = (axis) => [remote.axisToEntity[axis]].flat()[0];
  const truth = (axis) => {
    const id = entity(axis);
    const m = world.getComponent(id, StepperMotorComponent);
    const e = world.getComponent(id, EncoderComponent);
    return { commandedAngle: m.commandedAngle, deltaAngle: m.deltaAngle, target: m.commandedAngle - m.deltaAngle,
      encoder: e?.angle, torqueMode: m.torqueMode, targetTorque: m.targetTorque, driveTorque: m.driveTorque };
  };
  return { world, remote, dt, rrf, bridge, gcode, advance, truth, entity, get step() { return step; }, stop() { rrf.stop(); } };
}

export function parseCounts(m114) {
  const m = /Count ([-\d ]+) Machine/.exec(m114);
  return m ? m[1].trim().split(/\s+/).map(Number) : null;
}
export function parseEncoderReply(reply) {
  return reply.replace(/[\[\]]/g, '').split(',').map((s) => s.trim()).filter(Boolean).map(Number);
}
