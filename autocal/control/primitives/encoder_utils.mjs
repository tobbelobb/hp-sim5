import { execFileSync, spawn } from 'node:child_process';
import { formatCallSite, getDebugState, parseCallSite } from './debug_trace.mjs';
import { resolveRrfSimulatorConfig } from './machine_type.mjs';
import { STEP_CLOCK_HZ_RRF_HOST } from '../../../integrations/rrf/rrfFirmwareModel.js';
export { waitForRrfSimulator } from '../../../integrations/rrf/rrf_http_bridge_cli_config.mjs';

export const DEFAULT_FEED = 2000;
export const DEFAULT_RRF_PORT = 8081;
export const DEFAULT_RRF_SERVER = `http://localhost:${DEFAULT_RRF_PORT}`;
export const RRF_SIM_BINARY = './RRF/build/rrf_simulator';
export const RRF_SIM_VSD_PATH = 'RRF/run/vsd';

export const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

export function parseValueList(value) {
  if (value == null) return [];
  if (Array.isArray(value)) return value.map((v) => (Number.isFinite(v) ? v : NaN));
  if (typeof value === 'number') return [value];
  return value.split(':').map((p) => parseFloat(p)).filter(Number.isFinite);
}

export function parseM666(reply) {
  if (typeof reply !== 'string') return {};
  const values = {};
  for (const [, key, raw] of reply.matchAll(/([A-Z])\s*([-0-9.:]+)/g)) {
    values[key] = raw.includes(':') ? parseValueList(raw) : parseFloat(raw);
  }
  return values;
}

export function parseM666_1(reply) {
  if (typeof reply !== 'string' || !/\bM666\.1\b/i.test(reply)) return {};
  return parseM666(reply.replace(/^.*?\bM666\.1\b/i, ''));
}

// RRF reports "Steps/mm: X: 16.977, Y: 16.977, ...".
export function parseM92(reply) {
  const values = {};
  for (const match of (typeof reply === 'string' ? reply : '').matchAll(/\b([A-Z]):\s*([-+]?\d+(?:\.\d+)?)/g)) {
    values[match[1]] = Number(match[2]);
  }
  return values;
}

export function parseM669(reply) {
  const values = parseM666(reply);
  const num = '[-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)';
  const pattern = new RegExp(`^([A-Z]):\\s*(${num}),\\s*(${num}),\\s*(${num})\\s*$`, 'gm');
  for (const match of (reply ?? '').matchAll(pattern)) {
    values[match[1]] = match.slice(2).map(Number);
  }
  return values;
}

export function parseEncoderReply(reply) {
  if (typeof reply !== 'string') return [];
  const matches = reply.match(/[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?/g);
  return matches ? matches.map(parseFloat) : [];
}

const getArrayValue = (values, idx, fallback = 1) =>
  (Array.isArray(values) && Number.isFinite(values[idx]) ? values[idx] : (Number.isFinite(values) ? values : fallback));

export function computeMmPerDegree(m666Values, axisIdx) {
  const r = getArrayValue(m666Values.R, axisIdx, null);
  if (!Number.isFinite(r) || r === 0) return null;
  const ma = Math.max(getArrayValue(m666Values.U, axisIdx, 1), 1e-6);
  const lines = Math.max(getArrayValue(m666Values.O, axisIdx, 1), 1e-6);
  const motorGear = Math.max(getArrayValue(m666Values.L, axisIdx, 1), 1e-6);
  const spoolGear = Math.max(getArrayValue(m666Values.H, axisIdx, 1), 1e-6);
  return (2 * Math.PI * r) / ((spoolGear / motorGear) * ma * lines * 360.0);
}

export function motionDurationSeconds(parsed) {
  if (!parsed?.motion?.length) return null;
  let minStart = Infinity;
  let maxEnd = -Infinity;
  for (const item of parsed.motion) {
    if (!item || item.type !== 'Motion') continue;
    const start = Number.isFinite(item.timestamp) ? item.timestamp : 0;
    const end = start
      + (Number.isFinite(item.accelTicks) ? item.accelTicks : 0)
      + (Number.isFinite(item.steadyTicks) ? item.steadyTicks : 0)
      + (Number.isFinite(item.decelTicks) ? item.decelTicks : 0);
    if (start < minStart) minStart = start;
    if (end > maxEnd) maxEnd = end;
  }
  const totalTicks = maxEnd - minStart;
  return Number.isFinite(totalTicks) && totalTicks > 0 ? totalTicks / STEP_CLOCK_HZ_RRF_HOST : null;
}

function parseAxisValues(gcode, axes = null, defaultAxes = 'XYZABCDIJKL') {
  if (typeof gcode !== 'string') return {};
  const axisChars = Array.isArray(axes) && axes.length > 0
    ? axes.map((c) => String(c).toUpperCase()).join('')
    : defaultAxes;
  if (!axisChars) return {};
  const coords = {};
  for (const [, axis, raw] of gcode.matchAll(new RegExp(`\\b([${axisChars}])(-?[0-9]+(?:\\.[0-9]+)?)`, 'gi'))) {
    coords[axis.toUpperCase()] = parseFloat(raw);
  }
  return coords;
}

export function estimateMoveLengthMm(gcode, axes = null) {
  const vals = Object.values(parseAxisValues(gcode, axes)).filter(Number.isFinite);
  return vals.length ? Math.hypot(...vals) : 0;
}

function estimateMoveLengthMmManhattan(gcode, axes = null) {
  return Object.values(parseAxisValues(gcode, axes)).reduce((acc, v) => acc + (Number.isFinite(v) ? Math.abs(v) : 0), 0);
}

export function formatForceValue(value) {
  const num = Number(value);
  return Number.isFinite(num) ? (Math.round(num * 1000) / 1000).toFixed(3).replace(/\.?0+$/, '') : '?';
}

export async function runMoveWithWait(sendFn, gcode, speedup = 1, {
  defaultFeed = DEFAULT_FEED,
  axes = null,
  delayFn = sendFn.simulationClock?.sleep ?? sleep,
} = {}) {
  const debugState = getDebugState(sendFn);
  if (debugState?.enabled) {
    const callSite = parseCallSite(new Error().stack, { skip: 1 });
    const axisList = Array.isArray(debugState.axes) && debugState.axes.length > 0 ? debugState.axes : axes;
    const axisValues = Array.isArray(axisList) && axisList.length > 0 ? parseAxisValues(gcode, axisList, '') : {};
    const lastLengths = Array.isArray(debugState.lastLengths) ? debugState.lastLengths.slice() : null;
    const lastModes = Array.isArray(debugState.lastModes) ? debugState.lastModes : [];
    const isRelative = /\b(?:H2|G91)\b/i.test(gcode);
    const nextLengths = lastLengths ? lastLengths.slice() : null;
    const labels = (Array.isArray(axisList) ? axisList : []).map((rawAxis, idx) => {
      const mode = lastModes[idx];
      if (mode != null && mode !== 'position' && mode !== 'pos') return `(force mode ${formatForceValue(mode)} N)`;
      const deltaOrTarget = axisValues[String(rawAxis).toUpperCase()];
      const current = lastLengths ? lastLengths[idx] : null;
      const next = Number.isFinite(deltaOrTarget)
        ? (isRelative ? (Number.isFinite(current) ? current + deltaOrTarget : null) : deltaOrTarget)
        : (Number.isFinite(current) ? current : null);
      if (Number.isFinite(next)) {
        if (nextLengths) nextLengths[idx] = next;
        return `${next.toFixed(1)} mm`;
      }
      return '?';
    });
    console.log(labels.length > 0
      ? `runMoveWithWait -> [${labels.join(', ')}] from ${formatCallSite(callSite)}`
      : `runMoveWithWait from ${formatCallSite(callSite)}`);
    if (nextLengths) debugState.lastLengths = nextLengths;
  }

  const result = await sendFn(gcode);
  const rawRrf = sendFn.firmware === 'rrf' && /\bH2\b/i.test(gcode);
  if (rawRrf && /^\s*Error:/im.test(result?.reply)) throw new Error(result.reply);
  const durationSeconds = motionDurationSeconds(result);
  if (Number.isFinite(durationSeconds) && durationSeconds > 0) {
    await delayFn(durationSeconds * 1000);
  } else if (sendFn.firmware === 'klipper' && result?.hadMotion) {
    return;
  } else {
    const feedMatch = gcode.match(/\bF([0-9]+(?:\.[0-9]+)?)/i);
    const feed = feedMatch ? parseFloat(feedMatch[1]) : defaultFeed;
    const dist = sendFn.firmware === 'klipper' && /\bH2\b/i.test(gcode)
      ? estimateMoveLengthMmManhattan(gcode, axes)
      : estimateMoveLengthMm(gcode, axes);
    await delayFn(Number.isFinite(feed) && feed > 0 && Number.isFinite(dist) ? (dist / (feed / 60) + 0.1) * 1000 : 500);
  }
  if (rawRrf) {
    const done = await sendFn('M400');
    if (/^\s*Error:/im.test(done?.reply)) throw new Error(done.reply);
  }
}

export function buildRrfSimulatorArgs(port, { machineType = 'slideprinter', preferLineLayerConfig = false } = {}) {
  return ['--vsd', RRF_SIM_VSD_PATH, '-c', resolveRrfSimulatorConfig(machineType, { preferLineLayerConfig }), '--server', '-p', port.toString()];
}

export async function startRrfSimulator({ port = DEFAULT_RRF_PORT, debug = false, machineType = 'slideprinter', preferLineLayerConfig = false } = {}) {
  const args = buildRrfSimulatorArgs(port, { machineType, preferLineLayerConfig });
  const binary = process.env.HP_SIM5_RRF_BINARY || RRF_SIM_BINARY;
  if (!process.env.HP_SIM5_RRF_BINARY) {
    execFileSync('.venv/bin/python', ['scripts/build_test_artifacts.py', 'rrf'], { stdio: ['ignore', 2, 2] });
  }
  const child = spawn(binary, args, { stdio: ['ignore', 'pipe', 'pipe'] });
  if (debug && child?.stdout) child.stdout.on('data', (d) => process.stdout.write(`[rrf_sim] ${d}`));
  if (child?.stderr) child.stderr.on('data', (d) => process.stderr.write(`${debug ? '[rrf_sim] ' : ''}${d}`));
  return child;
}

export function stopProcess(proc) {
  if (!proc || proc.killed) return;
  try { proc.kill('SIGTERM'); } catch { /* best effort */ }
}

export async function sendHpSimReset(bridgeCtx, { quiet = false } = {}) {
  if (!bridgeCtx?.resetSimulation) return;
  await bridgeCtx.resetSimulation();
  if (!quiet) console.log('hp-sim reset acknowledged.');
}

export async function sendHpSimSpeedScale(bridgeCtx, scale, { quiet = false } = {}) {
  if (!bridgeCtx?.broadcast || !Number.isFinite(scale) || scale <= 0 || scale === 1) return;
  bridgeCtx.broadcast({ type: 'set_speed_scale', value: scale });
  if (!quiet) console.log(`Requested hp-sim speed scale: ${scale}x`);
  await sleep(25);
}

export async function sendHpSimPositionTraceMode(bridgeCtx, enabled, { quiet = false } = {}) {
  if (!bridgeCtx?.broadcast) return;
  bridgeCtx.broadcast({ type: 'position_trace_mode', enabled: Boolean(enabled) });
  if (!quiet) console.log(`Requested hp-sim position trace mode: ${enabled ? 'on' : 'off'}.`);
  await sleep(25);
}

export async function sendHpSimSettings(bridgeCtx, settings) {
  bridgeCtx.broadcast({ type: 'simulation_settings', ...settings });
  const response = bridgeCtx.sendEncoderRequest
    ? await bridgeCtx.sendEncoderRequest([], 10000)
    : await bridgeCtx.waitForHpSimConnection();
  const applied = response?.simulationSettings;
  if (bridgeCtx.sendEncoderRequest && !applied) {
    throw new Error('Simulator settings acknowledgement missing; reload the simulator page');
  }
  if (applied?.settingsError) throw new Error(applied.settingsError);
  if (settings.machineType && applied?.machineType !== settings.machineType) {
    throw new Error(applied?.machineType == null
      ? 'Simulator did not acknowledge machine selection; reload the simulator page and use one simulator tab'
      : `Simulator selected ${applied.machineType} instead of ${settings.machineType}`);
  }
  if (settings.physicsSubsteps !== undefined && applied?.physicsSubsteps !== settings.physicsSubsteps) {
    throw new Error(`Simulator did not apply physicsSubsteps=${settings.physicsSubsteps}`);
  }
  for (const key of ['closedLoopMotorsEnabled', 'lineLayeringEnabled']) {
    if (applied && typeof settings[key] === 'boolean' && applied[key] !== settings[key]) {
      throw new Error(`Simulator did not apply ${key}=${settings[key]}`);
    }
  }
  // Reported as a number, or 'perfect'.
  if (applied && settings.closedLoopServoSpeedup !== undefined
      && applied.closedLoopServoSpeedup !== settings.closedLoopServoSpeedup) {
    throw new Error(applied.closedLoopServoSpeedup === undefined
      ? 'Simulator did not acknowledge closedLoopServoSpeedup; reload the simulator page'
      : `Simulator did not apply closedLoopServoSpeedup=${settings.closedLoopServoSpeedup}`);
  }
  if (settings.recordingUrl && applied && (applied.recordingError || !applied.recording)) {
    throw new Error(`Rerun recording could not start: ${applied.recordingError ?? 'not connected'}`);
  }
  if (response?.simulationClock) bridgeCtx.simulationClock?.observe?.(response.simulationClock);
  return applied;
}
