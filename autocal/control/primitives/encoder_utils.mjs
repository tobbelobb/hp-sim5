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

export function sleep(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

export function parseValueList(value) {
  if (value == null) {
    return [];
  }
  if (Array.isArray(value)) {
    return value.map((v) => (Number.isFinite(v) ? v : NaN));
  }
  if (typeof value === 'number') {
    return [value];
  }
  return value
    .split(':')
    .map((part) => parseFloat(part))
    .filter((v) => Number.isFinite(v));
}

export function parseM666(reply) {
  if (typeof reply !== 'string') {
    return {};
  }
  const values = {};
  const regex = /([A-Z])\s*([-0-9.:]+)/g;
  let match = regex.exec(reply);
  while (match) {
    const key = match[1];
    const rawVal = match[2];
    values[key] = rawVal.includes(':')
      ? parseValueList(rawVal)
      : parseFloat(rawVal);
    match = regex.exec(reply);
  }
  return values;
}

export function parseM666_1(reply) {
  if (typeof reply !== 'string' || !/\bM666\.1\b/i.test(reply)) {
    return {};
  }
  const body = reply.replace(/^.*?\bM666\.1\b/i, '');
  const values = {};
  const regex = /([A-Z])\s*([-0-9.:]+)/g;
  let match = regex.exec(body);
  while (match) {
    const key = match[1];
    const rawVal = match[2];
    values[key] = rawVal.includes(':')
      ? parseValueList(rawVal)
      : parseFloat(rawVal);
    match = regex.exec(body);
  }
  return values;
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
  // RRF reports anchors as "A:0.00, -1900.00, -280.00", unlike M666 colon lists.
  const number = '[-+]?(?:\\d+(?:\\.\\d*)?|\\.\\d+)';
  const pattern = new RegExp(`^([A-Z]):\\s*(${number}),\\s*(${number}),\\s*(${number})\\s*$`, 'gm');
  for (const match of (reply ?? '').matchAll(pattern)) {
    values[match[1]] = match.slice(2).map(Number);
  }
  return values;
}

export function parseEncoderReply(reply) {
  if (typeof reply !== 'string') {
    return [];
  }
  const matches = reply.match(/[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?/g);
  if (!matches) {
    return [];
  }
  return matches.map((v) => parseFloat(v));
}

function getArrayValue(values, idx, fallback = 1) {
  if (Array.isArray(values) && Number.isFinite(values[idx])) {
    return values[idx];
  }
  if (Number.isFinite(values)) {
    return values;
  }
  return fallback;
}

export function computeMmPerDegree(m666Values, axisIdx) {
  const radii = m666Values.R;
  const mechAdv = m666Values.U;
  const linesPerSpool = m666Values.O;
  const motorGear = m666Values.L;
  const spoolGear = m666Values.H;

  const r = getArrayValue(radii, axisIdx, null);
  if (!Number.isFinite(r) || r === 0) {
    return null;
  }
  const ma = Math.max(getArrayValue(mechAdv, axisIdx, 1), 1e-6);
  const lines = Math.max(getArrayValue(linesPerSpool, axisIdx, 1), 1e-6);
  const motorGearTeeth = Math.max(getArrayValue(motorGear, axisIdx, 1), 1e-6);
  const spoolGearTeeth = Math.max(getArrayValue(spoolGear, axisIdx, 1), 1e-6);
  const gearFactor = spoolGearTeeth / motorGearTeeth;

  return (2 * Math.PI * r) / (gearFactor * ma * lines * 360.0);
}

export function motionDurationSeconds(parsed) {
  if (!parsed?.motion || parsed.motion.length === 0) {
    return null;
  }
  let minStart = Number.POSITIVE_INFINITY;
  let maxEnd = Number.NEGATIVE_INFINITY;
  for (const item of parsed.motion) {
    if (!item || item.type !== 'Motion') {
      continue;
    }
    const start = Number.isFinite(item.timestamp) ? item.timestamp : 0;
    const end = start
      + (Number.isFinite(item.accelTicks) ? item.accelTicks : 0)
      + (Number.isFinite(item.steadyTicks) ? item.steadyTicks : 0)
      + (Number.isFinite(item.decelTicks) ? item.decelTicks : 0);
    minStart = Math.min(minStart, start);
    maxEnd = Math.max(maxEnd, end);
  }
  if (!Number.isFinite(minStart) || !Number.isFinite(maxEnd) || maxEnd < minStart) {
    return null;
  }
  const totalTicks = maxEnd - minStart;
  if (!Number.isFinite(totalTicks) || totalTicks <= 0) {
    return null;
  }
  return totalTicks / STEP_CLOCK_HZ_RRF_HOST;
}

export function estimateMoveLengthMm(gcode, axes = null) {
  if (typeof gcode !== 'string') {
    return 0;
  }
  const axisChars = Array.isArray(axes) && axes.length > 0
    ? axes.map((c) => String(c).toUpperCase()).join('')
    : 'XYZABCDIJKL';
  const coords = {};
  const regex = new RegExp(`\\b([${axisChars}])(-?[0-9]+(?:\\.[0-9]+)?)`, 'gi');
  let match = regex.exec(gcode);
  while (match) {
    coords[match[1].toUpperCase()] = parseFloat(match[2]);
    match = regex.exec(gcode);
  }
  const values = Object.values(coords);
  if (values.length === 0) {
    return 0;
  }
  const sumSquares = values.reduce((acc, val) => acc + (Number.isFinite(val) ? val * val : 0), 0);
  return Math.sqrt(sumSquares);
}

function estimateMoveLengthMmManhattan(gcode, axes = null) {
  if (typeof gcode !== 'string') {
    return 0;
  }
  const axisChars = Array.isArray(axes) && axes.length > 0
    ? axes.map((c) => String(c).toUpperCase()).join('')
    : 'XYZABCDIJKL';
  const regex = new RegExp(`\\b([${axisChars}])(-?[0-9]+(?:\\.[0-9]+)?)`, 'gi');
  let sumAbs = 0;
  let matched = false;
  let match = regex.exec(gcode);
  while (match) {
    const value = parseFloat(match[2]);
    if (Number.isFinite(value)) {
      sumAbs += Math.abs(value);
      matched = true;
    }
    match = regex.exec(gcode);
  }
  return matched ? sumAbs : 0;
}

function parseAxisValues(gcode, axes) {
  if (typeof gcode !== 'string' || !Array.isArray(axes) || axes.length === 0) {
    return {};
  }
  const axisChars = axes.map((axis) => String(axis).toUpperCase()).join('');
  if (!axisChars) {
    return {};
  }
  const coords = {};
  const regex = new RegExp(`\\b([${axisChars}])(-?[0-9]+(?:\\.[0-9]+)?)`, 'gi');
  let match = regex.exec(gcode);
  while (match) {
    coords[match[1].toUpperCase()] = parseFloat(match[2]);
    match = regex.exec(gcode);
  }
  return coords;
}

function formatForceValue(value) {
  const num = Number(value);
  if (!Number.isFinite(num)) {
    return '?';
  }
  const rounded = Math.round(num * 1000) / 1000;
  const asString = rounded.toFixed(3);
  return asString.replace(/\.?0+$/, '');
}

export async function runMoveWithWait(sendFn, gcode, speedup = 1, {
  defaultFeed = DEFAULT_FEED,
  axes = null,
  delayFn = sendFn.simulationClock?.sleep ?? sleep,
} = {}) {
  const debugState = getDebugState(sendFn);
  if (debugState?.enabled) {
    const callSite = parseCallSite(new Error().stack, { skip: 1 });
    const axisList = Array.isArray(debugState.axes) && debugState.axes.length > 0
      ? debugState.axes
      : axes;
    const axisValues = parseAxisValues(gcode, axisList);
    const lastLengths = Array.isArray(debugState.lastLengths) ? debugState.lastLengths.slice() : null;
    const lastModes = Array.isArray(debugState.lastModes) ? debugState.lastModes : [];
    const isRelative = /\bH2\b/i.test(gcode) || /\bG91\b/i.test(gcode);
    const labels = [];
    let nextLengths = lastLengths ? lastLengths.slice() : null;

    if (Array.isArray(axisList) && axisList.length > 0) {
      for (let idx = 0; idx < axisList.length; idx += 1) {
        const mode = lastModes[idx];
        const isForce = mode !== undefined && mode !== null && mode !== 'position' && mode !== 'pos';
        if (isForce) {
          labels.push(`(force mode ${formatForceValue(mode)} N)`);
          continue;
        }
        const axis = String(axisList[idx]).toUpperCase();
        const deltaOrTarget = axisValues[axis];
        const current = lastLengths ? lastLengths[idx] : null;
        let next = null;
        if (Number.isFinite(deltaOrTarget)) {
          if (isRelative) {
            next = Number.isFinite(current) ? current + deltaOrTarget : null;
          } else {
            next = deltaOrTarget;
          }
        } else if (Number.isFinite(current)) {
          next = current;
        }
        if (Number.isFinite(next)) {
          labels.push(`${next.toFixed(1)} mm`);
          if (nextLengths) {
            nextLengths[idx] = next;
          }
        } else {
          labels.push('?');
        }
      }
    }

    if (labels.length > 0) {
      console.log(`runMoveWithWait -> [${labels.join(', ')}] from ${formatCallSite(callSite)}`);
    } else {
      console.log(`runMoveWithWait from ${formatCallSite(callSite)}`);
    }

    if (nextLengths && debugState) {
      debugState.lastLengths = nextLengths;
    }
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
    await delayFn(Number.isFinite(feed) && feed > 0 && Number.isFinite(dist)
      ? (dist / (feed / 60) + 0.1) * 1000 : 500);
  }
  // The wait advances the collector clock. M203/M201 can make a raw move
  // take longer, and M569.3 and M569.4 don't wait for motion to finish.
  if (rawRrf) {
    const done = await sendFn('M400');
    if (/^\s*Error:/im.test(done?.reply)) throw new Error(done.reply);
  }
}

export function buildRrfSimulatorArgs(
  port,
  {
    machineType = 'slideprinter',
    preferLineLayerConfig = false,
  } = {},
) {
  const simConfig = resolveRrfSimulatorConfig(machineType, { preferLineLayerConfig });
  return ['--vsd', RRF_SIM_VSD_PATH, '-c', simConfig, '--server', '-p', port.toString()];
}

export async function startRrfSimulator({
  port = DEFAULT_RRF_PORT,
  debug = false,
  machineType = 'slideprinter',
  preferLineLayerConfig = false,
} = {}) {
  const args = buildRrfSimulatorArgs(port, { machineType, preferLineLayerConfig });
  const binary = process.env.HP_SIM5_RRF_BINARY || RRF_SIM_BINARY;
  if (!process.env.HP_SIM5_RRF_BINARY) {
    execFileSync('.venv/bin/python', ['scripts/build_test_artifacts.py', 'rrf'], { stdio: ['ignore', 2, 2] });
  }
  const child = spawn(binary, args, { stdio: ['ignore', 'pipe', 'pipe'] });
  if (debug && child?.stdout) {
    child.stdout.on('data', (data) => {
      process.stdout.write(`[rrf_sim] ${data}`);
    });
  }
  if (child?.stderr) {
    child.stderr.on('data', (data) => {
      const prefix = debug ? '[rrf_sim] ' : '';
      process.stderr.write(`${prefix}${data}`);
    });
  }
  return child;
}

export function stopProcess(proc) {
  if (!proc || proc.killed) {
    return;
  }
  try {
    proc.kill('SIGTERM');
  } catch (_err) {
    /* best effort */
  }
}

// Resolves once hp-sim has reset and started a new motion session.
export async function sendHpSimReset(bridgeCtx, { quiet = false } = {}) {
  if (!bridgeCtx?.resetSimulation) {
    return;
  }
  await bridgeCtx.resetSimulation();
  if (!quiet) {
    console.log('hp-sim reset acknowledged.');
  }
}

export async function sendHpSimSpeedScale(bridgeCtx, scale, { quiet = false } = {}) {
  if (!bridgeCtx?.broadcast || !Number.isFinite(scale) || scale <= 0 || scale === 1) {
    return;
  }
  bridgeCtx.broadcast({ type: 'set_speed_scale', value: scale });
  if (!quiet) {
    console.log(`Requested hp-sim speed scale: ${scale}x`);
  }
  await sleep(25);
}

export async function sendHpSimPositionTraceMode(bridgeCtx, enabled, { quiet = false } = {}) {
  if (!bridgeCtx?.broadcast) {
    return;
  }
  bridgeCtx.broadcast({ type: 'position_trace_mode', enabled: Boolean(enabled) });
  if (!quiet) {
    console.log(`Requested hp-sim position trace mode: ${enabled ? 'on' : 'off'}.`);
  }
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
      ? "Simulator did not acknowledge machine selection; reload the simulator page and use one simulator tab"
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
  if (settings.recordingUrl && applied && (applied.recordingError || !applied.recording)) {
    throw new Error(`Rerun recording could not start: ${applied.recordingError ?? 'not connected'}`);
  }
  // Settings can rebuild the scene while the bridge stays connected.
  if (response?.simulationClock) bridgeCtx.simulationClock?.observe?.(response.simulationClock);
  return applied;
}
