import fs from 'node:fs';
import path from 'node:path';
import { createSimulatorTransport } from '../shared/simulatorTransport.mjs';
import {
  computeRelativeEncoderValues,
  formatEncoderReply,
  isEncoderQuery,
  parseM569Tokens,
  splitTerminalLines,
  unpackEncoderResolverResult,
} from '../shared/firmwareBridgeUtils.js';
import { MCU_CLOCK_HZ_KLIPPER_HOST } from './klipperFirmwareModel.js';
import { KlipperMcuCommandPlayer } from './klipperMcuCommandPlayer.js';
import { buildMotorCatalogFromConfig, resolveMotorToken } from './klipperMotorAddressConfig.js';

const DEFAULT_MOTION_IDLE_MS = 650;
const DEFAULT_MOTION_END_TIME_TOLERANCE_S = 0.010;
const DEFAULT_ENCODER_TIMEOUT_MS = 2000;
const DEFAULT_GCODE_SCRIPT_TIMEOUT_MS = 15_000;
const GCODE_SCRIPT_TIMEOUT_MARGIN_MS = 5_000;
// Klippy retains 30 seconds of motion history. Leave room for flushing
// lookahead and for the periodic motion_report callbacks to run.
const MAX_MOTION_HISTORY_WINDOW_S = 25;

// Autocal G1 H2 uses RRF axis letters. Klipper names the same motors
// stepper_a, stepper_b, and so on by anchor index.
const GCODE_AXIS_TO_ANCHOR_INDEX = new Map([...'XYZUVWAB'].map((letter, idx) => [letter, idx]));

function parseRelativeForceMoveGcode(gcode) {
  const text = String(gcode || '').trim();
  if (!/^G0?1\b/i.test(text) || !/\bH2\b/i.test(text)) return null;
  const feedMatch = text.match(/\bF(-?[0-9]+(?:\.[0-9]+)?)/i);
  const feed = feedMatch ? Number.parseFloat(feedMatch[1]) : null;
  const velocityMmPerS = Number.isFinite(feed) && feed > 0 ? feed / 60 : 1;
  const axisMoves = [];
  for (const [, rawAxis, rawDist] of text.matchAll(/\b([A-Za-z])(-?[0-9]+(?:\.[0-9]+)?)/g)) {
    const axis = rawAxis.toUpperCase();
    if (axis === 'G' || axis === 'H' || axis === 'F') continue;
    const distanceMm = Number.parseFloat(rawDist);
    if (Number.isFinite(distanceMm)) axisMoves.push({ axis, distanceMm });
  }
  return axisMoves.length > 0 ? { axisMoves, velocityMmPerS } : null;
}

function estimateForceMoveDurationSeconds(distanceMm, velocityMmPerS, accelMmPerS2 = 0) {
  const dist = Math.abs(Number(distanceMm));
  const vel = Number(velocityMmPerS);
  const acc = Math.max(0, Number(accelMmPerS2));
  if (!Number.isFinite(dist) || !Number.isFinite(vel) || vel <= 0) return null;
  if (!Number.isFinite(acc) || acc <= 0 || dist === 0) return dist / vel;
  const cruiseV = Math.min(vel, Math.sqrt(dist * acc));
  const tAcc = cruiseV / acc;
  return 2 * tAcc + Math.max(0, (dist - tAcc * cruiseV) / cruiseV);
}

function estimateForceMoveScriptDurationSeconds(gcode) {
  const lines = String(gcode || '').split(/\r?\n/).map((l) => l.trim()).filter(Boolean);
  if (lines.length === 0) return null;
  let total = 0;
  for (const line of lines) {
    if (!/^FORCE_MOVE\b/i.test(line)) return null;
    const dist = line.match(/\bDISTANCE=(-?[0-9]+(?:\.[0-9]+)?)/i);
    const vel = line.match(/\bVELOCITY=(-?[0-9]+(?:\.[0-9]+)?)/i);
    const acc = line.match(/\bACCEL=(-?[0-9]+(?:\.[0-9]+)?)/i);
    const dur = estimateForceMoveDurationSeconds(dist?.[1] ?? null, vel?.[1] ?? null, acc?.[1] ?? 0);
    if (!Number.isFinite(dur)) return null;
    total += dur;
  }
  return total;
}

function buildDriverLookupCatalog({ configPath = null, driverToAxis = null } = {}) {
  if (driverToAxis?.stepperDescriptors) return driverToAxis;
  const resolved = typeof configPath === 'string' && configPath.trim() ? path.resolve(configPath) : null;
  return buildMotorCatalogFromConfig(resolved && fs.existsSync(resolved) ? resolved : null);
}

function resolveMotorTokens(tokens, catalog) {
  const resolved = [];
  for (const token of tokens) {
    const entry = resolveMotorToken(token, catalog);
    if (entry.error) return { error: entry.error };
    resolved.push(entry.resolved);
  }
  return { resolved };
}

// dump_stepper reports logical steps. The simulator follows the physical
// direction signal, including dir_pin inversion, just like a .serial capture.
export function toSimulatorStepperBatch(stepperName, batch = {}, { origin = 0, invertDir = false } = {}) {
  const pos = Number(batch.start_mcu_position) || 0;
  const flip = (e) => {
    if (!invertDir) return e;
    if (Array.isArray(e)) return [e[0], -(Number(e[1]) || 0), ...e.slice(2)];
    return e && typeof e === 'object' ? { ...e, count: -(Number(e.count) || 0) } : e;
  };
  return {
    name: stepperName,
    first_clock: batch.first_clock,
    first_time: batch.first_time ?? batch.first_step_time ?? null,
    last_clock: batch.last_clock,
    last_time: batch.last_time ?? batch.last_step_time ?? null,
    start_mcu_position: invertDir ? origin - pos : pos - origin,
    data: Array.isArray(batch.data) ? batch.data.map(flip) : [],
  };
}

function createSettler(session, motionIdleMs) {
  return new Promise((resolve) => {
    let timer = null;
    const finish = () => {
      if (timer) {
        clearTimeout(timer);
        timer = null;
      }
      session.motionSettler = null;
      resolve();
    };
    const arm = () => {
      if (timer) clearTimeout(timer);
      timer = setTimeout(finish, motionIdleMs);
    };
    session.motionSettler = { arm, finish };
    arm();
  });
}

function getTrapqBatchEndTime(batch = {}) {
  let maxEnd = null;
  for (const entry of Array.isArray(batch.data) ? batch.data : []) {
    if (!Array.isArray(entry)) continue;
    const start = Number(entry[0]);
    const dur = Number(entry[1]);
    if (!Number.isFinite(start)) continue;
    const end = start + (Number.isFinite(dur) ? dur : 0);
    maxEnd = Number.isFinite(maxEnd) ? Math.max(maxEnd, end) : end;
  }
  return maxEnd;
}

export function buildKlippyBridgeWsHint(wsPort, { host = 'localhost' } = {}) {
  return `?gcode_ws=ws://${host}:${wsPort}`;
}

export function createKlipperTerminalBridge({
  client,
  klippyState = null,
  wsPort = 8790,
  quiet = false,
  debugLog = null,
  debugTrapq = false,
  onClientChange = null,
  onBroadcast = null,
  motionIdleMs = DEFAULT_MOTION_IDLE_MS,
  motionEndTimeToleranceS = DEFAULT_MOTION_END_TIME_TOLERANCE_S,
  clockHz = MCU_CLOCK_HZ_KLIPPER_HOST,
  dt = 1 / 500,
  configPath = null,
  driverToAxis = null,
  encoderTimeoutMs = DEFAULT_ENCODER_TIMEOUT_MS,
  encoderResolver = null,
} = {}) {
  if (!client) throw new Error('createKlipperTerminalBridge() requires a KlippyApiClient instance.');

  const encoderReferences = new Map();
  // Each simulator session starts at the first reported MCU position for each
  // stepper, independent of how far Klipper has moved since its own startup.
  const mcuOrigins = new Map();
  const stepperTailClocks = new Map();
  const helpers = createSimulatorTransport({
    onReset: () => {
      encoderReferences.clear();
      mcuOrigins.clear();
      stepperTailClocks.clear();
    },
    wsPort, quiet, onClientChange, onBroadcast,
  });

  const catalog = buildDriverLookupCatalog({ configPath, driverToAxis });
  const byAnchorIndex = new Map();
  for (const desc of catalog?.stepperDescriptors || []) {
    if (Number.isInteger(desc?.anchorIndex) && !byAnchorIndex.has(desc.anchorIndex)) {
      byAnchorIndex.set(desc.anchorIndex, desc);
    }
  }

  const rewriteGcodeLine = (gcode) => {
    const parsed = parseRelativeForceMoveGcode(gcode);
    if (!parsed) return gcode;
    const lines = [];
    for (const move of parsed.axisMoves) {
      const idx = GCODE_AXIS_TO_ANCHOR_INDEX.get(move.axis);
      const desc = idx != null ? byAnchorIndex.get(idx) : null;
      if (!desc?.stepperName) return gcode;
      lines.push(`FORCE_MOVE STEPPER=${desc.stepperName} DISTANCE=${move.distanceMm} VELOCITY=${parsed.velocityMmPerS} ACCEL=500`);
    }
    return lines.length > 0 ? lines.join('\n') : gcode;
  };

  const estimateGcodeScriptTimeoutMs = (gcode, fallbackMs = DEFAULT_GCODE_SCRIPT_TIMEOUT_MS) => {
    const maxTimeoutMs = MAX_MOTION_HISTORY_WINDOW_S * 1000;
    const baseTimeoutMs = Number.isFinite(fallbackMs) && fallbackMs > 0
      ? fallbackMs
      : DEFAULT_GCODE_SCRIPT_TIMEOUT_MS;
    const durationSeconds = estimateForceMoveScriptDurationSeconds(gcode);
    if (!Number.isFinite(durationSeconds) || durationSeconds <= 0) {
      return Math.min(maxTimeoutMs, baseTimeoutMs);
    }
    const moveTimeoutMs = Math.ceil(durationSeconds * 1000) + GCODE_SCRIPT_TIMEOUT_MARGIN_MS;
    return Math.min(maxTimeoutMs, Math.max(baseTimeoutMs, moveTimeoutMs));
  };

  const stepperSubs = new Map();
  const trapqSubs = new Map();
  let activeSession = null;
  let resetting = false;
  let needsFirmwareDrain = false;
  let hasRunCommand = false;
  const invalidateMotion = (reason) => {
    needsFirmwareDrain = true;
    helpers.motionGuard.fail(reason);
  };
  const onDisconnect = () => {
    if (hasRunCommand) invalidateMotion('Klippy disconnected during the motion session');
  };
  client.on?.('disconnected', onDisconnect);
  const emitDebug = typeof debugLog === 'function' ? debugLog : () => {};
  const resolveEncoderAngles = typeof encoderResolver === 'function'
    ? encoderResolver
    : helpers.wss
      ? async ({ axes, timeoutMs }) => {
        const res = await helpers.sendEncoderRequest(axes, Number.isFinite(timeoutMs) ? Math.max(1, Math.min(timeoutMs, 5000)) : encoderTimeoutMs);
        return Array.isArray(res?.anglesDeg) ? res : (Array.isArray(res?.angles) ? res.angles : []);
      }
      : null;

  const hasStepperCoverageForPlannedMotion = (session) => {
    const { plannedMotionEndTime, maxStepperLastTime } = session;
    return Number.isFinite(plannedMotionEndTime)
      && Number.isFinite(maxStepperLastTime)
      && maxStepperLastTime >= plannedMotionEndTime - motionEndTimeToleranceS;
  };

  const motionPlayer = new KlipperMcuCommandPlayer({ clockHz });
  motionPlayer.setDt(dt);

  const readFirmwareMotionTime = async () => {
    const response = await client.request('objects/query', {
      objects: { toolhead: ['print_time', 'estimated_print_time'] },
    });
    const { print_time, estimated_print_time } = response?.status?.toolhead ?? {};
    if (!Number.isFinite(print_time) || !Number.isFinite(estimated_print_time)) {
      throw new Error('Klipper did not report its motion clock');
    }
    return Math.max(print_time, estimated_print_time);
  };

  const handleStepperBatch = (stepperName, batch = {}) => {
    emitDebug('api-response', {
      method: 'motion_report/dump_stepper',
      channel: 'async',
      name: stepperName,
      params: batch,
    });
    const session = activeSession;
    if (!session) {
      if (hasRunCommand && !needsFirmwareDrain && batch.data?.some((entry) => (entry?.count ?? entry?.[1]))) {
        invalidateMotion('Klipper reported steps outside a G-code command');
      }
      return;
    }
    session.sawMotion = true;
    const originKey = `${session.motionSession}\n${stepperName}`;
    const first = batch.data?.[0];
    const last = batch.data?.at(-1);
    const previousClock = stepperTailClocks.get(originKey);
    const firstInterval = first?.interval ?? first?.[0];
    // queue_step intervals encode the gap from the previous pulse in 32 bits.
    if ((first?.count ?? first?.[1]) && Number.isFinite(previousClock)
        && Number.isFinite(batch.first_clock) && Number.isFinite(firstInterval)
        && ((batch.first_clock - firstInterval) >>> 0) !== (previousClock >>> 0)) {
      invalidateMotion(`incomplete Klipper step history for ${stepperName}`);
      return;
    }
    // A zero-count record marks a position reset, which can reset the step clock.
    stepperTailClocks.set(originKey, (last?.count ?? last?.[1]) ? batch.last_clock : undefined);
    if (!mcuOrigins.has(originKey)) {
      mcuOrigins.set(originKey, Number(batch.start_mcu_position) || 0);
    }
    session.stepperBatches.push(toSimulatorStepperBatch(stepperName, batch, {
      origin: mcuOrigins.get(originKey),
      invertDir: Boolean(catalog?.stepperByName?.get(stepperName)?.invertDir),
    }));
    const lastTime = Number(batch.last_time ?? batch.last_step_time);
    if (Number.isFinite(lastTime)) {
      session.maxStepperLastTime = Number.isFinite(session.maxStepperLastTime) ? Math.max(session.maxStepperLastTime, lastTime) : lastTime;
    }
    if (session.motionSettler) {
      if (!session.failed && hasStepperCoverageForPlannedMotion(session)) session.motionSettler.finish();
      else session.motionSettler.arm();
    }
  };

  const handleTrapqBatch = (name, batch = {}) => {
    emitDebug('api-response', { method: 'motion_report/dump_trapq', channel: 'async', name, params: batch });
    const session = activeSession;
    if (!session || name !== 'toolhead') return;
    session.sawMotion = true;
    session.trapqBatches.push({ name, data: Array.isArray(batch.data) ? batch.data : [] });
    const endTime = getTrapqBatchEndTime(batch);
    if (Number.isFinite(endTime)) {
      session.plannedMotionEndTime = Number.isFinite(session.plannedMotionEndTime) ? Math.max(session.plannedMotionEndTime, endTime) : endTime;
    }
    if (session.motionSettler && !session.failed && hasStepperCoverageForPlannedMotion(session)) {
      session.motionSettler.finish();
    }
  };

  const syncSubMap = async (names, subMap, method, idPrefix, handler) => {
    const clean = Array.from(new Set((Array.isArray(names) ? names : []).filter((n) => typeof n === 'string' && n.trim()).map((n) => n.trim()))).sort();
    const keep = new Set(clean);
    for (const [name, id] of subMap.entries()) {
      if (!keep.has(name)) {
        client.unsubscribe(id);
        subMap.delete(name);
      }
    }
    for (const name of clean) {
      if (subMap.has(name)) continue;
      const id = `${idPrefix}:${name}`;
      await client.subscribe(method, { name }, (params) => handler(name, params), {
        id,
        onResponse: (result) => emitDebug('api-response', { method, channel: 'initial', name, result }),
      });
      subMap.set(name, id);
    }
  };

  const syncMotionSources = async (steppers = [], trapq = []) => {
    await syncSubMap(steppers, stepperSubs, 'motion_report/dump_stepper', 'sub:motion:stepper', handleStepperBatch);
    const trapqTargets = debugTrapq ? trapq : (Array.isArray(trapq) ? trapq.filter((n) => typeof n === 'string' && n.trim() === 'toolhead') : []);
    await syncSubMap(trapqTargets, trapqSubs, 'motion_report/dump_trapq', 'sub:motion:trapq', handleTrapqBatch);
  };

  const handleGcodeOutput = (response) => {
    const lines = splitTerminalLines(response);
    if (!activeSession) return lines;
    for (const line of lines) activeSession.replyLines.push(line);
    if (activeSession.deferLiveOutput) return [];
    if (lines.length > 0) activeSession.printedLiveOutput = true;
    return lines;
  };

  const maybeOverrideEncoderReply = async (session) => {
    if (!session?.isEncoderQuery || typeof resolveEncoderAngles !== 'function') return null;
    const { tokens, setReference } = parseM569Tokens(session.gcode, /^M569\.3\b/i);
    if (tokens.length === 0) return null;
    const resolvedTokens = resolveMotorTokens(tokens, catalog);
    if (resolvedTokens.error) return resolvedTokens.error;
    const entries = resolvedTokens.resolved.map((desc) => ({
      axis: desc?.axis,
      key: desc?.addressKey || desc?.stepperName || null,
      invertDir: Boolean(desc?.invertDir),
    }));
    const axesForQuery = entries.map((e) => e.axis).filter(Boolean);
    if (axesForQuery.length === 0) return null;

    let unpacked;
    try {
      const result = await resolveEncoderAngles({ axes: axesForQuery, timeoutMs: encoderTimeoutMs, gcode: session.gcode });
      unpacked = unpackEncoderResolverResult(result, {
        setReference,
        expectedCount: tokens.length,
        channels: axesForQuery.map((axis, i) => ({ driver: tokens[i], axis })),
      });
    } catch (_) {
      // An unanswered query must not report Klipper's placeholder as a measurement.
      if (helpers.motionGuard.fault) throw helpers.motionGuard.fault;
      return 'Error: M569.3: Message not received';
    }
    if (!unpacked.anglesDeg?.length) return null;
    if (unpacked.forceObservation) session.forceObservation = unpacked.forceObservation;
    // The encoder reply uses the firmware's logical direction.
    return formatEncoderReply(computeRelativeEncoderValues(entries, unpacked.anglesDeg, encoderReferences, {
      setReference,
      invert: (e) => e.invertDir,
    }));
  };

  const maybeBroadcastForceModeReply = (session) => {
    const { tokens } = parseM569Tokens(session?.gcode, /^M569\.4\b/i);
    if (!tokens.length) return;
    const resolved = resolveMotorTokens(tokens, catalog);
    if (resolved.error) return;
    const replyTokens = session.replyLines.join('\n').split(',').map((t) => t.trim()).filter(Boolean);
    if (replyTokens.length !== resolved.resolved.length) return;
    const commands = [];
    for (let i = 0; i < resolved.resolved.length; i += 1) {
      const desc = resolved.resolved[i];
      const token = replyTokens[i];
      if (!desc?.axis || !token) return;
      const driver = desc.addressKey || desc.stepperName;
      if (/^pos_mode$/i.test(token)) {
        commands.push({ type: 'SetPositionMode', axis: desc.axis, driver, torqueNm: 0, timestamp: Date.now() });
      } else {
        const m = token.match(/^(-?\d+(?:\.\d+)?)\s*Nm$/i);
        if (!m) return;
        commands.push({ type: 'SetTorqueMode', axis: desc.axis, driver, torqueNm: Number.parseFloat(m[1]), timestamp: Date.now() });
      }
    }
    for (const command of commands) {
      helpers.broadcast({ type: 'command', command, gcode: session.gcode, session: session.motionSession });
    }
  };

  const beginCommandSession = (gcode) => {
    const encoderQuery = isEncoderQuery(gcode);
    activeSession = {
      gcode,
      motionSession: helpers.motionGuard.session,
      deferLiveOutput: encoderQuery,
      isEncoderQuery: encoderQuery,
      printedLiveOutput: false,
      replyLines: [],
      sawMotion: false,
      stepperBatches: [],
      trapqBatches: [],
      maxStepperLastTime: null,
      plannedMotionEndTime: null,
      motionSettler: null,
    };
    return activeSession;
  };

  const finalizeCommandSession = async (session) => {
    // A failed script can still have late step batches on axes that are not
    // represented by the toolhead trapq. Give them a full quiet window.
    if ((session.failed || !hasStepperCoverageForPlannedMotion(session))
      && (session.sawMotion || stepperSubs.size > 0)) {
      await createSettler(session, motionIdleMs);
    }
    // Both samples come from Klippy. Wall time alone misses fast file output,
    // where many minutes of motion can expire before the first API batch.
    const firmwareEndTime = await readFirmwareMotionTime();
    const motionElapsed = firmwareEndTime - session.firmwareStartTime;
    if (motionElapsed < 0 || motionElapsed >= MAX_MOTION_HISTORY_WINDOW_S) {
      throw new Error(`Klipper motion history cannot be verified across ${motionElapsed.toFixed(2)} s (limit: ${MAX_MOTION_HISTORY_WINDOW_S} s)`);
    }
    helpers.motionGuard.check();
    if (!session.failed) {
      const encoderReply = await maybeOverrideEncoderReply(session);
      if (typeof encoderReply === 'string' && encoderReply.trim().length > 0) {
        session.replyLines = [encoderReply];
      }
    }
    if (activeSession !== session) throw new Error('Klipper command session closed before motion delivery');
    helpers.motionGuard.check();
    if (!session.failed) maybeBroadcastForceModeReply(session);

    const replyLines = [...session.replyLines];
    const reply = session.failed?.message ?? (replyLines.length > 0 ? replyLines.join('\n') : 'ok');
    if (session.stepperBatches.length > 0) {
      const commands = motionPlayer.playApiSession({
        stepperBatches: session.stepperBatches,
        trapqBatches: session.trapqBatches,
        clockHz,
      });
      if (commands.length > 0) {
        helpers.broadcast({
          type: 'commands',
          commands,
          gcode: session.gcode,
          session: session.motionSession,
        });
      }
    }
    helpers.broadcast({ type: 'reply', gcode: session.gcode, reply });
    activeSession = null;
    return {
      reply,
      replyLines,
      ...(session.forceObservation && { forceObservation: session.forceObservation }),
      hadMotion: session.sawMotion,
      printedLiveOutput: session.printedLiveOutput,
    };
  };

  const abortCommandSession = () => {
    activeSession?.motionSettler?.finish();
    activeSession = null;
  };

  // M400 is serialized behind the script by Klippy's G-code mutex. After it
  // returns, allow motion_report to deliver the final batches from all axes.
  const drainFirmware = () => client.request('gcode/script', { script: 'M400' }, { retryOnDisconnect: false });

  const resetSimulation = async (options) => {
    if (resetting) throw new Error('An hp-sim reset is already in progress');
    resetting = true;
    try {
      if (needsFirmwareDrain) {
        if (activeSession) throw new Error('Wait for the current Klipper command before resetting hp-sim');
        await drainFirmware();
        await new Promise((resolve) => setTimeout(resolve, motionIdleMs));
      }
      await helpers.resetSimulation(options);
      needsFirmwareDrain = false;
    } finally {
      resetting = false;
    }
  };

  const runGcodeCommand = async (gcode, execute) => {
    const trimmed = gcode?.trim?.();
    if (!trimmed) {
      return null;
    }
    // Firmware runs only in a healthy session, never while a reset is outstanding.
    await helpers.motionGuard.ready();
    if (resetting) throw new Error('Wait for the hp-sim reset before sending Klipper G-code');
    if (activeSession) throw new Error('A Klipper G-code command is already running');
    const session = beginCommandSession(trimmed);
    hasRunCommand = true;
    let result;
    try {
      session.firmwareStartTime = await readFirmwareMotionTime();
      helpers.motionGuard.check();
      try {
        await execute();
      } catch (error) {
        if (error?.code !== 'WebRequestError') throw error;
        // Klippy stopped the script at the error. Earlier lines can have
        // scheduled motion, including batches yet to arrive.
        session.failed = error;
        await drainFirmware();
      }
      result = await finalizeCommandSession(session);
      helpers.motionGuard.check();
    } catch (error) {
      invalidateMotion(`Klipper motion could not be confirmed: ${error.message}`);
      throw helpers.motionGuard.fault;
    } finally {
      if (activeSession === session) abortCommandSession();
    }
    if (session.failed) throw session.failed;
    return result;
  };

  if (klippyState) {
    const onSubError = (prefix) => (err) => { if (!quiet) console.error(`${prefix}: ${err.message}`); };
    klippyState.on('motion-sources-changed', ({ steppers, trapq }) => {
      syncMotionSources(steppers, trapq).catch(onSubError('Failed to subscribe to Klipper motion streams'));
    });
    const init = klippyState.getSnapshot?.()?.motionSources || {};
    if ((init.steppers?.length > 0) || (debugTrapq && init.trapq?.length > 0)) {
      syncMotionSources(init.steppers, init.trapq).catch(onSubError('Failed to subscribe to initial Klipper motion streams'));
    }
  }

  const close = () => {
    abortCommandSession();
    client.off?.('disconnected', onDisconnect);
    for (const subMap of [stepperSubs, trapqSubs]) {
      for (const id of subMap.values()) client.unsubscribe(id);
      subMap.clear();
    }
    helpers.close();
  };

  return {
    ...helpers,
    resetSimulation,
    syncMotionSources,
    handleGcodeOutput,
    rewriteGcodeLine,
    estimateGcodeScriptTimeoutMs,
    runGcodeCommand,
    close,
  };
}
