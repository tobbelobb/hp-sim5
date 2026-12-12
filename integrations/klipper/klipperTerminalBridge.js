import { performance } from 'node:perf_hooks';
import fs from 'node:fs';
import path from 'node:path';
import { createSimulatorTransport } from '../shared/simulatorTransport.mjs';
import { replyClockSample } from '../shared/forceObservation.js';
import {
  MCU_CLOCK_HZ_KLIPPER_HOST,
} from './klipperFirmwareModel.js';
import {
  buildMotorCatalogFromConfig,
  resolveMotorToken,
} from './klipperMotorAddressConfig.js';

const DEFAULT_MOTION_IDLE_MS = 650;
const DEFAULT_MOTION_END_TIME_TOLERANCE_S = 0.010;
const DEFAULT_ENCODER_TIMEOUT_MS = 2000;
const DEFAULT_GCODE_SCRIPT_TIMEOUT_MS = 15_000;
const GCODE_SCRIPT_TIMEOUT_MARGIN_MS = 5_000;

function splitTerminalLines(response) {
  return String(response)
    .split(/\r?\n/)
    .map((line) => line.trimEnd())
    .filter((line) => line.length > 0);
}

function parseMotorTokens(gcode) {
  if (typeof gcode !== 'string' || !/^M569\.3\b/i.test(gcode.trim())) {
    return { tokens: [], setReference: false };
  }
  const pMatch = gcode.match(/P([A-Za-z0-9_:\.]+)/i);
  const tokens = pMatch ? pMatch[1].split(':').map((value) => value.trim()).filter(Boolean) : [];
  const setReference = /\bS(?:\s|$|-?[0-9])/i.test(gcode);
  return { tokens, setReference };
}

function isEncoderQuery(gcode) {
  return typeof gcode === 'string' && /^M569\.3\b/i.test(gcode.trim());
}

function parseForceModeCommand(gcode) {
  if (typeof gcode !== 'string' || !/^M569\.4\b/i.test(gcode.trim())) {
    return { tokens: [] };
  }
  const pMatch = gcode.match(/P([A-Za-z0-9_:\.]+)/i);
  const tokens = pMatch ? pMatch[1].split(':').map((value) => value.trim()).filter(Boolean) : [];
  return { tokens };
}

function parseForceModeReplyTokens(replyText) {
  return String(replyText || '')
    .split(',')
    .map((token) => token.trim())
    .filter((token) => token.length > 0);
}

// Autocal sends raw motor moves (G1 H2) with RRF's Hangprinter axis letters:
// anchor i is the i-th of X Y Z U V W A B. Klipper names the same anchor
// stepper_<a + i>, so the letters must be translated by anchor index.
const GCODE_AXIS_TO_ANCHOR_INDEX = new Map([...'XYZUVWAB'].map((letter, index) => [letter, index]));

function normalizeAnchorIndexForGcode(gcodeAxis) {
  const upper = String(gcodeAxis || '').trim().toUpperCase();
  return GCODE_AXIS_TO_ANCHOR_INDEX.has(upper) ? GCODE_AXIS_TO_ANCHOR_INDEX.get(upper) : null;
}

function parseRelativeForceMoveGcode(gcode) {
  const text = String(gcode || '').trim();
  if (!/^G0?1\b/i.test(text) || !/\bH2\b/i.test(text)) {
    return null;
  }
  const feedMatch = text.match(/\bF(-?[0-9]+(?:\.[0-9]+)?)/i);
  const feedMmPerMin = feedMatch ? Number.parseFloat(feedMatch[1]) : null;
  const velocityMmPerS = Number.isFinite(feedMmPerMin) && feedMmPerMin > 0
    ? feedMmPerMin / 60
    : 1;

  const axisMoves = [];
  const axisPattern = /\b([A-Za-z])(-?[0-9]+(?:\.[0-9]+)?)/g;
  let match = axisPattern.exec(text);
  while (match) {
    const axis = String(match[1]).toUpperCase();
    if (axis !== 'G' && axis !== 'H' && axis !== 'F') {
      const distanceMm = Number.parseFloat(match[2]);
      if (Number.isFinite(distanceMm)) {
        axisMoves.push({ axis, distanceMm });
      }
    }
    match = axisPattern.exec(text);
  }

  if (axisMoves.length === 0) {
    return null;
  }

  return {
    axisMoves,
    velocityMmPerS,
  };
}

function estimateForceMoveDurationSeconds(distanceMm, velocityMmPerS, accelMmPerS2 = 0) {
  const distance = Math.abs(Number(distanceMm));
  const velocity = Number(velocityMmPerS);
  const accel = Math.max(0, Number(accelMmPerS2));
  if (!Number.isFinite(distance) || !Number.isFinite(velocity) || velocity <= 0) {
    return null;
  }
  if (!Number.isFinite(accel) || accel <= 0 || distance === 0) {
    return distance / velocity;
  }
  let cruiseVelocity = velocity;
  const maxCruiseV2 = distance * accel;
  if (maxCruiseV2 < (cruiseVelocity ** 2)) {
    cruiseVelocity = Math.sqrt(maxCruiseV2);
  }
  const accelTime = cruiseVelocity / accel;
  const accelDecelDistance = accelTime * cruiseVelocity;
  const cruiseTime = Math.max(0, (distance - accelDecelDistance) / cruiseVelocity);
  return accelTime + cruiseTime + accelTime;
}

function estimateForceMoveScriptDurationSeconds(gcode) {
  const lines = String(gcode || '')
    .split(/\r?\n/)
    .map((line) => line.trim())
    .filter(Boolean);
  if (lines.length === 0) {
    return null;
  }
  let totalDurationSeconds = 0;
  let sawForceMove = false;
  for (const line of lines) {
    if (!/^FORCE_MOVE\b/i.test(line)) {
      return null;
    }
    const distanceMatch = line.match(/\bDISTANCE=(-?[0-9]+(?:\.[0-9]+)?)/i);
    const velocityMatch = line.match(/\bVELOCITY=(-?[0-9]+(?:\.[0-9]+)?)/i);
    const accelMatch = line.match(/\bACCEL=(-?[0-9]+(?:\.[0-9]+)?)/i);
    const durationSeconds = estimateForceMoveDurationSeconds(
      distanceMatch ? Number.parseFloat(distanceMatch[1]) : null,
      velocityMatch ? Number.parseFloat(velocityMatch[1]) : null,
      accelMatch ? Number.parseFloat(accelMatch[1]) : 0,
    );
    if (!Number.isFinite(durationSeconds)) {
      return null;
    }
    totalDurationSeconds += durationSeconds;
    sawForceMove = true;
  }
  return sawForceMove ? totalDurationSeconds : null;
}

function buildDriverLookupCatalog({
  configPath = null,
  driverToAxis = null,
} = {}) {
  if (driverToAxis && typeof driverToAxis === 'object' && driverToAxis.stepperDescriptors) {
    return driverToAxis;
  }
  if (typeof configPath !== 'string' || configPath.trim().length === 0) {
    return buildMotorCatalogFromConfig(null);
  }
  const resolvedConfigPath = path.resolve(configPath);
  return fs.existsSync(resolvedConfigPath)
    ? buildMotorCatalogFromConfig(resolvedConfigPath)
    : buildMotorCatalogFromConfig(null);
}

function resolveMotorTokens(tokens, catalog) {
  const resolved = [];
  for (const token of tokens) {
    const entry = resolveMotorToken(token, catalog);
    if (entry.error) {
      return { error: entry.error };
    }
    resolved.push(entry.resolved);
  }
  return { resolved };
}

// The live API streams Klipper's logical step counts (dump_stepper). The simulator stands
// in for the MCU and the motor, which see the physical direction signal, so an inverted
// stepper (`dir_pin: !...`) turns the other way, exactly as its compiled .serial does.
// `origin` is the session's MCU position for this stepper (see mcuOrigins).
export function toSimulatorStepperBatch(stepperName, batch = {}, { origin = 0, invertDir = false } = {}) {
  const position = Number(batch.start_mcu_position) || 0;
  const flip = (entry) => {
    if (!invertDir) {
      return entry;
    }
    if (Array.isArray(entry)) {
      return [entry[0], -(Number(entry[1]) || 0), ...entry.slice(2)];
    }
    return entry && typeof entry === 'object' ? { ...entry, count: -(Number(entry.count) || 0) } : entry;
  };
  return {
    name: stepperName,
    first_clock: batch.first_clock,
    first_time: batch.first_time ?? batch.first_step_time ?? null,
    last_clock: batch.last_clock,
    last_time: batch.last_time ?? batch.last_step_time ?? null,
    start_mcu_position: invertDir ? origin - position : position - origin,
    data: Array.isArray(batch.data) ? batch.data.map(flip) : [],
  };
}

function formatEncoderReply(values) {
  if (!Array.isArray(values) || values.length === 0) {
    return '[ ]';
  }
  const formatValue = (value) => {
    if (!Number.isFinite(value)) {
      return 'nan';
    }
    return value.toFixed(2);
  };
  return `[${values.map((value) => formatValue(value)).join(', ')}, ]`;
}

function createSettler(session, motionIdleMs, finalize) {
  return new Promise((resolve) => {
    let timer = null;
    const finish = () => {
      if (timer) {
        clearTimeout(timer);
        timer = null;
      }
      finalize();
      resolve();
    };
    const arm = () => {
      if (timer) {
        clearTimeout(timer);
      }
      timer = setTimeout(finish, motionIdleMs);
    };
    session.motionSettler = {
      arm,
      finish,
    };
    arm();
  });
}

function normalizeMotionTime(value) {
  const numeric = Number(value);
  return Number.isFinite(numeric) ? numeric : null;
}

function getStepperBatchLastTime(batch = {}) {
  return normalizeMotionTime(batch.last_time ?? batch.last_step_time);
}

function getTrapqBatchEndTime(batch = {}) {
  const data = Array.isArray(batch.data) ? batch.data : [];
  let maxEndTime = null;
  for (const entry of data) {
    if (!Array.isArray(entry)) {
      continue;
    }
    const startTime = normalizeMotionTime(entry[0]);
    const duration = normalizeMotionTime(entry[1]) ?? 0;
    if (!Number.isFinite(startTime)) {
      continue;
    }
    const endTime = startTime + duration;
    maxEndTime = Number.isFinite(maxEndTime)
      ? Math.max(maxEndTime, endTime)
      : endTime;
  }
  return maxEndTime;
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
  now = () => performance.now(),
  clockHz = MCU_CLOCK_HZ_KLIPPER_HOST,
  configPath = null,
  driverToAxis = null,
  encoderTimeoutMs = DEFAULT_ENCODER_TIMEOUT_MS,
  encoderResolver = null,
} = {}) {
  if (!client) {
    throw new Error('createKlipperTerminalBridge() requires a KlippyApiClient instance.');
  }

  const helpers = createSimulatorTransport({
    // A reset world counts encoder and motor angles from a new zero.
    onReset: () => {
      encoderReferences.clear();
      mcuOrigins.clear();
    },
    wsPort,
    quiet,
    onClientChange,
    onBroadcast,
  });

  const resolvedDriverCatalog = buildDriverLookupCatalog({
    configPath,
    driverToAxis,
  });

  const resolveStepperByAnchorIndex = (() => {
    const byAnchorIndex = new Map();
    const descriptors = Array.isArray(resolvedDriverCatalog?.stepperDescriptors)
      ? resolvedDriverCatalog.stepperDescriptors
      : [];
    for (const descriptor of descriptors) {
      const anchorIndex = descriptor?.anchorIndex;
      if (!Number.isInteger(anchorIndex) || byAnchorIndex.has(anchorIndex)) {
        continue;
      }
      byAnchorIndex.set(anchorIndex, descriptor);
    }
    return (anchorIndex) => byAnchorIndex.get(anchorIndex) || null;
  })();

  const rewriteGcodeLine = (gcode) => {
    const parsed = parseRelativeForceMoveGcode(gcode);
    if (!parsed) {
      return gcode;
    }
    const forceMoveLines = [];
    for (const move of parsed.axisMoves) {
      const anchorIndex = normalizeAnchorIndexForGcode(move.axis);
      const descriptor = anchorIndex === null ? null : resolveStepperByAnchorIndex(anchorIndex);
      if (!descriptor?.stepperName) {
        return gcode;
      }
      forceMoveLines.push(
        `FORCE_MOVE STEPPER=${descriptor.stepperName} DISTANCE=${move.distanceMm} VELOCITY=${parsed.velocityMmPerS} ACCEL=500`,
      );
    }
    if (forceMoveLines.length === 0) {
      return gcode;
    }
    return forceMoveLines.join('\n');
  };

  const estimateGcodeScriptTimeoutMs = (gcode, fallbackMs = DEFAULT_GCODE_SCRIPT_TIMEOUT_MS) => {
    const baseTimeoutMs = Number.isFinite(fallbackMs) && fallbackMs > 0
      ? fallbackMs
      : DEFAULT_GCODE_SCRIPT_TIMEOUT_MS;
    const durationSeconds = estimateForceMoveScriptDurationSeconds(gcode);
    if (!Number.isFinite(durationSeconds) || durationSeconds <= 0) {
      return baseTimeoutMs;
    }
    return Math.max(
      baseTimeoutMs,
      Math.ceil(durationSeconds * 1000) + GCODE_SCRIPT_TIMEOUT_MARGIN_MS,
    );
  };

  const stepperSubscriptionIds = new Map();
  const trapqSubscriptionIds = new Map();
  const encoderReferences = new Map();
  // Klipper counts MCU positions from its own start. The simulator counts a session's
  // motor angles from where each stepper stood when the session began: the start of
  // its first batch in that session. A late batch from an earlier session sets only
  // its own session's origin.
  const mcuOrigins = new Map();
  let activeSession = null;
  const logDebug = typeof debugLog === 'function' ? debugLog : null;
  const resolveEncoderAngles = typeof encoderResolver === 'function'
    ? encoderResolver
    : helpers.wss
      ? async ({ axes, timeoutMs }) => {
        const response = await helpers.sendEncoderRequest(
          axes,
          Number.isFinite(timeoutMs)
            ? Math.max(1, Math.min(timeoutMs, 5000))
            : encoderTimeoutMs,
        );
        if (Array.isArray(response?.anglesDeg)) {
          return response;
        }
        if (Array.isArray(response?.angles)) {
          return response.angles;
        }
        return [];
      }
      : null;

  const emitDebug = (event, payload = {}) => {
    if (!logDebug) {
      return;
    }
    logDebug(event, payload);
  };

  const hasStepperCoverageForPlannedMotion = (session) => {
    if (!session) {
      return false;
    }
    const plannedEndTime = session.plannedMotionEndTime;
    const maxStepperLastTime = session.maxStepperLastTime;
    if (!Number.isFinite(plannedEndTime) || !Number.isFinite(maxStepperLastTime)) {
      return false;
    }
    return maxStepperLastTime >= (plannedEndTime - motionEndTimeToleranceS);
  };

  const ensureMotionSessionStarted = (session) => {
    if (!session || session.motionStreamStarted) {
      return;
    }
    session.motionStreamStarted = true;
    helpers.broadcast({
      type: 'klipper_api_session_start',
      gcode: session.gcode,
      session: session.motionSession,
      clock_hz: clockHz,
    });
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
      return;
    }
    ensureMotionSessionStarted(session);
    const originKey = `${session.motionSession}\n${stepperName}`;
    if (!mcuOrigins.has(originKey)) {
      mcuOrigins.set(originKey, Number(batch.start_mcu_position) || 0);
    }
    helpers.broadcast({
      type: 'klipper_api_stepper_batch',
      gcode: session.gcode,
      session: session.motionSession,
      batch: toSimulatorStepperBatch(stepperName, batch, {
        origin: mcuOrigins.get(originKey),
        invertDir: Boolean(resolvedDriverCatalog?.stepperByName?.get(stepperName)?.invertDir),
      }),
    });
    const lastTime = getStepperBatchLastTime(batch);
    if (Number.isFinite(lastTime)) {
      session.maxStepperLastTime = Number.isFinite(session.maxStepperLastTime)
        ? Math.max(session.maxStepperLastTime, lastTime)
        : lastTime;
    }
    session.lastMotionAt = now();
    if (session.motionSettler) {
      if (hasStepperCoverageForPlannedMotion(session)) {
        session.motionSettler.finish();
        return;
      }
      session.motionSettler.arm();
    }
  };

  const handleTrapqBatch = (trapqName, batch = {}) => {
    emitDebug('api-response', {
      method: 'motion_report/dump_trapq',
      channel: 'async',
      name: trapqName,
      params: batch,
    });
    const session = activeSession;
    if (!session || trapqName !== 'toolhead') {
      return;
    }
    ensureMotionSessionStarted(session);
    helpers.broadcast({
      type: 'klipper_api_trapq_batch',
      gcode: session.gcode,
      session: session.motionSession,
      batch: {
        name: trapqName,
        data: Array.isArray(batch.data) ? batch.data : [],
      },
    });
    const trapqEndTime = getTrapqBatchEndTime(batch);
    if (Number.isFinite(trapqEndTime)) {
      session.plannedMotionEndTime = Number.isFinite(session.plannedMotionEndTime)
        ? Math.max(session.plannedMotionEndTime, trapqEndTime)
        : trapqEndTime;
    }
    if (session.motionSettler && hasStepperCoverageForPlannedMotion(session)) {
      session.motionSettler.finish();
    }
  };

  const syncMotionSources = async (stepperNames = [], trapqNames = []) => {
    const normalized = Array.from(new Set(
      (Array.isArray(stepperNames) ? stepperNames : [])
        .filter((name) => typeof name === 'string' && name.trim().length > 0)
        .map((name) => name.trim()),
    )).sort();
    const nextNames = new Set(normalized);
    const normalizedTrapq = Array.from(new Set(
      (Array.isArray(trapqNames) ? trapqNames : [])
        .filter((name) => typeof name === 'string' && name.trim().length > 0)
        .map((name) => name.trim()),
    )).sort();

    for (const [stepperName, subscriptionId] of stepperSubscriptionIds.entries()) {
      if (nextNames.has(stepperName)) {
        continue;
      }
      client.unsubscribe(subscriptionId);
      stepperSubscriptionIds.delete(stepperName);
    }

    for (const stepperName of normalized) {
      if (stepperSubscriptionIds.has(stepperName)) {
        continue;
      }
      const subscriptionId = `sub:motion:stepper:${stepperName}`;
      await client.subscribe(
        'motion_report/dump_stepper',
        { name: stepperName },
        (params) => handleStepperBatch(stepperName, params),
        {
          id: subscriptionId,
          onResponse: (result) => {
            emitDebug('api-response', {
              method: 'motion_report/dump_stepper',
              channel: 'initial',
              name: stepperName,
              result,
            });
          },
        },
      );
      stepperSubscriptionIds.set(stepperName, subscriptionId);
    }

    const subscribedTrapq = debugTrapq
      ? normalizedTrapq
      : normalizedTrapq.filter((name) => name === 'toolhead');
    const subscribedTrapqNames = new Set(subscribedTrapq);

    if (subscribedTrapq.length === 0) {
      for (const [trapqName, subscriptionId] of trapqSubscriptionIds.entries()) {
        client.unsubscribe(subscriptionId);
        trapqSubscriptionIds.delete(trapqName);
      }
      return;
    }

    for (const [trapqName, subscriptionId] of trapqSubscriptionIds.entries()) {
      if (subscribedTrapqNames.has(trapqName)) {
        continue;
      }
      client.unsubscribe(subscriptionId);
      trapqSubscriptionIds.delete(trapqName);
    }

    for (const trapqName of subscribedTrapq) {
      if (trapqSubscriptionIds.has(trapqName)) {
        continue;
      }
      const subscriptionId = `sub:motion:trapq:${trapqName}`;
      await client.subscribe(
        'motion_report/dump_trapq',
        { name: trapqName },
        (params) => handleTrapqBatch(trapqName, params),
        {
          id: subscriptionId,
          onResponse: (result) => {
            emitDebug('api-response', {
              method: 'motion_report/dump_trapq',
              channel: 'initial',
              name: trapqName,
              result,
            });
          },
        },
      );
      trapqSubscriptionIds.set(trapqName, subscriptionId);
    }
  };

  const handleGcodeOutput = (response) => {
    const lines = splitTerminalLines(response);
    const session = activeSession;
    if (!session) {
      return lines;
    }
    for (const line of lines) {
      session.replyLines.push(line);
    }
    if (session.deferLiveOutput) {
      return [];
    }
    if (lines.length > 0) {
      session.printedLiveOutput = true;
    }
    return lines;
  };

  const maybeOverrideEncoderReply = async (session) => {
    if (!session?.isEncoderQuery || typeof resolveEncoderAngles !== 'function') {
      return null;
    }
    const { tokens, setReference } = parseMotorTokens(session.gcode);
    if (tokens.length === 0) {
      return null;
    }

    const resolvedTokens = resolveMotorTokens(tokens, resolvedDriverCatalog);
    if (resolvedTokens.error) {
      return resolvedTokens.error;
    }
    const axesForQuery = resolvedTokens.resolved
      .map((descriptor) => descriptor?.axis)
      .filter(Boolean);
    if (axesForQuery.length === 0) {
      return null;
    }

    let anglesDeg = null;
    try {
      const resolverResult = await resolveEncoderAngles({
        axes: axesForQuery,
        timeoutMs: encoderTimeoutMs,
        gcode: session.gcode,
      });
      if (Array.isArray(resolverResult)) {
        anglesDeg = resolverResult;
      } else if (resolverResult && Array.isArray(resolverResult.anglesDeg)) {
        anglesDeg = resolverResult.anglesDeg;
        if (resolverResult.forceObservation && !setReference && !resolverResult.sessionError
            && axesForQuery.length === tokens.length && anglesDeg.length === tokens.length
            && anglesDeg.every(Number.isFinite)) {
          const clockSample = replyClockSample(resolverResult.simulationClock);
          session.forceObservation = { ...resolverResult.forceObservation,
            encoder_channels: axesForQuery.map((axis, i) => ({ driver: tokens[i], axis })),
            ...(clockSample && { clock_sample: clockSample }) };
        }
      }
    } catch (error) {
      // Motion that did not run as sent fails the command. An unanswered query never
      // passes Klipper's own placeholder value off as a reading.
      if (helpers.motionGuard.fault) throw helpers.motionGuard.fault;
      return 'Error: M569.3: Message not received';
    }
    if (!anglesDeg || anglesDeg.length === 0) {
      return null;
    }

    const values = [];
    let encoderIdx = 0;
    for (const descriptor of resolvedTokens.resolved) {
      const rawValue = anglesDeg[encoderIdx++];
      const referenceKey = descriptor?.addressKey || descriptor?.stepperName || null;
      if (setReference && referenceKey && Number.isFinite(rawValue)) {
        encoderReferences.set(referenceKey, rawValue);
      }
      const reference = referenceKey && encoderReferences.has(referenceKey)
        ? encoderReferences.get(referenceKey)
        : 0;
      const relative = Number.isFinite(rawValue) ? rawValue - reference : null;
      // Like RRF for a reversed driver, the reply reads in logical (firmware) direction.
      values.push(Number.isFinite(relative) ? (descriptor?.invertDir ? -relative : relative) : null);
    }
    return formatEncoderReply(values);
  };

  const maybeBroadcastForceModeReply = (session) => {
    const { tokens: descriptorTokens } = parseForceModeCommand(session?.gcode);
    if (!descriptorTokens.length) {
      return;
    }
    const resolved = resolveMotorTokens(descriptorTokens, resolvedDriverCatalog);
    if (resolved.error) {
      return;
    }
    const replyTokens = parseForceModeReplyTokens(session.replyLines.join('\n'));
    if (replyTokens.length !== resolved.resolved.length) {
      return;
    }
    const commands = [];
    for (let index = 0; index < resolved.resolved.length; index += 1) {
      const descriptor = resolved.resolved[index];
      const axis = descriptor?.axis;
      const token = replyTokens[index];
      if (!axis || !token) {
        return;
      }
      if (/^pos_mode$/i.test(token)) {
        commands.push({
          type: 'SetPositionMode',
          axis,
          driver: descriptor.addressKey || descriptor.stepperName,
          torqueNm: 0,
          timestamp: Date.now(),
        });
        continue;
      }
      const torqueMatch = token.match(/^(-?\d+(?:\.\d+)?)\s*Nm$/i);
      if (!torqueMatch) {
        return;
      }
      commands.push({
        type: 'SetTorqueMode',
        axis,
        driver: descriptor.addressKey || descriptor.stepperName,
        torqueNm: Number.parseFloat(torqueMatch[1]),
        timestamp: Date.now(),
      });
    }
    for (const command of commands) {
      helpers.broadcast({
        type: 'command',
        command,
        gcode: session.gcode,
        session: session.motionSession,
      });
    }
  };

  const beginCommandSession = (gcode) => {
    const encoderQuery = isEncoderQuery(gcode);
    activeSession = {
      gcode,
      // Klipper's output for this command belongs to the motion session it was sent in.
      motionSession: helpers.motionGuard.session,
      deferLiveOutput: encoderQuery,
      isEncoderQuery: encoderQuery,
      printedLiveOutput: false,
      replyLines: [],
      sawMotion: false,
      lastMotionAt: null,
      maxStepperLastTime: null,
      plannedMotionEndTime: null,
      motionStreamStarted: false,
      motionSettler: null,
    };
    return activeSession;
  };

  const finalizeCommandSession = async (session) => {
    if (!session || activeSession !== session) {
      return {
        reply: 'ok',
        replyLines: [],
        hadMotion: false,
        printedLiveOutput: false,
      };
    }

    if (!hasStepperCoverageForPlannedMotion(session)
      && (session.motionStreamStarted || stepperSubscriptionIds.size > 0)) {
      await createSettler(session, motionIdleMs, () => {
        // Give Klipper's batched motion_report stream one quiet window to deliver
        // any tail queue_step batch that belongs to the just-completed command.
      });
    }

    const replyLines = [...session.replyLines];
    const reply = replyLines.length > 0 ? replyLines.join('\n') : 'ok';
    if (session.motionStreamStarted) {
      helpers.broadcast({
        type: 'klipper_api_session_end',
        gcode: session.gcode,
        session: session.motionSession,
      });
    }
    helpers.broadcast({ type: 'reply', gcode: session.gcode, reply });
    activeSession = null;
    return {
      reply,
      replyLines,
      ...(session.forceObservation && { forceObservation: session.forceObservation }),
      hadMotion: session.motionStreamStarted,
      printedLiveOutput: session.printedLiveOutput,
    };
  };

  const abortCommandSession = () => {
    activeSession = null;
  };

  const runGcodeCommand = async (gcode, execute) => {
    const trimmed = gcode?.trim?.();
    if (!trimmed) {
      return null;
    }
    // Firmware runs only in a healthy session, never while a reset is outstanding.
    await helpers.motionGuard.ready();
    const session = beginCommandSession(trimmed);
    try {
      await execute();
      const encoderReply = await maybeOverrideEncoderReply(session);
      if (typeof encoderReply === 'string' && encoderReply.trim().length > 0) {
        session.replyLines = [encoderReply];
      }
      maybeBroadcastForceModeReply(session);
      const result = await finalizeCommandSession(session);
      helpers.motionGuard.check();
      return result;
    } catch (error) {
      abortCommandSession();
      throw error;
    }
  };

  if (klippyState) {
    klippyState.on('motion-sources-changed', ({ steppers, trapq }) => {
      syncMotionSources(steppers, trapq).catch((error) => {
        if (!quiet) {
          console.error(`Failed to subscribe to Klipper motion streams: ${error.message}`);
        }
      });
    });
    const initialMotionSources = klippyState.getSnapshot?.()?.motionSources || {};
    const initialSteppers = initialMotionSources.steppers;
    const initialTrapq = initialMotionSources.trapq;
    if ((Array.isArray(initialSteppers) && initialSteppers.length > 0)
      || (debugTrapq && Array.isArray(initialTrapq) && initialTrapq.length > 0)) {
      syncMotionSources(initialSteppers, initialTrapq).catch((error) => {
        if (!quiet) {
          console.error(`Failed to subscribe to initial Klipper motion streams: ${error.message}`);
        }
      });
    }
  }

  const close = () => {
    abortCommandSession();
    for (const subscriptionId of stepperSubscriptionIds.values()) {
      client.unsubscribe(subscriptionId);
    }
    stepperSubscriptionIds.clear();
    for (const subscriptionId of trapqSubscriptionIds.values()) {
      client.unsubscribe(subscriptionId);
    }
    trapqSubscriptionIds.clear();
    helpers.close();
  };

  return {
    ...helpers,
    syncMotionSources,
    handleGcodeOutput,
    rewriteGcodeLine,
    estimateGcodeScriptTimeoutMs,
    runGcodeCommand,
    close,
  };
}
