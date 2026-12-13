import { parseEncoderReply, runMoveWithWait, sleep as baseSleep } from '../primitives/encoder_utils.mjs';
import { sampleEncoderNoise } from './encoder_noise.mjs';
import {
  formatCallSite,
  getDebugState,
  parseCallSite,
  updateDebugAngles,
} from '../primitives/debug_trace.mjs';
import {
  projectSimulationWallDeadline, simulationHardWallDeadline,
} from './simulation_deadline.mjs';

// A clock advanced in fractional seconds can report 999.99999998 ms
// for two 500 ms polls. Treat boundaries within one nanosecond as equal.
const CLOCK_EPSILON_MS = 1e-6;
const DEFAULT_STABILITY_POLL_MS = 500;
// A 1500 ms quiet window is more than encoder polls can resolve cheaply: replay of 817
// recorded waits (E07) shows 1000 ms ends 791 of them earlier and saves 490 s of 6756 s
// (7.3%) while moving the recorded angle by <=0.04 deg (p99).
const DEFAULT_STABILITY_WINDOW_MS = 1000;
const DEFAULT_STABILITY_TOLERANCE_DEG = 1.5;
const DEFAULT_VIBRATION_WINDOW_MS = 5000;
const DEFAULT_LOW_FORCE_N = 0.001; // Just pull out more line
const DEFAULT_MID_FORCE_N = 1.0; // Carefully wind in automatically

function formatForceValue(value) {
  const num = Number(value);
  if (!Number.isFinite(num)) {
    return '?';
  }
  const rounded = Math.round(num * 1000) / 1000;
  const asString = rounded.toFixed(3);
  return asString.replace(/\.?0+$/, '');
}

export function buildG92Command(axes) {
  if (!Array.isArray(axes) || axes.length === 0) {
    return 'G92';
  }
  const parts = axes.map((axis) => `${axis}0`);
  return `G92 ${parts.join(' ')}`;
}

export function angleToLength(angleDeg, axisIdx, mmPerDeg) {
  const mmPer = Array.isArray(mmPerDeg) ? mmPerDeg[axisIdx] : null;
  if (!Number.isFinite(mmPer)) {
    return 0;
  }
  return angleDeg * mmPer;
}

function anglesToLengths(anglesDeg, mmPerDeg) {
  if (!Array.isArray(anglesDeg)) {
    return [];
  }
  return anglesDeg.map((angle, idx) => angleToLength(angle, idx, mmPerDeg));
}

function normalizeWaitForStableEncodersArgs(speedupOrOptions, options = {}) {
  const hasOptionsBag = (
    speedupOrOptions
    && typeof speedupOrOptions === 'object'
    && !Array.isArray(speedupOrOptions)
  );
  if (!hasOptionsBag) {
    return {
      speedup: speedupOrOptions,
      options: options && typeof options === 'object' ? options : {},
    };
  }

  const normalizedOptions = {
    ...speedupOrOptions,
    ...(options && typeof options === 'object' ? options : {}),
  };
  const normalizedSpeedup = normalizedOptions.speedup;
  delete normalizedOptions.speedup;
  return {
    speedup: normalizedSpeedup,
    options: normalizedOptions,
  };
}

export class EncoderStabilityTimeoutError extends Error {}

export async function waitForStableEncoders(sendFn, motorIds, speedupOrOptions, options = {}) {
  const {
    speedup,
    options: normalizedOptions,
  } = normalizeWaitForStableEncodersArgs(speedupOrOptions, options);
  const debugState = getDebugState(sendFn);
  if (debugState?.enabled) {
    const callSite = parseCallSite(new Error().stack, { skip: 1 });
    console.log(`waitForStableEncoders called from ${formatCallSite(callSite)}`);
  }
  const {
    pollIntervalMs = DEFAULT_STABILITY_POLL_MS,
    pollIntervalFn = null,
    stableWindowMs = DEFAULT_STABILITY_WINDOW_MS,
    toleranceDeg = DEFAULT_STABILITY_TOLERANCE_DEG,
    vibrationWindowMs = DEFAULT_VIBRATION_WINDOW_MS,
    timeoutMs = sendFn.simulationClock?.settlingTimeoutMs ?? 30000,
    wallTimeoutMs = 120000,
    wallNowFn = () => Date.now(),
    progressIntervalMs = 5000,
    onProgress = message => console.log(message),
    validateAngles = null,
    onSample = null,
    watchMotorIndices = null,
    sleepFn = sendFn.simulationClock?.sleep ?? baseSleep,
    nowFn = sendFn.simulationClock?.now ?? (() => Date.now()),
  } = normalizedOptions;
  const watchedIndices = Array.isArray(watchMotorIndices) && watchMotorIndices.length > 0
    ? watchMotorIndices.filter((idx) => Number.isInteger(idx) && idx >= 0 && idx < motorIds.length)
    : motorIds.map((_, idx) => idx);
  const pollMs = pollIntervalMs;
  const windowMs = Math.max(pollMs * 2, stableWindowMs);
  const vibrationMs = Math.max(windowMs, vibrationWindowMs);
  const tol = Math.max(0, Number.isFinite(toleranceDeg) ? toleranceDeg : DEFAULT_STABILITY_TOLERANCE_DEG);
  await sendFn.simulationClock?.refresh?.();
  const startMs = nowFn();
  const samples = [];
  const wallStart = wallNowFn();
  let lastProgress = wallStart;
  // The wall budget is a floor: extend it by the wall time actually needed for
  // the remaining simulated window whenever the clock has advanced. See
  // simulation_deadline.mjs.
  const hardWallDeadlineMs = simulationHardWallDeadline({
    wallStartMs: wallStart, wallTimeoutMs, clockBudgetMs: timeoutMs,
  });
  let wallDeadlineMs = Math.min(wallStart + wallTimeoutMs, hardWallDeadlineMs);
  let lastWallMs = wallStart;
  let lastClockMs = startMs;

  const isStable = () => {
    if (samples.length < 2) {
      return false;
    }
    const nowMs = samples[samples.length - 1].timestampMs;
    const cutoff = nowMs - windowMs;
    let first = 0;
    // Cover the full quiet window, including its boundary when polls have jitter.
    // Older samples remain available for the longer vibration check.
    while (first + 1 < samples.length && samples[first + 1].timestampMs <= cutoff + CLOCK_EPSILON_MS) {
      first += 1;
    }
    const windowSpan = nowMs - samples[first].timestampMs;
    if (windowSpan + CLOCK_EPSILON_MS < windowMs) {
      return false;
    }
    // Preserve the drift rate allowed by the longer history while returning
    // sooner after a transient. Larger stationary noise can use the vibration check.
    const quietTolerance = tol * windowMs / vibrationMs;
    for (const motorIdx of watchedIndices) {
      let minVal = Number.POSITIVE_INFINITY;
      let maxVal = Number.NEGATIVE_INFINITY;
      for (let i = first; i < samples.length; i += 1) {
        const v = samples[i].anglesDeg[motorIdx];
        if (!Number.isFinite(v)) {
          return false;
        }
        minVal = Math.min(minVal, v);
        maxVal = Math.max(maxVal, v);
      }
      if (maxVal - minVal > quietTolerance + 1e-9) {
        return false;
      }
    }
    return true;
  };

  const isVibrationOnly = () => {
    if (samples.length < 3) {
      return false;
    }
    const cutoff = samples[samples.length - 1].timestampMs - vibrationMs;
    let first = 0;
    while (first + 1 < samples.length && samples[first + 1].timestampMs <= cutoff + CLOCK_EPSILON_MS) first += 1;
    const vibrationSamples = samples.slice(first);
    if (vibrationSamples.length < 3) {
      return false;
    }
    const windowSpan = vibrationSamples[vibrationSamples.length - 1].timestampMs - vibrationSamples[0].timestampMs;
    if (windowSpan + CLOCK_EPSILON_MS < vibrationMs) {
      return false;
    }
    const midpoint = vibrationSamples[0].timestampMs + (windowSpan / 2);
    for (const motorIdx of watchedIndices) {
      let earlySum = 0;
      let lateSum = 0;
      let earlyCount = 0;
      let lateCount = 0;
      for (let i = 0; i < vibrationSamples.length; i += 1) {
        const sample = vibrationSamples[i];
        const value = sample.anglesDeg[motorIdx];
        if (!Number.isFinite(value)) {
          return false;
        }
        if (sample.timestampMs <= midpoint) {
          earlySum += value;
          earlyCount += 1;
        }
        if (sample.timestampMs >= midpoint) {
          lateSum += value;
          lateCount += 1;
        }
      }
      if (earlyCount === 0 || lateCount === 0) {
        return false;
      }
      const earlyMean = earlySum / earlyCount;
      const lateMean = lateSum / lateCount;
      if (Math.abs(lateMean - earlyMean) > tol + 1e-9) {
        return false;
      }
    }
    return true;
  };

  // Poll until encoders have stayed within tolerance for the full stable window.
  // eslint-disable-next-line no-constant-condition
  while (true) {
    // eslint-disable-next-line no-await-in-loop
    const encoderReply = await sendFn(`M569.3 P${motorIds.join(':')}`);
    const anglesDeg = parseEncoderReply(encoderReply?.reply);
    const nowMs = nowFn();
    const wallNowMs = wallNowFn();
    wallDeadlineMs = projectSimulationWallDeadline({
      wallDeadlineMs, hardWallDeadlineMs,
      remainingClockMs: Number.isFinite(timeoutMs) && timeoutMs > 0 ? timeoutMs - (nowMs - startMs) : 0,
      clockAdvancedMs: nowMs - lastClockMs, wallElapsedMs: wallNowMs - lastWallMs, nowMs: wallNowMs,
    });
    lastClockMs = nowMs;
    lastWallMs = wallNowMs;

    if (anglesDeg.length === motorIds.length && anglesDeg.every((v) => Number.isFinite(v))) {
      validateAngles?.(anglesDeg);
      samples.push({ timestampMs: nowMs, anglesDeg });
      onSample?.({ timestampMs: nowMs, anglesDeg: anglesDeg.slice() });
      const cutoff = nowMs - Math.max(windowMs, vibrationMs) - pollMs;
      while (samples.length > 1 && samples[1].timestampMs <= cutoff + CLOCK_EPSILON_MS) {
        samples.shift();
      }
    } else {
      samples.length = 0;
    }

    const stableNow = isStable();
    if (stableNow || isVibrationOnly()) {
      const quietCutoff = samples[samples.length - 1].timestampMs - windowMs;
      const quietSamples = stableNow
        ? samples
          .filter((entry) => entry.timestampMs >= quietCutoff - CLOCK_EPSILON_MS)
          .map((entry) => ({ ...entry, anglesDeg: entry.anglesDeg.slice() }))
        : [];
      const result = {
        anglesDeg: samples[samples.length - 1].anglesDeg.slice(),
        samples: samples.length,
        elapsedMs: nowMs - startMs,
        quietSamples,
      };
      updateDebugAngles(sendFn, result.anglesDeg);
      return result;
    }

    const wallElapsed = wallNowMs - wallStart;
    if (wallNowMs >= wallDeadlineMs) throw new Error('Timed out waiting for encoder stability (wall-clock deadline)');
    if (wallNowFn() - lastProgress >= progressIntervalMs) {
      onProgress(`; waiting for encoder stability: ${(wallElapsed / 1000).toFixed(1)}s wall, ${((nowMs - startMs) / 1000).toFixed(1)}s ${sendFn.simulationClock ? 'simulation' : 'wall'}, ${samples.length} samples`);
      lastProgress = wallNowFn();
    }
    if (Number.isFinite(timeoutMs) && timeoutMs > 0 && nowMs - startMs > timeoutMs) {
      throw new EncoderStabilityTimeoutError(`Timed out waiting for encoder stability after ${Math.round(timeoutMs)}ms`);
    }

    const nextPollMs = typeof pollIntervalFn === 'function'
      ? Math.max(1, Number(pollIntervalFn(nowMs - startMs)) || pollMs)
      : pollMs;
    // eslint-disable-next-line no-await-in-loop
    await sleepFn(nextPollMs, { wallDeadlineMs });
  }
}

export async function getCurrentLengths(sendFn, motorIds, mmPerDeg) {
  const encoderReply = await sendFn(`M569.3 P${motorIds.join(':')}`);
  const anglesDeg = parseEncoderReply(encoderReply?.reply);
  return anglesDeg.map((angle, idx) => angleToLength(angle, idx, mmPerDeg));
}

export async function primeEncoders(sendFn, { motorIds, axes } = {}) {
  await sendFn(`M569.3 P${motorIds.join(':')} S`);
}

export async function applyForceModeState(sendFn, {
  motorIds,
  modes,
} = {}) {
  const forces = [];
  const normalizedModes = [];
  for (let idx = 0; idx < motorIds.length; idx += 1) {
    const rawMode = Array.isArray(modes) ? modes[idx] : modes;
    const mode = typeof rawMode === 'string' ? rawMode.toLowerCase() : rawMode;
    if (mode === 'position' || mode === 'pos' || mode === 0 || mode === 0.0) {
      forces.push('0.0');
      normalizedModes.push('position');
    } else {
      if (Number.isFinite(mode)) {
        forces.push(`${mode}`);
        normalizedModes.push(mode);
      } else {
        throw new Error(`applyForceModeState can't set force ${mode}`);
      }
    }
  }
  if (forces.length === 0) {
    return;
  }
  const debugState = getDebugState(sendFn);
  if (debugState?.enabled) {
    const callSite = parseCallSite(new Error().stack, { skip: 1 });
    const labels = normalizedModes.map((mode) => (
      mode === 'position' ? 'pos_mode' : `${formatForceValue(mode)} N`
    ));
    console.log(`applyForceModeState [${labels.join(', ')}] from ${formatCallSite(callSite)}`);
    debugState.lastModes = normalizedModes.slice();
  }
  await sendFn(`M569.4 P${motorIds.join(':')} T${forces.join(':')}`);
}

// An edge force measured in one geometry can overload held motors elsewhere.
// Use the existing five-times-start preload, bounded by the measured force cap.
export function resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce, preloadMultiplier = 5 } = {}) {
  if (Number.isFinite(sensorCollectionForce)) return sensorCollectionForce;
  const preload = Number.isFinite(forceMid) ? forceMid * preloadMultiplier : forceMax;
  return Number.isFinite(forceMax) ? Math.min(forceMax, preload) : (preload ?? 0);
}

export class FixedAnchorDriftError extends Error {
  constructor(anchor, driftDeg, toleranceDeg) {
    super(`Fixed anchor ${anchor} drifted ${driftDeg.toFixed(3)}deg from its target (limit ${toleranceDeg}deg)`);
    this.anchor = anchor;
    this.driftDeg = driftDeg;
  }
}

export function assertFixedAnchorAngles(anglesDeg, {
  fixedTargetByAnchor, mmPerDeg, toleranceDeg = DEFAULT_STABILITY_TOLERANCE_DEG,
} = {}) {
  for (let idx = 0; idx < (fixedTargetByAnchor?.length ?? 0); idx += 1) {
    const targetMm = fixedTargetByAnchor[idx];
    if (!Number.isFinite(targetMm)) continue;
    const targetDeg = targetMm / mmPerDeg[idx];
    const driftDeg = anglesDeg[idx] - targetDeg;
    if (!Number.isFinite(driftDeg)) throw new Error(`Fixed anchor ${idx} has an invalid encoder/target conversion`);
    if (Math.abs(driftDeg) > toleranceDeg) throw new FixedAnchorDriftError(idx, driftDeg, toleranceDeg);
  }
}

function buildDataPointModes({
  motorIds,
  driveAnchor,
  sensorAnchors,
  fixedAnchors = [],
  forbiddenForceAnchors = [],
  forceMax,
  forceMin,
  forceMid,
  sensorCollectionForce,
  compliantForce,
} = {}) {
  const fixedSet = new Set((fixedAnchors ?? []).filter((idx) => Number.isFinite(idx)));
  const sensorSet = new Set(
    (Array.isArray(sensorAnchors) ? sensorAnchors : [sensorAnchors])
      .filter((idx) => Number.isFinite(idx)),
  );
  const forbidden = new Set((forbiddenForceAnchors ?? []).filter((idx) => Number.isFinite(idx)));
  const fallbackForce = Number.isFinite(forceMid)
    ? forceMid
    : (Number.isFinite(forceMin) ? forceMin : 0);

  const buildModes = (sensorForce) => motorIds.map((_, idx) => {
    if (idx === driveAnchor) {
      return 'position';
    }
    if (fixedSet.has(idx) || forbidden.has(idx)) {
      return 'position';
    }
    if (sensorSet.has(idx)) {
      return sensorForce;
    }
    return Number.isFinite(compliantForce) ? compliantForce : fallbackForce;
  });

  const preloadModes = buildModes(
    Number.isFinite(forceMid)
      ? forceMid * 2.0
      : (Number.isFinite(forceMax) ? forceMax : fallbackForce),
  );
  const measurementSensorForce = resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce });
  // Pull slack out of the sensor line before sampling encoder angles.
  const measurementModes = buildModes(measurementSensorForce);

  return {
    measurementModes,
    measurementSensorForce,
    preloadModes,
  };
}

export async function applyDataPointPreloadModes(sendFn, options = {}) {
  const { motorIds, speedup, settleOptions = {} } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    throw new Error('applyDataPointPreloadModes requires motorIds');
  }
  const { preloadModes } = buildDataPointModes(options);
  await applyForceModeState(sendFn, { motorIds, modes: preloadModes });
  await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  return preloadModes;
}

export async function collectDataPoint(sendFn, options = {}) {
  const {
    motorIds,
    axes,
    mmPerDeg,
    driveAnchor,
    sensorAnchors,
    fixedAnchors = [],
    forbiddenForceAnchors = [],
    forceMax,
    forceMin,
    forceMid,
    sensorCollectionForce,
    compliantForce,
    speedup,
    settleOptions = {},
    recordPoint,
    driveSetpointMm,
    stepIndex,
    stepCount,
    restoreToModeWhenFinished,
    skipReturnModePrep = false,
    settledMeasurement = null,
    settledNoiseStats = null,
    encoderNoiseOptions = null,
  } = options;

  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    throw new Error('collectDataPoint requires motorIds');
  }
  if (!Array.isArray(axes) || axes.length !== motorIds.length) {
    throw new Error('collectDataPoint requires axes mapping');
  }
  if (!Array.isArray(mmPerDeg) || mmPerDeg.length !== motorIds.length) {
    throw new Error('collectDataPoint requires mmPerDeg mapping');
  }

  const debugState = getDebugState(sendFn);
  if (debugState?.enabled) {
    const callSite = parseCallSite(new Error().stack, { skip: 1 });
    console.log(`collectDataPoint called from ${formatCallSite(callSite)}`);
  }

  const {
    measurementModes,
    preloadModes,
  } = buildDataPointModes({
    motorIds,
    driveAnchor,
    sensorAnchors,
    fixedAnchors,
    forbiddenForceAnchors,
    forceMax,
    forceMin,
    forceMid,
    sensorCollectionForce,
    compliantForce,
  });

  // The sweep caller can supply its just-completed quiet check when no motor
  // mode or measurement force changed after that check.
  const reuseMeasurement = settledMeasurement !== null;
  if (settledNoiseStats !== null && !reuseMeasurement) {
    throw new Error('Reusing encoder noise requires its unchanged settled measurement');
  }
  if (!skipReturnModePrep && !reuseMeasurement) {
    await applyForceModeState(sendFn, { motorIds, modes: preloadModes });
    await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  }

  let anglesDeg = null;
  let stableData = null;

  if (reuseMeasurement) {
    stableData = settledMeasurement;
    anglesDeg = stableData.anglesDeg;
    settleOptions.validateAngles?.(anglesDeg);
  } else {
    await applyForceModeState(sendFn, { motorIds, modes: measurementModes });
    stableData = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
    anglesDeg = stableData.anglesDeg;
  }

  let lengths = null;
  if (Array.isArray(anglesDeg)) {
    lengths = anglesDeg.map((angle, idx) => angleToLength(angle, idx, mmPerDeg));
    if (typeof recordPoint === 'function') {
      recordPoint(anglesDeg, driveSetpointMm, stepIndex, stepCount, null);
    }
  }

  let noiseStats = settledNoiseStats;
  if (encoderNoiseOptions && noiseStats === null) {
    noiseStats = await sampleEncoderNoise(sendFn, motorIds, {
      ...encoderNoiseOptions,
      speedup,
    });
  }

  if (restoreToModeWhenFinished !== undefined) {
    await applyForceModeState(sendFn, { motorIds, modes: restoreToModeWhenFinished });
    await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  }

  return {
    stableData,
    anglesDeg,
    lengths,
    noiseStats,
  };
}

export function calculateReturnOrder({ fixedAnchors = [], currentLengths = [] } = {}) {
  const fixedSet = new Set((fixedAnchors ?? []).filter((idx) => Number.isFinite(idx)));
  const others = [];
  for (let idx = 0; idx < currentLengths.length; idx += 1) {
    if (fixedSet.has(idx)) {
      continue;
    }
    const length = Math.abs(Number.isFinite(currentLengths[idx]) ? currentLengths[idx] : 0);
    others.push({ idx, length });
  }
  others.sort((a, b) => b.length - a.length);
  const fixedList = (fixedAnchors ?? []).filter((idx) => Number.isFinite(idx) && idx >= 0);
  return [...others.map((entry) => entry.idx), ...fixedList];
}

function pickClosestToOrigin(lengths, exclude = new Set()) {
  let bestIdx = null;
  let bestDistance = Number.POSITIVE_INFINITY;
  for (let idx = 0; idx < lengths.length; idx += 1) {
    if (exclude.has(idx)) {
      continue;
    }
    const distance = Math.abs(Number.isFinite(lengths[idx]) ? lengths[idx] : 0);
    if (distance < bestDistance) {
      bestDistance = distance;
      bestIdx = idx;
    }
  }
  return bestIdx;
}

function formatAxisDelta(axis, delta) {
  return `${axis}${delta.toFixed(3)}`;
}

// A held motor's commanded position can differ from its encoder: a saturated
// motor stops short and keeps straining towards its command. After a move,
// one correction from the encoders removes any such earlier mismatch. A motor
// still short after it is saturated where it is: its command is backed off past
// the reached length by three times its miss, or `backoffShare` of the distance
// it moved if more, but at most a quarter of that distance, so it holds without
// straining at the edge of what it can reach. The lengths the motors then hold
// are returned.
export async function settleOnTargets(sendFn, {
  motorIds, axes, mmPerDeg, targets, starts, feed, speedup, delayFn,
  toleranceDeg = DEFAULT_STABILITY_TOLERANCE_DEG, backoffShare = 0.02,
} = {}) {
  const read = async () => anglesToLengths((await waitForStableEncoders(sendFn, motorIds, speedup)).anglesDeg, mmPerDeg);
  const missed = lengths => targets.map((target, idx) => Number.isFinite(target)
    && Math.abs(target - lengths[idx]) / mmPerDeg[idx] > toleranceDeg);
  const move = async deltas => {
    const parts = deltas.map((delta, idx) => (delta ? formatAxisDelta(axes[idx], delta) : null)).filter(Boolean);
    if (parts.length > 0) await runMoveWithWait(sendFn, `G1 H2 ${parts.join(' ')} F${feed}`, speedup, { axes, delayFn });
  };
  // A line that reached its target holds the target: force profiles and records are keyed by it.
  const held = lengths => lengths.map((length, idx) => (Number.isFinite(targets[idx]) && !missed(lengths)[idx]
    ? targets[idx] : length));
  let lengths = await read();
  if (!missed(lengths).some(Boolean)) return held(lengths);
  const correction = missed(lengths).map((miss, idx) => (miss ? targets[idx] - lengths[idx] : 0));
  await move(correction);
  lengths = await read();
  const saturated = missed(lengths);
  if (!saturated.some(Boolean)) return held(lengths);
  const commanded = targets.map((target, idx) => target + correction[idx]);
  const backoff = saturated.map((miss, idx) => {
    if (!miss) return 0;
    const direction = Math.sign(targets[idx] - starts[idx]);
    const moved = Math.abs(lengths[idx] - starts[idx]);
    const margin = Math.min(0.25 * moved, Math.max(3 * Math.abs(targets[idx] - lengths[idx]), backoffShare * moved));
    return lengths[idx] - direction * margin - commanded[idx];
  });
  await move(backoff);
  const reached = await read();
  saturated.forEach((miss, idx) => {
    if (!miss) return;
    const expected = commanded[idx] + backoff[idx];
    if (Math.abs(reached[idx] - expected) / mmPerDeg[idx] > toleranceDeg) {
      throw new Error(`Axis ${axes[idx]} cannot hold ${expected.toFixed(3)} mm after backing off from `
        + `${targets[idx].toFixed(3)} mm (encoder ${reached[idx].toFixed(3)} mm)`);
    }
    console.log(`; axis ${axes[idx]} saturated at ${lengths[idx].toFixed(3)} mm on its way to `
      + `${targets[idx].toFixed(3)} mm; holding ${reached[idx].toFixed(3)} mm instead`);
  });
  return held(reached);
}

export async function returnMotorsToOriginOneAtATime(sendFn, options = {}) {
  const {
    motorIds,
    axes,
    mmPerDeg,
    feed,
    speedup,
    delayFn,
    midForce = DEFAULT_MID_FORCE_N,
    fixedAnchors = [],
    forbiddenForceAnchors = [],
    returnFirstAnchors = [],
    settleOptions = {},
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    return [];
  }
  if (!Array.isArray(axes) || axes.length !== motorIds.length) {
    throw new Error('returnMotorsToOriginOneAtATime requires full axes mapping');
  }
  if (!Array.isArray(mmPerDeg) || mmPerDeg.length !== motorIds.length
      || !mmPerDeg.every(value => Number.isFinite(value) && value > 0)) {
    throw new Error('Return to origin requires positive finite encoder conversions');
  }

  // A force trial can still be pulling. Hold the motors before waiting for
  // return coordinates, rather than waiting for the trial force to stop moving.
  await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
  const stableBefore = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  let stableAfter = stableBefore;
  const lengths = anglesToLengths(stableBefore.anglesDeg, mmPerDeg);
  const byDistance = calculateReturnOrder({ fixedAnchors, currentLengths: lengths });
  // Restore carrying lengths before holding them during the remaining returns.
  // A shortened top line and home lengths on multiple low axes are incompatible.
  const first = new Set(returnFirstAnchors);
  const order = [...byDistance.filter(i => first.has(i)), ...byDistance.filter(i => !first.has(i))];
  const forbidden = new Set(forbiddenForceAnchors ?? []);

  for (const anchorIdx of order) {
    const axis = axes[anchorIdx];
    if (!axis) {
      throw new Error(`Missing axis mapping for anchor ${anchorIdx}`);
    }
    const stable = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
    const currentLengths = anglesToLengths(stable.anglesDeg, mmPerDeg);
    const fixedIdx = pickClosestToOrigin(currentLengths, new Set([anchorIdx]));
    const modes = currentLengths.map((_, idx) => {
      if (idx === anchorIdx || idx === fixedIdx || forbidden.has(idx)) {
        return 'position';
      }
      return midForce;
    });
    await applyForceModeState(sendFn, {
      motorIds,
      modes
    });

    const current = currentLengths[anchorIdx] ?? 0;
    const delta = -current;
    if (Math.abs(delta) > 1e-6) {
      await runMoveWithWait(
        sendFn,
        `G1 H2 ${formatAxisDelta(axis, delta)} F${feed}`,
        speedup,
        { axes, delayFn },
      );
    }
    // Also hold after a zero-distance return: its other motors entered force mode.
    // Encoders settle only once every motor holds position.
    const holdAndRead = async () => {
      await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
      stableAfter = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
      return stableAfter.anglesDeg[anchorIdx];
    };
    const toleranceDeg = settleOptions.toleranceDeg ?? DEFAULT_STABILITY_TOLERANCE_DEG;
    let angle = await holdAndRead();
    // The move lands on the firmware's command, which a saturated motor can have
    // left ahead of its encoder: correct once from the encoder, under the return's modes.
    if (Math.abs(delta) > 1e-6 && Number.isFinite(angle) && Math.abs(angle) > toleranceDeg) {
      await applyForceModeState(sendFn, { motorIds, modes });
      await runMoveWithWait(sendFn, `G1 H2 ${formatAxisDelta(axis, -angle * mmPerDeg[anchorIdx])} F${feed}`,
        speedup, { axes, delayFn });
      angle = await holdAndRead();
    }
    // Check this axis before a later return puts it back into force mode. A
    // quiet but unmoved encoder is not evidence that the return succeeded.
    if (!Number.isFinite(angle) || Math.abs(angle) > toleranceDeg) {
      throw new Error(`Return on axis ${axis} did not reach its encoder origin (${angle}deg; limit ${toleranceDeg}deg)`);
    }
  }

  return anglesToLengths(stableAfter.anglesDeg, mmPerDeg);
}

export async function returnMotorsToOriginAllAtOnce(sendFn, options = {}) {
  const {
    motorIds,
    axes,
    mmPerDeg,
    feed,
    speedup,
    delayFn,
    settleOptions = {},
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    return [];
  }
  if (!Array.isArray(axes) || axes.length !== motorIds.length) {
    throw new Error('returnMotorsToOriginAllAtOnce requires full axes mapping');
  }

  await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
  const stableBefore = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  const lengths = anglesToLengths(stableBefore.anglesDeg, mmPerDeg);
  const moveParts = [];
  let maxAbsDelta = 0;
  let sumSq = 0;
  for (let idx = 0; idx < motorIds.length; idx += 1) {
    const axis = axes[idx];
    const current = lengths[idx] ?? 0;
    const delta = -current;
    if (Math.abs(delta) > 1e-6) {
      moveParts.push(formatAxisDelta(axis, delta));
      maxAbsDelta = Math.max(maxAbsDelta, Math.abs(delta));
      sumSq += delta * delta;
    }
  }

  if (moveParts.length === 0) {
    return lengths;
  }

  // RRF scales a multi-axis G1 H2 feed by the Euclidean norm of all axis deltas;
  // normalize so the fastest motor runs at `feed` rather than slowing down by ~sqrt(N).
  const euclideanNorm = Math.sqrt(sumSq);
  const effectiveFeed = Number.isFinite(feed) && feed > 0 && maxAbsDelta > 0 && euclideanNorm > maxAbsDelta
    ? Number((feed * (euclideanNorm / maxAbsDelta)).toFixed(3))
    : feed;

  await runMoveWithWait(
    sendFn,
    `G1 H2 ${moveParts.join(' ')} F${effectiveFeed}`,
    speedup,
    { axes, delayFn },
  );
  await applyForceModeState(sendFn, {
    motorIds,
    modes: motorIds.map(() => 'position'),
  });

  const stableAfter = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  return anglesToLengths(stableAfter.anglesDeg, mmPerDeg);
}

// For idealized straight cables with fixed anchor geometry, convexity of
// Euclidean distance implies linear joint-space return keeps commanded lengths
// >= straight-line geometric distance, reducing intermediate slack relative to
// one-at-a-time returns. Real hardware adds elasticity, friction, spool buildup,
// dynamic lag, and tracking error, so this is a planning heuristic rather than
// a physical guarantee; post-move encoder checks, a single coordinated
// correction, and sequential fallback guard against residual tracking error.
// Klipper uses sequential FORCE_MOVE directly.
export async function returnMotorsToOrigin(sendFn, options = {}) {
  const {
    motorIds,
    axes,
    mmPerDeg,
    feed,
    speedup,
    delayFn,
    settleOptions = {},
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    return [];
  }
  if (!Array.isArray(mmPerDeg) || mmPerDeg.length !== motorIds.length
      || !mmPerDeg.every(value => Number.isFinite(value) && value > 0)) {
    throw new Error('Return to origin requires positive finite encoder conversions');
  }
  if (sendFn?.firmware === 'klipper') {
    return returnMotorsToOriginOneAtATime(sendFn, options);
  }
  const toleranceDeg = settleOptions.toleranceDeg ?? DEFAULT_STABILITY_TOLERANCE_DEG;
  const withinOrigin = (lengths) => (
    Array.isArray(lengths)
    && lengths.length === motorIds.length
    && lengths.every((len, idx) => Number.isFinite(len) && Math.abs(len / mmPerDeg[idx]) <= toleranceDeg)
  );
  // Only the planned transit uses the optional return feed. Keep corrections
  // and sequential recovery at the ordinary collection feed.
  let lengths = await returnMotorsToOriginAllAtOnce(sendFn, {
    motorIds, axes, mmPerDeg, feed: options.returnFeed ?? feed, speedup, delayFn, settleOptions,
  });
  if (withinOrigin(lengths)) {
    return lengths;
  }
  // One coordinated encoder correction handles a stale firmware position after saturation.
  lengths = await returnMotorsToOriginAllAtOnce(sendFn, {
    motorIds, axes, mmPerDeg, feed, speedup, delayFn, settleOptions,
  });
  if (withinOrigin(lengths)) {
    return lengths;
  }
  return returnMotorsToOriginOneAtATime(sendFn, options);
}
