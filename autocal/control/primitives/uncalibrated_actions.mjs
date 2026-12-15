import { formatForceValue, parseEncoderReply, runMoveWithWait, sleep as baseSleep } from '../primitives/encoder_utils.mjs';
import { sampleEncoderNoise } from './encoder_noise.mjs';
import { formatCallSite, getDebugState, parseCallSite, updateDebugAngles } from '../primitives/debug_trace.mjs';
import { projectSimulationWallDeadline, simulationHardWallDeadline } from './simulation_deadline.mjs';

const CLOCK_EPSILON_MS = 1e-6;
const DEFAULT_STABILITY_POLL_MS = 500;
// In E07, replaying 817 recorded waits with a 1000 ms window instead of 1500 ms
// saved 490 of 6756 s (7.3%). The p99 change in sampled angle was at most 0.04 deg.
const DEFAULT_STABILITY_WINDOW_MS = 1000;
const DEFAULT_STABILITY_TOLERANCE_DEG = 1.5;
const DEFAULT_VIBRATION_WINDOW_MS = 5000;
const DEFAULT_MID_FORCE_N = 1.0;

export const buildG92Command = (axes) =>
  (Array.isArray(axes) && axes.length > 0 ? `G92 ${axes.map((a) => `${a}0`).join(' ')}` : 'G92');

export function angleToLength(angleDeg, axisIdx, mmPerDeg) {
  const mmPer = Array.isArray(mmPerDeg) ? mmPerDeg[axisIdx] : null;
  return Number.isFinite(mmPer) ? angleDeg * mmPer : 0;
}

const anglesToLengths = (anglesDeg, mmPerDeg) =>
  (Array.isArray(anglesDeg) ? anglesDeg.map((a, idx) => angleToLength(a, idx, mmPerDeg)) : []);

const formatAxisDelta = (axis, delta) => `${axis}${delta.toFixed(3)}`;

function windowStartIndex(samples, windowMs) {
  const cutoff = samples[samples.length - 1].timestampMs - windowMs;
  let first = 0;
  while (first + 1 < samples.length && samples[first + 1].timestampMs <= cutoff + CLOCK_EPSILON_MS) first += 1;
  return first;
}

export class EncoderStabilityTimeoutError extends Error {}

export async function waitForStableEncoders(sendFn, motorIds, speedupOrOptions, options = {}) {
  const hasBag = speedupOrOptions && typeof speedupOrOptions === 'object' && !Array.isArray(speedupOrOptions);
  const normalizedOptions = hasBag
    ? { ...speedupOrOptions, ...(options && typeof options === 'object' ? options : {}) }
    : (options && typeof options === 'object' ? options : {});
  if (hasBag) delete normalizedOptions.speedup;

  if (getDebugState(sendFn)?.enabled) {
    console.log(`waitForStableEncoders called from ${formatCallSite(parseCallSite(new Error().stack, { skip: 1 }))}`);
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
    onProgress = (msg) => console.log(msg),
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
  const hardWallDeadlineMs = simulationHardWallDeadline({ wallStartMs: wallStart, wallTimeoutMs, clockBudgetMs: timeoutMs });
  let wallDeadlineMs = Math.min(wallStart + wallTimeoutMs, hardWallDeadlineMs);
  let lastWallMs = wallStart;
  let lastClockMs = startMs;

  const isStable = () => {
    if (samples.length < 2) return false;
    const first = windowStartIndex(samples, windowMs);
    if (samples[samples.length - 1].timestampMs - samples[first].timestampMs + CLOCK_EPSILON_MS < windowMs) return false;
    const quietTol = (tol * windowMs) / vibrationMs;
    for (const motorIdx of watchedIndices) {
      let minVal = Infinity;
      let maxVal = -Infinity;
      for (let i = first; i < samples.length; i += 1) {
        const v = samples[i].anglesDeg[motorIdx];
        if (!Number.isFinite(v)) return false;
        if (v < minVal) minVal = v;
        if (v > maxVal) maxVal = v;
      }
      if (maxVal - minVal > quietTol + 1e-9) return false;
    }
    return true;
  };

  const isVibrationOnly = () => {
    if (samples.length < 3) return false;
    const vibSamples = samples.slice(windowStartIndex(samples, vibrationMs));
    if (vibSamples.length < 3) return false;
    const span = vibSamples[vibSamples.length - 1].timestampMs - vibSamples[0].timestampMs;
    if (span + CLOCK_EPSILON_MS < vibrationMs) return false;
    const midpoint = vibSamples[0].timestampMs + span / 2;
    for (const motorIdx of watchedIndices) {
      let earlySum = 0; let lateSum = 0; let earlyCount = 0; let lateCount = 0;
      for (const sample of vibSamples) {
        const v = sample.anglesDeg[motorIdx];
        if (!Number.isFinite(v)) return false;
        if (sample.timestampMs <= midpoint) { earlySum += v; earlyCount += 1; }
        if (sample.timestampMs >= midpoint) { lateSum += v; lateCount += 1; }
      }
      if (!earlyCount || !lateCount || Math.abs(lateSum / lateCount - earlySum / earlyCount) > tol + 1e-9) return false;
    }
    return true;
  };

  while (true) {
    const anglesDeg = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
    const nowMs = nowFn();
    const wallNowMs = wallNowFn();
    wallDeadlineMs = projectSimulationWallDeadline({
      wallDeadlineMs, hardWallDeadlineMs,
      remainingClockMs: Number.isFinite(timeoutMs) && timeoutMs > 0 ? timeoutMs - (nowMs - startMs) : 0,
      clockAdvancedMs: nowMs - lastClockMs, wallElapsedMs: wallNowMs - lastWallMs, nowMs: wallNowMs,
    });
    lastClockMs = nowMs;
    lastWallMs = wallNowMs;

    if (anglesDeg.length === motorIds.length && anglesDeg.every(Number.isFinite)) {
      validateAngles?.(anglesDeg);
      samples.push({ timestampMs: nowMs, anglesDeg });
      onSample?.({ timestampMs: nowMs, anglesDeg: anglesDeg.slice() });
      const cutoff = nowMs - Math.max(windowMs, vibrationMs) - pollMs;
      while (samples.length > 1 && samples[1].timestampMs <= cutoff + CLOCK_EPSILON_MS) samples.shift();
    } else {
      samples.length = 0;
    }

    const stableNow = isStable();
    if (stableNow || isVibrationOnly()) {
      const quietCutoff = samples[samples.length - 1].timestampMs - windowMs;
      const result = {
        anglesDeg: samples[samples.length - 1].anglesDeg.slice(),
        samples: samples.length,
        elapsedMs: nowMs - startMs,
        quietSamples: stableNow
          ? samples.filter((e) => e.timestampMs >= quietCutoff - CLOCK_EPSILON_MS).map((e) => ({ ...e, anglesDeg: e.anglesDeg.slice() }))
          : [],
      };
      updateDebugAngles(sendFn, result.anglesDeg);
      return result;
    }

    if (wallNowMs >= wallDeadlineMs) throw new Error('Timed out waiting for encoder stability (wall-clock deadline)');
    if (wallNowFn() - lastProgress >= progressIntervalMs) {
      onProgress(`; waiting for encoder stability: ${((wallNowMs - wallStart) / 1000).toFixed(1)}s wall, ${((nowMs - startMs) / 1000).toFixed(1)}s ${sendFn.simulationClock ? 'simulation' : 'wall'}, ${samples.length} samples`);
      lastProgress = wallNowFn();
    }
    if (Number.isFinite(timeoutMs) && timeoutMs > 0 && nowMs - startMs > timeoutMs) {
      throw new EncoderStabilityTimeoutError(`Timed out waiting for encoder stability after ${Math.round(timeoutMs)}ms`);
    }
    const nextPollMs = typeof pollIntervalFn === 'function'
      ? Math.max(1, Number(pollIntervalFn(nowMs - startMs)) || pollMs)
      : pollMs;
    await sleepFn(nextPollMs, { wallDeadlineMs });
  }
}

export async function getCurrentLengths(sendFn, motorIds, mmPerDeg) {
  return anglesToLengths(parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply), mmPerDeg);
}

export async function primeEncoders(sendFn, { motorIds } = {}) {
  await sendFn(`M569.3 P${motorIds.join(':')} S`);
}

export async function applyForceModeState(sendFn, { motorIds, modes } = {}) {
  const forces = [];
  const normalizedModes = [];
  for (let idx = 0; idx < motorIds.length; idx += 1) {
    const raw = Array.isArray(modes) ? modes[idx] : modes;
    const mode = typeof raw === 'string' ? raw.toLowerCase() : raw;
    if (mode === 'position' || mode === 'pos' || mode === 0) {
      forces.push('0.0');
      normalizedModes.push('position');
    } else if (Number.isFinite(mode)) {
      forces.push(`${mode}`);
      normalizedModes.push(mode);
    } else {
      throw new Error(`applyForceModeState can't set force ${mode}`);
    }
  }
  if (forces.length === 0) return;
  const debugState = getDebugState(sendFn);
  if (debugState?.enabled) {
    const labels = normalizedModes.map((m) => (m === 'position' ? 'pos_mode' : `${formatForceValue(m)} N`));
    console.log(`applyForceModeState [${labels.join(', ')}] from ${formatCallSite(parseCallSite(new Error().stack, { skip: 1 }))}`);
    debugState.lastModes = normalizedModes.slice();
  }
  await sendFn(`M569.4 P${motorIds.join(':')} T${forces.join(':')}`);
}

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
    const driftDeg = anglesDeg[idx] - targetMm / mmPerDeg[idx];
    if (!Number.isFinite(driftDeg)) throw new Error(`Fixed anchor ${idx} has an invalid encoder/target conversion`);
    if (Math.abs(driftDeg) > toleranceDeg) throw new FixedAnchorDriftError(idx, driftDeg, toleranceDeg);
  }
}

function buildDataPointModes({
  motorIds, driveAnchor, sensorAnchors, fixedAnchors = [], forbiddenForceAnchors = [],
  forceMax, forceMin, forceMid, sensorCollectionForce, compliantForce,
} = {}) {
  const fixedSet = new Set((fixedAnchors ?? []).filter(Number.isFinite));
  const sensorSet = new Set((Array.isArray(sensorAnchors) ? sensorAnchors : [sensorAnchors]).filter(Number.isFinite));
  const forbidden = new Set((forbiddenForceAnchors ?? []).filter(Number.isFinite));
  const fallback = Number.isFinite(forceMid) ? forceMid : (Number.isFinite(forceMin) ? forceMin : 0);
  const buildModes = (sensorForce) => motorIds.map((_, idx) => {
    if (idx === driveAnchor || fixedSet.has(idx) || forbidden.has(idx)) return 'position';
    return sensorSet.has(idx) ? sensorForce : (Number.isFinite(compliantForce) ? compliantForce : fallback);
  });
  const measurementSensorForce = resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce });
  return {
    measurementModes: buildModes(measurementSensorForce),
    measurementSensorForce,
    preloadModes: buildModes(Number.isFinite(forceMid) ? forceMid * 2.0 : (Number.isFinite(forceMax) ? forceMax : fallback)),
  };
}

export async function applyDataPointPreloadModes(sendFn, options = {}) {
  const { motorIds, speedup, settleOptions = {} } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) throw new Error('applyDataPointPreloadModes requires motorIds');
  const { preloadModes } = buildDataPointModes(options);
  await applyForceModeState(sendFn, { motorIds, modes: preloadModes });
  await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  return preloadModes;
}

export async function collectDataPoint(sendFn, options = {}) {
  const {
    motorIds, axes, mmPerDeg, speedup, settleOptions = {},
    recordPoint, driveSetpointMm, stepIndex, stepCount, restoreToModeWhenFinished,
    skipReturnModePrep = false, settledMeasurement = null, settledNoiseStats = null, encoderNoiseOptions = null,
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) throw new Error('collectDataPoint requires motorIds');
  if (!Array.isArray(axes) || axes.length !== motorIds.length) throw new Error('collectDataPoint requires axes mapping');
  if (!Array.isArray(mmPerDeg) || mmPerDeg.length !== motorIds.length) throw new Error('collectDataPoint requires mmPerDeg mapping');

  if (getDebugState(sendFn)?.enabled) {
    console.log(`collectDataPoint called from ${formatCallSite(parseCallSite(new Error().stack, { skip: 1 }))}`);
  }
  const { measurementModes, preloadModes } = buildDataPointModes(options);
  const reuseMeasurement = settledMeasurement !== null;
  if (settledNoiseStats !== null && !reuseMeasurement) {
    throw new Error('Reusing encoder noise requires its unchanged settled measurement');
  }
  if (!skipReturnModePrep && !reuseMeasurement) {
    await applyForceModeState(sendFn, { motorIds, modes: preloadModes });
    await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  }

  let stableData;
  if (reuseMeasurement) {
    stableData = settledMeasurement;
    settleOptions.validateAngles?.(stableData.anglesDeg);
  } else {
    await applyForceModeState(sendFn, { motorIds, modes: measurementModes });
    stableData = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  }
  const anglesDeg = stableData.anglesDeg;
  const lengths = Array.isArray(anglesDeg) ? anglesToLengths(anglesDeg, mmPerDeg) : null;
  if (Array.isArray(anglesDeg) && typeof recordPoint === 'function') {
    recordPoint(anglesDeg, driveSetpointMm, stepIndex, stepCount, null);
  }
  let noiseStats = settledNoiseStats;
  if (encoderNoiseOptions && noiseStats === null) {
    noiseStats = await sampleEncoderNoise(sendFn, motorIds, { ...encoderNoiseOptions, speedup });
  }
  if (restoreToModeWhenFinished !== undefined) {
    await applyForceModeState(sendFn, { motorIds, modes: restoreToModeWhenFinished });
    await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  }
  return { stableData, anglesDeg, lengths, noiseStats };
}

export function calculateReturnOrder({ fixedAnchors = [], currentLengths = [] } = {}) {
  const fixedSet = new Set((fixedAnchors ?? []).filter(Number.isFinite));
  const others = currentLengths
    .map((len, idx) => ({ idx, length: Math.abs(Number.isFinite(len) ? len : 0) }))
    .filter(({ idx }) => !fixedSet.has(idx))
    .sort((a, b) => b.length - a.length)
    .map(({ idx }) => idx);
  return [...others, ...(fixedAnchors ?? []).filter((idx) => Number.isFinite(idx) && idx >= 0)];
}

function pickClosestToOrigin(lengths, excludeIdx) {
  let bestIdx = null;
  let bestDistance = Infinity;
  for (let idx = 0; idx < lengths.length; idx += 1) {
    if (idx === excludeIdx) continue;
    const distance = Math.abs(Number.isFinite(lengths[idx]) ? lengths[idx] : 0);
    if (distance < bestDistance) { bestDistance = distance; bestIdx = idx; }
  }
  return bestIdx;
}

export async function settleOnTargets(sendFn, {
  motorIds, axes, mmPerDeg, targets, starts, feed, speedup, delayFn,
  toleranceDeg = DEFAULT_STABILITY_TOLERANCE_DEG, backoffShare = 0.02,
} = {}) {
  const read = async () => anglesToLengths((await waitForStableEncoders(sendFn, motorIds, speedup)).anglesDeg, mmPerDeg);
  const missed = (lengths) => targets.map((t, idx) => Number.isFinite(t) && Math.abs(t - lengths[idx]) / mmPerDeg[idx] > toleranceDeg);
  const move = async (deltas) => {
    const parts = deltas.map((d, idx) => (d ? formatAxisDelta(axes[idx], d) : null)).filter(Boolean);
    if (parts.length > 0) await runMoveWithWait(sendFn, `G1 H2 ${parts.join(' ')} F${feed}`, speedup, { axes, delayFn });
  };
  const held = (lengths) => lengths.map((len, idx) => (Number.isFinite(targets[idx]) && !missed(lengths)[idx] ? targets[idx] : len));

  let lengths = await read();
  if (!missed(lengths).some(Boolean)) return held(lengths);
  const correction = missed(lengths).map((miss, idx) => (miss ? targets[idx] - lengths[idx] : 0));
  await move(correction);
  lengths = await read();
  const saturated = missed(lengths);
  if (!saturated.some(Boolean)) return held(lengths);

  const commanded = targets.map((t, idx) => t + correction[idx]);
  const backoff = saturated.map((miss, idx) => {
    if (!miss) return 0;
    const moved = Math.abs(lengths[idx] - starts[idx]);
    const margin = Math.min(0.25 * moved, Math.max(3 * Math.abs(targets[idx] - lengths[idx]), backoffShare * moved));
    return lengths[idx] - Math.sign(targets[idx] - starts[idx]) * margin - commanded[idx];
  });
  await move(backoff);
  const reached = await read();
  saturated.forEach((miss, idx) => {
    if (!miss) return;
    const expected = commanded[idx] + backoff[idx];
    if (Math.abs(reached[idx] - expected) / mmPerDeg[idx] > toleranceDeg) {
      throw new Error(`Axis ${axes[idx]} cannot hold ${expected.toFixed(3)} mm after backing off from ${targets[idx].toFixed(3)} mm (encoder ${reached[idx].toFixed(3)} mm)`);
    }
    console.log(`; axis ${axes[idx]} saturated at ${lengths[idx].toFixed(3)} mm on its way to ${targets[idx].toFixed(3)} mm; holding ${reached[idx].toFixed(3)} mm instead`);
  });
  return held(reached);
}

export async function returnMotorsToOriginOneAtATime(sendFn, options = {}) {
  const {
    motorIds, axes, mmPerDeg, feed, speedup, delayFn, midForce = DEFAULT_MID_FORCE_N,
    fixedAnchors = [], forbiddenForceAnchors = [], returnFirstAnchors = [], settleOptions = {},
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) return [];
  if (!Array.isArray(axes) || axes.length !== motorIds.length) throw new Error('returnMotorsToOriginOneAtATime requires full axes mapping');
  if (!Array.isArray(mmPerDeg) || mmPerDeg.length !== motorIds.length || !mmPerDeg.every((v) => Number.isFinite(v) && v > 0)) {
    throw new Error('Return to origin requires positive finite encoder conversions');
  }

  const allPos = motorIds.map(() => 'position');
  await applyForceModeState(sendFn, { motorIds, modes: allPos });
  let stableAfter = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
  const byDistance = calculateReturnOrder({ fixedAnchors, currentLengths: anglesToLengths(stableAfter.anglesDeg, mmPerDeg) });
  const first = new Set(returnFirstAnchors);
  const order = [...byDistance.filter((i) => first.has(i)), ...byDistance.filter((i) => !first.has(i))];
  const forbidden = new Set(forbiddenForceAnchors ?? []);
  const toleranceDeg = settleOptions.toleranceDeg ?? DEFAULT_STABILITY_TOLERANCE_DEG;

  for (const anchorIdx of order) {
    const axis = axes[anchorIdx];
    if (!axis) throw new Error(`Missing axis mapping for anchor ${anchorIdx}`);
    const currentLengths = anglesToLengths((await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions)).anglesDeg, mmPerDeg);
    const fixedIdx = pickClosestToOrigin(currentLengths, anchorIdx);
    const modes = currentLengths.map((_, idx) => (idx === anchorIdx || idx === fixedIdx || forbidden.has(idx) ? 'position' : midForce));
    await applyForceModeState(sendFn, { motorIds, modes });

    const delta = -(currentLengths[anchorIdx] ?? 0);
    if (Math.abs(delta) > 1e-6) {
      await runMoveWithWait(sendFn, `G1 H2 ${formatAxisDelta(axis, delta)} F${feed}`, speedup, { axes, delayFn });
    }
    const holdAndRead = async () => {
      await applyForceModeState(sendFn, { motorIds, modes: allPos });
      stableAfter = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
      return stableAfter.anglesDeg[anchorIdx];
    };
    let angle = await holdAndRead();
    if (Math.abs(delta) > 1e-6 && Number.isFinite(angle) && Math.abs(angle) > toleranceDeg) {
      await applyForceModeState(sendFn, { motorIds, modes });
      await runMoveWithWait(sendFn, `G1 H2 ${formatAxisDelta(axis, -angle * mmPerDeg[anchorIdx])} F${feed}`, speedup, { axes, delayFn });
      angle = await holdAndRead();
    }
    if (!Number.isFinite(angle) || Math.abs(angle) > toleranceDeg) {
      throw new Error(`Return on axis ${axis} did not reach its encoder origin (${angle}deg; limit ${toleranceDeg}deg)`);
    }
  }
  return anglesToLengths(stableAfter.anglesDeg, mmPerDeg);
}

export async function returnMotorsToOriginAllAtOnce(sendFn, options = {}) {
  const { motorIds, axes, mmPerDeg, feed, speedup, delayFn, settleOptions = {} } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) return [];
  if (!Array.isArray(axes) || axes.length !== motorIds.length) throw new Error('returnMotorsToOriginAllAtOnce requires full axes mapping');

  const allPos = motorIds.map(() => 'position');
  await applyForceModeState(sendFn, { motorIds, modes: allPos });
  const lengths = anglesToLengths((await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions)).anglesDeg, mmPerDeg);
  const moveParts = [];
  let maxAbsDelta = 0;
  let sumSq = 0;
  for (let idx = 0; idx < motorIds.length; idx += 1) {
    const delta = -(lengths[idx] ?? 0);
    if (Math.abs(delta) > 1e-6) {
      moveParts.push(formatAxisDelta(axes[idx], delta));
      maxAbsDelta = Math.max(maxAbsDelta, Math.abs(delta));
      sumSq += delta * delta;
    }
  }
  if (moveParts.length === 0) return lengths;

  const norm = Math.sqrt(sumSq);
  const effectiveFeed = Number.isFinite(feed) && feed > 0 && maxAbsDelta > 0 && norm > maxAbsDelta
    ? Number((feed * (norm / maxAbsDelta)).toFixed(3))
    : feed;
  await runMoveWithWait(sendFn, `G1 H2 ${moveParts.join(' ')} F${effectiveFeed}`, speedup, { axes, delayFn });
  await applyForceModeState(sendFn, { motorIds, modes: allPos });
  return anglesToLengths((await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions)).anglesDeg, mmPerDeg);
}

// Moving the winches together can reduce excess payout on lines that would otherwise
// wait their turn during a sequential return. Even with ideal straight cables,
// interpolated cable lengths can exceed the geometric distance. Stretch, friction,
// spool buildup and tracking error further affect tension. The encoder checks
// verify return position and trigger correction or fallback if needed.
export async function returnMotorsToOrigin(sendFn, options = {}) {
  const { motorIds, axes, mmPerDeg, feed, speedup, delayFn, settleOptions = {} } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) return [];
  if (!Array.isArray(mmPerDeg) || mmPerDeg.length !== motorIds.length || !mmPerDeg.every((v) => Number.isFinite(v) && v > 0)) {
    throw new Error('Return to origin requires positive finite encoder conversions');
  }
  if (sendFn?.firmware === 'klipper') return returnMotorsToOriginOneAtATime(sendFn, options);
  const toleranceDeg = settleOptions.toleranceDeg ?? DEFAULT_STABILITY_TOLERANCE_DEG;
  const withinOrigin = (lengths) =>
    Array.isArray(lengths) && lengths.length === motorIds.length
    && lengths.every((len, idx) => Number.isFinite(len) && Math.abs(len / mmPerDeg[idx]) <= toleranceDeg);

  for (const moveFeed of [options.returnFeed ?? feed, feed]) {
    const lengths = await returnMotorsToOriginAllAtOnce(sendFn, { motorIds, axes, mmPerDeg, feed: moveFeed, speedup, delayFn, settleOptions });
    if (withinOrigin(lengths)) return lengths;
  }
  return returnMotorsToOriginOneAtATime(sendFn, options);
}
