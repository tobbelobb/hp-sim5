import { calibration } from '../../../hp_kinematics/bindings/calibration.mjs';
import { parseEncoderReply, sleep as baseSleep } from '../primitives/encoder_utils.mjs';
import { median } from '../primitives/encoder_noise.mjs';
import {
  applyForceModeState,
  returnMotorsToOrigin,
  returnMotorsToOriginOneAtATime,
  waitForStableEncoders,
} from '../primitives/uncalibrated_actions.mjs';
import { projectSimulationWallDeadline, simulationHardWallDeadline } from '../primitives/simulation_deadline.mjs';

const DEFAULT_FEED = 3000;
const DEFAULT_FORCE_LOW_N = 0.01;
const DEFAULT_FORCE_MID_N = 0.1;
const DEFAULT_FORCE_MAX_N = 1.0;

const AUTO_TUNE_MIN_FORCE_N = 0.01;
const AUTO_TUNE_MAX_FORCE_N = 20.0;
const AUTO_TUNE_SAMPLE_WINDOW_MS = 10000;
const AUTO_TUNE_NOISE_SAMPLE_MS = 2000;
const AUTO_TUNE_NOISE_SAMPLE_INTERVAL_MS = 100;
const AUTO_TUNE_SAMPLE_INTERVAL_MS = 500;
const AUTO_TUNE_STALL_WINDOW_MS = 25000;
const AUTO_TUNE_MIN_STALL_SPEED_DEG_PER_SEC = 0.05;
const AUTO_TUNE_BREAKAWAY_DWELL_MS = 1500;
const AUTO_TUNE_BREAKAWAY_POLL_MS = 250;
const AUTO_TUNE_STAIRCASE_STEP_WINDOW_MS = 15000;
const AUTO_TUNE_STAIRCASE_SETTLE_MS = 2000;
const AUTO_TUNE_STAIRCASE_STALL_SPEED_DEG_PER_SEC = 1.5;
const AUTO_TUNE_BRACKET_FACTOR = 1.4;
const AUTO_TUNE_MAX_BRACKET_STEPS = 120;
const AUTO_TUNE_MAX_BISECT_STEPS = 60;
const AUTO_TUNE_RELATIVE_TOLERANCE = 0.1;
const AUTO_TUNE_ABSOLUTE_TOLERANCE = 0.01;
const AUTO_TUNE_COMPLIANCE_RATIO = 0.5;
const AUTO_TUNE_IDLE_FORCE_RATIO = 0.05;

export const FORCE_TUNING_DEFAULTS = { DEFAULT_FORCE_LOW_N, DEFAULT_FORCE_MID_N, DEFAULT_FORCE_MAX_N };

export const FORCE_TUNING_CONSTANTS = {
  AUTO_TUNE_MIN_FORCE_N, AUTO_TUNE_MAX_FORCE_N, AUTO_TUNE_SAMPLE_WINDOW_MS, AUTO_TUNE_NOISE_SAMPLE_MS,
  AUTO_TUNE_NOISE_SAMPLE_INTERVAL_MS, AUTO_TUNE_SAMPLE_INTERVAL_MS, AUTO_TUNE_STALL_WINDOW_MS,
  AUTO_TUNE_MIN_STALL_SPEED_DEG_PER_SEC, AUTO_TUNE_BRACKET_FACTOR, AUTO_TUNE_MAX_BRACKET_STEPS,
  AUTO_TUNE_MAX_BISECT_STEPS, AUTO_TUNE_RELATIVE_TOLERANCE, AUTO_TUNE_ABSOLUTE_TOLERANCE,
  AUTO_TUNE_COMPLIANCE_RATIO, AUTO_TUNE_IDLE_FORCE_RATIO,
};

const clampAutoTuneForce = (v) => (Number.isFinite(v) ? Math.min(AUTO_TUNE_MAX_FORCE_N, Math.max(AUTO_TUNE_MIN_FORCE_N, v)) : null);
const range = (n) => Array.from({ length: n }, (_, i) => i);

export function computeStallSpeedThresholdDegPerSec(sigmaActDeg, sampleIntervalSec) {
  const noiseSpeed = Number.isFinite(sigmaActDeg) && Number.isFinite(sampleIntervalSec) && sampleIntervalSec > 0
    ? (6 * sigmaActDeg) / sampleIntervalSec
    : 0;
  return Math.max(AUTO_TUNE_MIN_STALL_SPEED_DEG_PER_SEC, noiseSpeed);
}

export function buildMovementThresholds(noiseSigmaDeg, { activeAnchor, restAnchors = [] } = {}) {
  const sigmaOf = (idx) => {
    const s = Array.isArray(noiseSigmaDeg) ? noiseSigmaDeg[idx] : 0;
    return Number.isFinite(s) ? s : 0;
  };
  const sigmaAct = Array.isArray(noiseSigmaDeg) ? noiseSigmaDeg[activeAnchor] : 0;
  const safeAct = Number.isFinite(sigmaAct) ? sigmaAct : 0;
  const thetaOtherByAnchor = new Map();
  const restSigmas = [];
  for (const idx of restAnchors) {
    const s = sigmaOf(idx);
    thetaOtherByAnchor.set(idx, Math.max(0.5, 6 * s));
    restSigmas.push(s);
  }
  const med = median(restSigmas);
  const medianRestSigma = Number.isFinite(med) ? med : 0;
  return {
    sigmaAct,
    medianRestSigma,
    thetaActThr: Math.max(0.5, 6 * safeAct),
    thetaResThr: Math.max(0.3, 4 * safeAct),
    thetaOtherByAnchor,
    sumResidualThr: Math.max(0.8, 6 * medianRestSigma),
  };
}

export function buildForceRampValues(startForce, endForce, factor = AUTO_TUNE_BRACKET_FACTOR) {
  const start = Number.isFinite(startForce) ? startForce : 0;
  const end = Number.isFinite(endForce) ? endForce : start;
  if (!Number.isFinite(end) || end <= 0) return [];
  const stepFactor = Number.isFinite(factor) && factor > 1 ? factor : AUTO_TUNE_BRACKET_FACTOR;
  let current = Math.max(start, AUTO_TUNE_MIN_FORCE_N);
  if (end <= current + 1e-12) return [end];
  const values = [];
  while (current < end - 1e-12) {
    values.push(current);
    const next = current * stepFactor;
    if (!(next > current + 1e-12)) break;
    current = Math.min(next, end);
  }
  if (values.length === 0 || Math.abs(values.at(-1) - end) > 1e-12) values.push(end);
  return values;
}

function hasMovementBeyondThresholds(deltaDeg, { activeAnchor, restAnchors = [], thresholds = null } = {}) {
  const activeMoved = Math.abs(deltaDeg[activeAnchor] ?? 0) >= (thresholds?.thetaActThr ?? 0.5);
  const otherThr = thresholds?.thetaOtherByAnchor ?? new Map();
  const restMoved = restAnchors.some((idx) => Math.abs(deltaDeg[idx] ?? 0) >= (otherThr.get(idx) ?? 0.5));
  return restAnchors.length > 0 ? (activeMoved && restMoved) : activeMoved;
}

async function setForceTrialModes(sendFn, motorIds, {
  activeAnchor = null, fixedAnchor = null, idleForce = DEFAULT_FORCE_LOW_N, activeForce = null, forbiddenForceAnchors = [],
} = {}) {
  if (!Array.isArray(motorIds) || motorIds.length === 0) return;
  const forbidden = new Set(forbiddenForceAnchors ?? []);
  const idle = Number.isFinite(idleForce) ? idleForce : DEFAULT_FORCE_LOW_N;
  const active = Number.isFinite(activeForce) ? activeForce : idle;
  const modes = motorIds.map((_, idx) => (idx === fixedAnchor || forbidden.has(idx) ? 'position' : (idx === activeAnchor ? active : idle)));
  await applyForceModeState(sendFn, { motorIds, modes });
}

// Shared encoder polling loop with simulation-clock deadline projection,
// fixed-anchor slip abort, optional stall tracking, and optional movement break.
async function pollForceWindow(sendFn, {
  motorIds, activeAnchor, fixedAnchor, originAngles, initialAngles = originAngles,
  windowMs, intervalMs, wallTimeoutMs = 120000, deadlineLabel, logProgress = false,
  holdOnSlip = false, stallSpeedThreshold = null, stallWindowMs = 0, breakOnStall = false,
  checkMoved = null,
}) {
  const now = sendFn.simulationClock?.now ?? (() => Date.now());
  const sleep = sendFn.simulationClock?.sleep ?? baseSleep;
  const startMs = now();
  let lastMs = startMs;
  let lastAngles = initialAngles;
  let endAngles = initialAngles;
  let stallDurationMs = 0;
  let stalled = false;
  let fixedDriftDeg = 0;
  let movedEarly = false;

  const wallStart = Date.now();
  let lastProgress = wallStart;
  const hardWallDeadlineMs = simulationHardWallDeadline({ wallStartMs: wallStart, wallTimeoutMs, clockBudgetMs: windowMs });
  let wallDeadlineMs = Math.min(wallStart + wallTimeoutMs, hardWallDeadlineMs);
  let lastWallMs = wallStart;

  while (now() - startMs < windowMs) {
    const wallBefore = Date.now();
    if (wallBefore >= wallDeadlineMs) throw new Error(`${deadlineLabel} exceeded its wall-clock deadline`);
    if (logProgress && wallBefore - lastProgress >= 5000) {
      console.log(`; force trial running: ${((wallBefore - wallStart) / 1000).toFixed(1)}s wall, ${((now() - startMs) / 1000).toFixed(1)}s ${sendFn.simulationClock ? 'simulation' : 'wall'}`);
      lastProgress = wallBefore;
    }
    await sleep(intervalMs, { wallDeadlineMs });
    const angles = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
    const nowMs = now();
    const wallNowMs = Date.now();
    wallDeadlineMs = projectSimulationWallDeadline({
      wallDeadlineMs, hardWallDeadlineMs,
      remainingClockMs: windowMs - (nowMs - startMs),
      clockAdvancedMs: nowMs - lastMs, wallElapsedMs: wallNowMs - lastWallMs, nowMs: wallNowMs,
    });
    const dtMs = nowMs - lastMs;
    lastMs = nowMs;
    lastWallMs = wallNowMs;

    if (angles.length !== motorIds.length || !angles.every(Number.isFinite)) continue;
    endAngles = angles;
    if (Number.isFinite(fixedAnchor)) {
      fixedDriftDeg = angles[fixedAnchor] - originAngles[fixedAnchor];
      if (Math.abs(fixedDriftDeg) > 1.5) {
        if (holdOnSlip) await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
        break;
      }
    }
    if (checkMoved) {
      const deltaDeg = angles.map((a, idx) => a - originAngles[idx]);
      if (checkMoved(deltaDeg)) {
        movedEarly = true;
        break;
      }
    }
    if (Number.isFinite(stallSpeedThreshold) && Number.isFinite(lastAngles?.[activeAnchor]) && Number.isFinite(angles[activeAnchor])) {
      const speed = Math.abs(angles[activeAnchor] - lastAngles[activeAnchor]) / Math.max(1e-6, dtMs / 1000);
      stallDurationMs = speed < stallSpeedThreshold ? stallDurationMs + dtMs : 0;
      if (stallDurationMs >= stallWindowMs) {
        stalled = true;
        if (breakOnStall) break;
      }
    }
    lastAngles = angles;
  }
  return { endAngles, stalled, fixedDriftDeg, movedEarly };
}

export async function findMinimumMovingForce(sendFn, options = {}) {
  const {
    motorIds, axes, mmPerDeg, feed = DEFAULT_FEED, speedup,
    baseLow = DEFAULT_FORCE_LOW_N, capForceLimit = AUTO_TUNE_MAX_FORCE_N,
    trialFn = null, returnToOriginFn = returnMotorsToOriginOneAtATime,
    maxBracketSteps = AUTO_TUNE_MAX_BRACKET_STEPS, maxBisectSteps = AUTO_TUNE_MAX_BISECT_STEPS,
    absTolerance = AUTO_TUNE_ABSOLUTE_TOLERANCE, relTolerance = AUTO_TUNE_RELATIVE_TOLERANCE,
  } = options;
  if (typeof trialFn !== 'function') throw new Error('findMinimumMovingForce requires a trialFn');

  let testForce = Math.min(capForceLimit, clampAutoTuneForce(AUTO_TUNE_MIN_FORCE_N) ?? baseLow);
  let lastNoMoveForce = null;
  let firstMoveForce = null;
  for (let i = 0; i < maxBracketSteps; i += 1) {
    const result = await trialFn(testForce, `probe ${i + 1}/${maxBracketSteps}`, {});
    if (result.moved) { firstMoveForce = testForce; break; }
    lastNoMoveForce = testForce;
    const raw = testForce * AUTO_TUNE_BRACKET_FACTOR;
    const nextForce = Math.min(capForceLimit, clampAutoTuneForce(raw) ?? raw);
    if (!Number.isFinite(nextForce) || nextForce <= testForce + 1e-12) break;
    testForce = nextForce;
  }
  if (!Number.isFinite(firstMoveForce)) return { forceStart: null, lastNoMoveForce, firstMoveForce };

  let low = Number.isFinite(lastNoMoveForce) ? lastNoMoveForce : 0;
  let high = firstMoveForce;
  for (let i = 0; i < maxBisectSteps; i += 1) {
    const width = high - low;
    if (width <= absTolerance || width / Math.max(high, 1e-6) <= relTolerance) break;
    const midRaw = 0.5 * (low + high);
    const mid = clampAutoTuneForce(midRaw) ?? midRaw;
    if ((await trialFn(mid, `bisect-start ${i + 1}/${maxBisectSteps}`, {})).moved) high = mid;
    else low = mid;
  }
  if (Array.isArray(axes) && Array.isArray(mmPerDeg) && Array.isArray(motorIds)) {
    await returnToOriginFn(sendFn, { motorIds, axes, mmPerDeg, feed, speedup });
  }
  return { forceStart: high, lastNoMoveForce, firstMoveForce };
}

export async function calibrateEncoderNoise(sendFn, options = {}) {
  const {
    motorIds, fixedAnchor = null, idleForce = DEFAULT_FORCE_LOW_N, speedup,
    sampleDurationMs = AUTO_TUNE_NOISE_SAMPLE_MS, sampleIntervalMs = AUTO_TUNE_NOISE_SAMPLE_INTERVAL_MS,
    forbiddenForceAnchors = [],
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) return { sigmaByMotorDeg: [], samples: 0, durationMs: 0 };
  const durationMs = Math.max(1, sampleDurationMs);
  const intervalMs = Math.max(10, sampleIntervalMs);
  const sampleCount = Math.max(3, Math.floor(durationMs / intervalMs));

  await setForceTrialModes(sendFn, motorIds, { activeAnchor: null, fixedAnchor, idleForce, activeForce: idleForce, forbiddenForceAnchors });
  await waitForStableEncoders(sendFn, motorIds, speedup);

  const sums = new Array(motorIds.length).fill(0);
  const sumsSq = new Array(motorIds.length).fill(0);
  let samples = 0;
  for (let i = 0; i < sampleCount; i += 1) {
    const angles = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
    if (angles.length === motorIds.length && angles.every(Number.isFinite)) {
      angles.forEach((v, idx) => { sums[idx] += v; sumsSq[idx] += v * v; });
      samples += 1;
    }
    await (sendFn.simulationClock?.sleep ?? baseSleep)(intervalMs);
  }
  const sigmaByMotorDeg = sums.map((sum, idx) => {
    if (samples <= 0) return 0;
    const mean = sum / samples;
    return Math.sqrt(Math.max(0, sumsSq[idx] / samples - mean * mean));
  });
  return { sigmaByMotorDeg, samples, durationMs };
}

export async function runForceTrial(sendFn, options = {}) {
  const {
    motorIds, activeAnchor, fixedAnchor = null, restAnchors = [],
    idleForce = DEFAULT_FORCE_LOW_N, testForce = DEFAULT_FORCE_LOW_N, speedup,
    sampleWindowMs = AUTO_TUNE_SAMPLE_WINDOW_MS, sampleIntervalMs = AUTO_TUNE_SAMPLE_INTERVAL_MS,
    rampForces = null, rampStepWaitMs = 0, rebaselineAfterRamp = false,
    stallWindowMs = AUTO_TUNE_STALL_WINDOW_MS, stallSpeedDegPerSec = null, waitForStall = false,
    stallTimeoutMs = null, thresholds = null, axes, mmPerDeg, feed = DEFAULT_FEED,
    forbiddenForceAnchors = [], previousTrialMoved = false, settleOptions = {}, wallTimeoutMs = 120000,
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0 || !Number.isFinite(activeAnchor) || activeAnchor < 0 || activeAnchor >= motorIds.length) {
    return { moved: false, travelDeg: 0, stalled: false, deltaEndDeg: [], deltaResidualDeg: [] };
  }

  const windowMs = Math.max(1, sampleWindowMs);
  const intervalMs = Math.max(20, sampleIntervalMs);
  const stopAfterMs = waitForStall
    ? Math.max(windowMs, Number.isFinite(stallTimeoutMs) && stallTimeoutMs > 0 ? stallTimeoutMs : sampleWindowMs * 3)
    : windowMs;
  const speedThreshold = Number.isFinite(stallSpeedDegPerSec) && stallSpeedDegPerSec > 0
    ? stallSpeedDegPerSec
    : computeStallSpeedThresholdDegPerSec(thresholds?.sigmaAct ?? 0, intervalMs / 1000);

  const idleOpts = { activeAnchor, fixedAnchor, idleForce, activeForce: idleForce, forbiddenForceAnchors };
  await setForceTrialModes(sendFn, motorIds, idleOpts);
  let startAngles = (await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions)).anglesDeg;

  const rampWaitMs = Math.max(0, rampStepWaitMs);
  if (Array.isArray(rampForces) && rampForces.length > 0) {
    for (const force of rampForces) {
      if (!Number.isFinite(force)) continue;
      await sendFn(`M569.4 P${motorIds[activeAnchor]} T${force}`);
      if (rampWaitMs > 0) await (sendFn.simulationClock?.sleep ?? baseSleep)(rampWaitMs);
    }
    if (!Number.isFinite(rampForces.at(-1)) || Math.abs(rampForces.at(-1) - testForce) > 1e-12) {
      await sendFn(`M569.4 P${motorIds[activeAnchor]} T${testForce}`);
    }
  } else {
    await setForceTrialModes(sendFn, motorIds, { ...idleOpts, activeForce: testForce });
  }

  if (rebaselineAfterRamp) {
    const angles = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
    if (angles.length === motorIds.length && angles.every(Number.isFinite)) startAngles = angles;
  }

  await sendFn.simulationClock?.refresh?.();
  const { endAngles, stalled, fixedDriftDeg } = await pollForceWindow(sendFn, {
    motorIds, activeAnchor, fixedAnchor, originAngles: startAngles,
    windowMs: stopAfterMs, intervalMs, wallTimeoutMs, deadlineLabel: 'Force trial',
    logProgress: true, stallSpeedThreshold: speedThreshold,
    stallWindowMs: Math.max(intervalMs, stallWindowMs), breakOnStall: waitForStall,
  });

  const deltaEndDeg = endAngles.map((a, idx) => a - (startAngles[idx] ?? 0));
  const travelDeg = Math.abs(deltaEndDeg[activeAnchor] ?? 0);
  const thetaActThr = thresholds?.thetaActThr ?? 0.5;
  const pulloutMoved = hasMovementBeyondThresholds(deltaEndDeg, { activeAnchor, restAnchors, thresholds });
  const shouldReturn = Array.isArray(axes) && Array.isArray(mmPerDeg) && travelDeg > 2 * thetaActThr;
  const returnBeforeRelease = shouldReturn && (pulloutMoved || previousTrialMoved);
  const returnHome = async () => {
    await returnMotorsToOriginOneAtATime(sendFn, {
      motorIds, axes, mmPerDeg, feed, speedup, midForce: idleForce,
      fixedAnchors: [fixedAnchor], forbiddenForceAnchors, settleOptions,
    });
    await setForceTrialModes(sendFn, motorIds, idleOpts);
  };

  let residualAngles;
  if (returnBeforeRelease) {
    await returnHome();
    residualAngles = endAngles;
  } else {
    await setForceTrialModes(sendFn, motorIds, idleOpts);
    residualAngles = (await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions)).anglesDeg;
  }

  const deltaResidualDeg = residualAngles.map((a, idx) => a - (startAngles[idx] ?? 0));
  const residualActiveOk = returnBeforeRelease || Math.abs(deltaResidualDeg[activeAnchor] ?? 0) >= (thresholds?.thetaResThr ?? 0.3);
  const residualRestSum = restAnchors.reduce((acc, idx) => acc + Math.abs(deltaResidualDeg[idx] ?? 0), 0);
  const residualRestOk = returnBeforeRelease || residualRestSum >= (thresholds?.sumResidualThr ?? 0.8);
  const moved = pulloutMoved && residualActiveOk && (restAnchors.length === 0 || residualRestOk);

  if (!returnBeforeRelease && shouldReturn) await returnHome();
  return { moved, travelDeg, stalled, deltaEndDeg, deltaResidualDeg, fixedDriftDeg };
}

export async function findBreakawayForce(sendFn, options = {}) {
  const {
    motorIds, activeAnchor, fixedAnchor = null, restAnchors = [],
    idleForce = DEFAULT_FORCE_LOW_N, startForce = AUTO_TUNE_MIN_FORCE_N,
    capForceLimit = AUTO_TUNE_MAX_FORCE_N, bracketFactor = AUTO_TUNE_BRACKET_FACTOR,
    maxBracketSteps = AUTO_TUNE_MAX_BRACKET_STEPS, stepDwellMs = AUTO_TUNE_BREAKAWAY_DWELL_MS,
    pollIntervalMs = AUTO_TUNE_BREAKAWAY_POLL_MS, originAngles = null, thresholds = null,
    forbiddenForceAnchors = [], wallTimeoutMs = 120000, onStep = null,
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    return { forceStart: null, lastNoMoveForce: null, firstMoveForce: null, fixedDriftDeg: 0, anglesDeg: [] };
  }
  const startAngles = Array.isArray(originAngles) && originAngles.length === motorIds.length
    ? originAngles
    : parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
  if (startAngles.length !== motorIds.length || !startAngles.every(Number.isFinite)) {
    return { forceStart: null, lastNoMoveForce: null, firstMoveForce: null, fixedDriftDeg: 0, anglesDeg: [] };
  }

  await sendFn.simulationClock?.refresh?.();
  const dwellMs = Math.max(20, stepDwellMs);
  const pollMs = Math.max(20, Math.min(dwellMs, pollIntervalMs));
  let testForce = Math.min(capForceLimit, clampAutoTuneForce(startForce) ?? idleForce);
  let lastNoMoveForce = null;
  let curAngles = startAngles;
  let fixedDriftDeg = 0;

  for (let step = 0; step < maxBracketSteps; step += 1) {
    await setForceTrialModes(sendFn, motorIds, { activeAnchor, fixedAnchor, idleForce, activeForce: testForce, forbiddenForceAnchors });
    const res = await pollForceWindow(sendFn, {
      motorIds, activeAnchor, fixedAnchor, originAngles: startAngles, initialAngles: curAngles,
      windowMs: dwellMs, intervalMs: pollMs, wallTimeoutMs, deadlineLabel: 'Breakaway staircase',
      holdOnSlip: true,
      checkMoved: (deltaDeg) => hasMovementBeyondThresholds(deltaDeg, { activeAnchor, restAnchors, thresholds }),
    });
    curAngles = res.endAngles;
    fixedDriftDeg = res.fixedDriftDeg;
    const travelDeg = Math.abs((curAngles[activeAnchor] ?? 0) - (startAngles[activeAnchor] ?? 0));
    onStep?.({ step: step + 1, maxSteps: maxBracketSteps, force: testForce, moved: res.movedEarly, travelDeg, fixedDriftDeg });
    if (Math.abs(fixedDriftDeg) > 1.5) {
      return { forceStart: null, lastNoMoveForce, firstMoveForce: null, fixedDriftDeg, fixedSlipped: true, anglesDeg: curAngles };
    }
    if (res.movedEarly) {
      return { forceStart: testForce, lastNoMoveForce, firstMoveForce: testForce, fixedDriftDeg, fixedSlipped: false, anglesDeg: curAngles };
    }
    lastNoMoveForce = testForce;
    const nextForce = Math.min(capForceLimit, clampAutoTuneForce(testForce * bracketFactor) ?? testForce * bracketFactor);
    if (!Number.isFinite(nextForce) || nextForce <= testForce + 1e-12) break;
    testForce = nextForce;
  }
  return { forceStart: null, lastNoMoveForce, firstMoveForce: null, fixedDriftDeg, fixedSlipped: false, anglesDeg: curAngles };
}

export async function runStaircaseForceStep(sendFn, options = {}) {
  const {
    motorIds, activeAnchor, fixedAnchor = null, restAnchors = [],
    idleForce = DEFAULT_FORCE_LOW_N, testForce = DEFAULT_FORCE_LOW_N, originAngles,
    sampleIntervalMs = AUTO_TUNE_SAMPLE_INTERVAL_MS, maxStepMs = AUTO_TUNE_STAIRCASE_STEP_WINDOW_MS,
    stallSettleMs = AUTO_TUNE_STAIRCASE_SETTLE_MS, stallSpeedDegPerSec = null,
    thresholds = null, forbiddenForceAnchors = [], wallTimeoutMs = 120000,
  } = options;
  if (!Array.isArray(motorIds) || motorIds.length === 0 || !Array.isArray(originAngles) || originAngles.length !== motorIds.length) {
    return { moved: false, travelDeg: 0, stalled: false, deltaEndDeg: [], fixedDriftDeg: 0 };
  }

  await setForceTrialModes(sendFn, motorIds, { activeAnchor, fixedAnchor, idleForce, activeForce: testForce, forbiddenForceAnchors });
  await sendFn.simulationClock?.refresh?.();
  const intervalMs = Math.max(20, sampleIntervalMs);
  const speedThreshold = Number.isFinite(stallSpeedDegPerSec) && stallSpeedDegPerSec > 0
    ? stallSpeedDegPerSec
    : Math.max(AUTO_TUNE_STAIRCASE_STALL_SPEED_DEG_PER_SEC, computeStallSpeedThresholdDegPerSec(thresholds?.sigmaAct ?? 0, intervalMs / 1000));
  const initialParsed = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
  const initialAngles = initialParsed.length === motorIds.length && initialParsed.every(Number.isFinite) ? initialParsed : originAngles;

  const { endAngles, stalled, fixedDriftDeg } = await pollForceWindow(sendFn, {
    motorIds, activeAnchor, fixedAnchor, originAngles, initialAngles,
    windowMs: Math.max(intervalMs, maxStepMs), intervalMs, wallTimeoutMs,
    deadlineLabel: 'Force staircase step', logProgress: true, holdOnSlip: true,
    stallSpeedThreshold: speedThreshold, stallWindowMs: Math.max(intervalMs, stallSettleMs), breakOnStall: true,
  });

  const deltaEndDeg = endAngles.map((a, idx) => a - (originAngles[idx] ?? 0));
  return {
    moved: hasMovementBeyondThresholds(deltaEndDeg, { activeAnchor, restAnchors, thresholds }),
    travelDeg: Math.abs(deltaEndDeg[activeAnchor] ?? 0),
    stalled,
    deltaEndDeg,
    fixedDriftDeg,
    fixedSlipped: Math.abs(fixedDriftDeg) > 1.5,
  };
}

// Independent reference for the portable controller. Each trial reports one
// observation. Only a "trial" action can request another force.
function referenceEdgeSearch(forceStart, cap, factor, fraction, minTravel, maxDrift, maxTrials) {
  let force = Math.min(forceStart, cap);
  let trials = 0;
  let previous = null;
  let peak = 0;
  let decline = null;
  const finish = (action, edge) => (edge
    ? { action, edgeForce: edge.force, edgeTravelDeg: edge.travelDeg, peakComplianceDegPerN: peak }
    : { action });
  return (...reading) => {
    if (!reading.length) return { action: 'trial', force };
    const [travelDeg, moved, drift] = reading;
    if (!Number.isFinite(travelDeg) || !Number.isFinite(drift) || Math.abs(drift) > maxDrift) {
      return finish('invalid', previous);
    }
    const result = {};
    if (moved && travelDeg >= minTravel) {
      if (previous) {
        const slope = (travelDeg - previous.travelDeg) / (force - previous.force);
        if (!Number.isFinite(slope)) return finish('invalid', previous);
        result.complianceDegPerN = slope;
        peak = Math.max(peak, slope);
        if (slope < fraction * peak) {
          if (decline) return { ...result, ...finish('found', decline) };
          decline = previous;
        } else {
          decline = null;
        }
      }
      previous = { force, travelDeg };
    } else {
      previous = decline = null;
    }
    const next = Math.min(force * factor, cap);
    if (++trials >= maxTrials || next <= force) return { ...result, action: 'limit' };
    force = next;
    return { ...result, action: 'trial', force };
  };
}

export async function findEdgeForce(sendFn, options = {}) {
  const {
    forceStart, capForceLimit = AUTO_TUNE_MAX_FORCE_N, trialFn,
    bracketFactor = AUTO_TUNE_BRACKET_FACTOR, maxBracketSteps = AUTO_TUNE_MAX_BRACKET_STEPS,
    complianceRatio = AUTO_TUNE_COMPLIANCE_RATIO, minUsefulTravelDeg = 0.5,
  } = options;
  if (typeof trialFn !== 'function') throw new Error('findEdgeForce requires a trialFn');
  if (!(Number.isFinite(forceStart) && forceStart > 0)) {
    return { forceEdge: null, dMax: null, reason: 'invalid forceStart', samples: [] };
  }
  if (!(Number.isFinite(capForceLimit) && capForceLimit > 0 && Number.isFinite(bracketFactor) && bracketFactor > 1
      && Number.isFinite(complianceRatio) && complianceRatio > 0 && complianceRatio < 1
      && Number.isFinite(minUsefulTravelDeg) && minUsefulTravelDeg >= 0
      && Number.isInteger(maxBracketSteps) && maxBracketSteps >= 0 && maxBracketSteps <= 0xffffffff)) {
    throw new Error('Invalid edge-force search limits');
  }
  const noEdge = 'no comfortable knee measured before force cap or trial limit';
  if (maxBracketSteps === 0) return { forceEdge: null, dMax: null, reason: noEdge, samples: [], knee: null };

  const start = calibration?.startEdge ?? referenceEdgeSearch;
  const advance = start(forceStart, capForceLimit, bracketFactor, complianceRatio,
    minUsefulTravelDeg, 1.5, maxBracketSteps);
  const samples = [];
  let request = advance();
  while (request.action === 'trial') {
    const { force } = request;
    const res = await trialFn(force, `edge-ramp ${samples.length + 1}/${maxBracketSteps}`, {
      waitForStall: false, sampleWindowMs: AUTO_TUNE_SAMPLE_WINDOW_MS * 3,
    });
    const sample = { force, travelDeg: res?.travelDeg, moved: !!res?.moved,
      stalled: !!res?.stalled, fixedDriftDeg: res?.fixedDriftDeg ?? 0 };
    samples.push(sample);
    request = advance(Number.isFinite(sample.travelDeg) ? sample.travelDeg : NaN, Number(sample.moved),
      Number.isFinite(sample.fixedDriftDeg) ? sample.fixedDriftDeg : NaN);
    if (request.complianceDegPerN !== undefined) sample.complianceDegPerN = request.complianceDegPerN;
  }
  const reason = request.action === 'found' ? 'incremental compliance declined below comfortable limit'
    : request.action === 'limit' ? noEdge
      : 'invalid travel or fixed-anchor slip; stopped at previous valid force';
  const forceEdge = request.edgeForce ?? null;
  return {
    forceEdge, dMax: samples.length ? Math.max(...samples.map((s) => s.travelDeg || 0)) : null,
    reason, samples,
    knee: forceEdge === null ? null : { force: forceEdge, travelDeg: request.edgeTravelDeg,
      peakComplianceDegPerN: request.peakComplianceDegPerN, complianceRatio },
  };
}

export async function tuneForce(sendFn, plan, options = {}) {
  const motorIds = options.motorIds ?? [];
  const axes = options.axes ?? [];
  const mmPerDeg = options.mmPerDeg ?? [];
  const feed = Number.isFinite(options.feed) ? options.feed : DEFAULT_FEED;
  const speedup = Number.isFinite(options.speedup) ? options.speedup : 1;
  const forbiddenForceAnchors = options.forbiddenForceAnchors ?? [];
  const fixedAnchors = plan?.config?.fixedAnchors ?? [];
  const fallback = {
    forceLow: Number.isFinite(options.forceLow) ? options.forceLow : DEFAULT_FORCE_LOW_N,
    forceMid: Number.isFinite(options.forceMid) ? options.forceMid : DEFAULT_FORCE_MID_N,
    forceMax: Number.isFinite(options.forceMax) ? options.forceMax : DEFAULT_FORCE_MAX_N,
  };
  const skipWith = (reason) => {
    console.log(`; auto-tune force skipped (${reason})`);
    return { ...fallback, tuningMeta: { tuning_failed: true, method: 'incremental-compliance' } };
  };

  if (!Array.isArray(motorIds) || motorIds.length === 0) return skipWith('no motor IDs available');
  const driveAnchor = Number.isFinite(plan.config?.driveAnchor) ? plan.config.driveAnchor : plan.pairAnchors?.[0];
  if (!Number.isFinite(driveAnchor) || driveAnchor < 0 || driveAnchor >= motorIds.length) return skipWith('missing active anchor');
  const forbidden = new Set(forbiddenForceAnchors ?? []);
  if (forbidden.has(driveAnchor)) return skipWith('active anchor is forbidden');

  const fixedCandidates = fixedAnchors.filter((idx) => Number.isFinite(idx) && idx !== driveAnchor);
  const candidatePool = fixedCandidates.length > 0 ? fixedCandidates : range(motorIds.length).filter((idx) => idx !== driveAnchor);
  const fixedAnchor = candidatePool.find((idx) => forbidden.has(idx)) ?? candidatePool[0] ?? null;
  if (!Number.isFinite(fixedAnchor)) return skipWith('no fixed anchor available');
  const restAnchors = range(motorIds.length).filter((idx) => idx !== driveAnchor && idx !== fixedAnchor);
  if (restAnchors.length === 0) return skipWith('needs at least one non-fixed anchor');

  const baseLow = clampAutoTuneForce(options.forceLow ?? DEFAULT_FORCE_LOW_N) ?? DEFAULT_FORCE_LOW_N;
  const capForceLimit = clampAutoTuneForce(options.forceMaxProvided ? options.forceMax : AUTO_TUNE_MAX_FORCE_N) ?? AUTO_TUNE_MAX_FORCE_N;
  let idleForce = baseLow;

  if (Array.isArray(axes) && Array.isArray(mmPerDeg)) {
    await returnMotorsToOrigin(sendFn, { motorIds, axes, mmPerDeg, feed, speedup, midForce: baseLow, fixedAnchors: [fixedAnchor], forbiddenForceAnchors });
  }

  let returnedToOrigin = false;
  const returnAtEnd = async (returnForce, returnFeed = null) => {
    returnedToOrigin = true;
    if (Array.isArray(axes) && Array.isArray(mmPerDeg)) {
      await returnMotorsToOrigin(sendFn, { motorIds, axes, mmPerDeg, feed, speedup, returnFeed, midForce: returnForce, fixedAnchors, forbiddenForceAnchors });
    } else {
      await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
    }
  };

  try {
    const noiseStats = await calibrateEncoderNoise(sendFn, { motorIds, fixedAnchor, idleForce: baseLow, speedup, forbiddenForceAnchors });
    const thresholds = buildMovementThresholds(noiseStats.sigmaByMotorDeg, { activeAnchor: driveAnchor, restAnchors });
    const intervalMs = Math.max(20, AUTO_TUNE_SAMPLE_INTERVAL_MS);
    const stallSpeedDegPerSec = Math.max(
      AUTO_TUNE_STAIRCASE_STALL_SPEED_DEG_PER_SEC,
      computeStallSpeedThresholdDegPerSec(thresholds.sigmaAct, intervalMs / 1000),
    );
    const fmt = (v, d = 4) => (Number.isFinite(v) ? v.toFixed(d) : 'n/a');
    const logTrial = (label, force, res) =>
      console.log(`; auto-tune ${label}: test=${fmt(force)} moved=${res?.moved ? 'yes' : 'no'} travel=${fmt(res?.travelDeg, 3)}deg stalled=${res?.stalled ? 'yes' : 'no'}`);

    const originAngles = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
    const breakaway = await findBreakawayForce(sendFn, {
      motorIds, activeAnchor: driveAnchor, fixedAnchor, restAnchors, idleForce: baseLow,
      startForce: baseLow, capForceLimit, originAngles, thresholds, forbiddenForceAnchors,
      onStep: ({ step, maxSteps, force, moved, travelDeg }) => {
        if (moved) logTrial(`probe ${step}/${maxSteps}`, force, { moved, travelDeg, stalled: false });
      },
    });
    const { forceStart, lastNoMoveForce, firstMoveForce, fixedSlipped, fixedDriftDeg } = breakaway;
    if (fixedSlipped || !Number.isFinite(forceStart)) {
      await returnAtEnd(baseLow);
      console.log(fixedSlipped
        ? `; auto-tune force aborted: fixed anchor drifted ${fmt(fixedDriftDeg, 2)}deg during breakaway search; using provided/default forces`
        : '; auto-tune force failed to find force-start; using provided/default forces');
      return {
        ...fallback,
        tuningMeta: {
          tuning_failed: true, fixed_slipped: Boolean(fixedSlipped),
          ...(fixedSlipped ? { fixed_drift_deg: fixedDriftDeg } : {}),
          method: 'incremental-compliance', noise_sigma_deg: noiseStats.sigmaByMotorDeg,
        },
      };
    }

    const adjustedIdle = clampAutoTuneForce(Math.max(baseLow, DEFAULT_FORCE_LOW_N, AUTO_TUNE_IDLE_FORCE_RATIO * forceStart)) ?? baseLow;
    if (adjustedIdle > idleForce + 1e-12) idleForce = adjustedIdle;
    let capForceUsed = capForceLimit;
    if (capForceUsed < forceStart - 1e-12) {
      console.log('; auto-tune force cap below force-start; using force-start for cap');
      capForceUsed = forceStart;
    }

    const edgeResult = await findEdgeForce(sendFn, {
      forceStart, capForceLimit: capForceUsed, bracketFactor: AUTO_TUNE_BRACKET_FACTOR,
      maxBracketSteps: AUTO_TUNE_MAX_BRACKET_STEPS, minUsefulTravelDeg: thresholds.thetaActThr,
      trialFn: async (force, label) => {
        const res = await runStaircaseForceStep(sendFn, {
          motorIds, activeAnchor: driveAnchor, fixedAnchor, restAnchors, idleForce, testForce: force, originAngles,
          sampleIntervalMs: intervalMs, maxStepMs: AUTO_TUNE_STAIRCASE_STEP_WINDOW_MS,
          stallSettleMs: AUTO_TUNE_STAIRCASE_SETTLE_MS, stallSpeedDegPerSec, thresholds, forbiddenForceAnchors,
        });
        if (label) logTrial(label, force, res);
        return res;
      },
    });

    const { forceEdge, dMax } = edgeResult ?? {};
    if (!Number.isFinite(forceEdge) || !Number.isFinite(dMax) || dMax <= 0) {
      await returnAtEnd(idleForce);
      const reason = edgeResult?.reason ?? 'unknown';
      const safeMax = Math.max(forceStart, Math.min(DEFAULT_FORCE_MAX_N, capForceUsed));
      console.log(`; auto-tune force failed to measure edge force (${reason}); using bounded default ${safeMax}N`);
      return {
        forceLow: idleForce, forceMid: forceStart, forceMax: safeMax,
        tuningMeta: {
          method: 'incremental-compliance', tuning_failed: true, force_start: forceStart, force_cap: capForceUsed,
          edge_reason: reason, edge_samples: edgeResult?.samples ?? [], noise_sigma_deg: noiseStats.sigmaByMotorDeg,
        },
      };
    }

    console.log(`; auto-tune selected: idle=${fmt(idleForce)} start=${fmt(forceStart)} edge=${fmt(forceEdge)} d_max=${fmt(dMax, 3)}deg`);
    const tuned = {
      forceLow: idleForce, forceMid: forceStart, forceMax: forceEdge,
      tuningMeta: {
        method: 'incremental-compliance', active_anchor: driveAnchor, fixed_anchor: fixedAnchor, rest_anchors: restAnchors,
        idle_force_initial: baseLow, idle_force_final: idleForce, force_start: forceStart, force_edge: forceEdge,
        force_cap: capForceUsed, force_start_bracket_no: lastNoMoveForce, force_start_bracket_yes: firstMoveForce,
        d_max_deg: dMax, edge_at_cap: Math.abs(forceEdge - capForceUsed) <= 1e-9, edge_reason: edgeResult?.reason,
        edge_knee: edgeResult?.knee ?? null, edge_samples: edgeResult?.samples ?? [],
        noise_samples: noiseStats.samples, noise_duration_ms: noiseStats.durationMs, noise_sigma_deg: noiseStats.sigmaByMotorDeg,
        move_thresholds_deg: {
          active: thresholds.thetaActThr, residual_active: thresholds.thetaResThr,
          residual_sum: thresholds.sumResidualThr, other_by_anchor: Object.fromEntries(thresholds.thetaOtherByAnchor.entries()),
        },
        stall_speed_deg_per_sec: stallSpeedDegPerSec, stall_window_ms: AUTO_TUNE_STAIRCASE_SETTLE_MS,
      },
    };
    await returnAtEnd(tuned.forceLow, options.returnFeed);
    return tuned;
  } catch (error) {
    try {
      await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
      if (!returnedToOrigin) await returnAtEnd(idleForce);
    } catch { /* preserve original error */ }
    throw error;
  }
}
