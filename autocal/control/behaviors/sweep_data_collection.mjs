import fs from 'node:fs/promises';
import path from 'node:path';
import {
  computeMmPerDegree, parseM666, parseM666_1, parseM92, parseM669, runMoveWithWait, sleep as baseSleep,
} from '../primitives/encoder_utils.mjs';
import { ENCODER_NOISE_DEFAULTS, sampleEncoderNoise, summarizeEncoderSamples } from '../primitives/encoder_noise.mjs';
import { collectWithSlipRecovery } from './slip_recovery.mjs';
import { compareCompliancePhaseLevels, positionComplianceAntiphase } from './compliance_phase.mjs';
import { probeSpoolInterval, UnmeasurableSweepError } from './spool_reserve.mjs';
import {
  angleToLength, assertFixedAnchorAngles, applyDataPointPreloadModes, applyForceModeState,
  collectDataPoint, EncoderStabilityTimeoutError, getCurrentLengths, returnMotorsToOrigin,
  resolveCollectionForce, settleOnTargets, waitForStableEncoders,
} from '../primitives/uncalibrated_actions.mjs';
import { attachDebugState } from '../primitives/debug_trace.mjs';
import { FORCE_TUNING_DEFAULTS, tuneForce } from './force_tuning.mjs';

const range = (n) => Array.from({ length: n }, (_, i) => i);

export const MACHINE_CONFIGS = {
  slideprinter: { numAnchors: 3, dimensions: 2, axes: ['X', 'Y', 'Z'], mustBeInFixedSet: [] },
  hangprinter_4: {
    numAnchors: 4, dimensions: 3, axes: ['X', 'Y', 'Z', 'U'], mustBeInFixedSet: [3],
    fixedTargetBoundsByAnchor: { 3: { maxFixed: 0 } }, measuredMaxTravelScale: 0.8,
  },
  hangprinter_5: {
    numAnchors: 5, dimensions: 3, axes: ['X', 'Y', 'Z', 'U', 'V'], mustBeInFixedSet: [4],
    fixedTargetBoundsByAnchor: Object.fromEntries(range(5).map((axis) => [axis, { maxFixed: 0 }])),
    defaultFixedTargetScale: -1, measuredMaxTravelScale: 0.8,
  },
  cubecorners: { numAnchors: 8, dimensions: 3, axes: ['X', 'Y', 'Z', 'U', 'V', 'W', 'A', 'B'], mustBeInFixedSet: [] },
  skycam: { numAnchors: 4, dimensions: 3, axes: ['X', 'Y', 'Z', 'U'], mustBeInFixedSet: [] },
};
MACHINE_CONFIGS.hangprinter_5_pulley_reduced = MACHINE_CONFIGS.hangprinter_5;
MACHINE_CONFIGS.hangprinter_3 = MACHINE_CONFIGS.hangprinter_4;

export const MOTOR_IDS_BY_MACHINE = {
  slideprinter: ['40.0', '41.0', '42.0'],
  hangprinter_3: ['40.0', '41.0', '42.0', '43.0'],
  hangprinter_4: ['40.0', '41.0', '42.0', '43.0'],
  hangprinter_5: ['40.0', '41.0', '42.0', '43.0', '44.0'],
  hangprinter_5_pulley_reduced: ['40.0', '41.0', '42.0', '43.0', '44.0'],
  cubecorners: ['40.0', '41.0', '42.0', '43.0', '44.0', '45.0', '46.0', '47.0'],
  skycam: ['40.0', '41.0', '42.0', '43.0'],
};

const DEFAULT_SWEEP_POINTS = 10;
const DEFAULT_MAX_SWEEPS = 6;
const DEFAULT_FEED = 1400;
const JOINT_FEED = 6000;
const FIVE_LINE_POSITIONING_FEED = 2400;
const DEFAULT_FORCE_MID_N = 0.05;
const DEFAULT_SETTLE_MS = 200;
const DEFAULT_SAMPLE_RATE_HZ = 40;
const {
  DEFAULT_NOISE_SAMPLE_COUNT, DEFAULT_NOISE_SAMPLE_RATE_HZ, DEFAULT_NOISE_MIN_SAMPLES, DEFAULT_NOISE_SIGMA_FLOOR_DEG,
} = ENCODER_NOISE_DEFAULTS;
const DEFAULT_FIXED_TOLERANCE_MM = 0.05;
const FORCE_TRAVEL_TIMEOUT_MS = 600000;
const SIZE_TUNE_TRAVEL_TIMEOUT_MS = 600000;
const DATASET_VERSION = '2.0';

export const SWEEP_DEFAULTS = {
  DEFAULT_SWEEP_POINTS, DEFAULT_MAX_SWEEPS, DEFAULT_FEED, JOINT_FEED, DEFAULT_FORCE_MID_N,
  DEFAULT_SETTLE_MS, DEFAULT_SAMPLE_RATE_HZ, DEFAULT_NOISE_SAMPLE_COUNT, DEFAULT_NOISE_SAMPLE_RATE_HZ,
  DEFAULT_NOISE_MIN_SAMPLES, DEFAULT_NOISE_SIGMA_FLOOR_DEG, DEFAULT_FIXED_TOLERANCE_MM, DATASET_VERSION,
};

function parseOptionalNumber(value, label, { integer = false } = {}) {
  if (value == null || value === '') return null;
  const parsed = integer ? parseInt(value, 10) : parseFloat(value);
  if (!Number.isFinite(parsed)) throw new Error(`${label} must be a number.`);
  return parsed;
}

function summarizeNoiseWarnings(noiseStats, { minSamples, sigmaFloorDeg } = {}) {
  if (!noiseStats || typeof noiseStats !== 'object') return [];
  const warnings = [];
  if (Number.isFinite(minSamples) && Number.isFinite(noiseStats.sampleCount) && noiseStats.sampleCount < minSamples) {
    warnings.push('samples_low');
  }
  if (Array.isArray(noiseStats.sigmaByMotorDeg)) {
    if (noiseStats.sigmaByMotorDeg.some((v) => !Number.isFinite(v))) warnings.push('sigma_nonfinite');
    if (Number.isFinite(sigmaFloorDeg) && noiseStats.sigmaByMotorDeg.some((v) => Number.isFinite(v) && v < sigmaFloorDeg)) {
      warnings.push('sigma_below_floor');
    }
  }
  return warnings;
}

export function combinations(arr, k) {
  if (k === 0) return [[]];
  if (!Array.isArray(arr) || arr.length < k) return [];
  const [first, ...rest] = arr;
  return [...combinations(rest, k - 1).map((c) => [first, ...c]), ...combinations(rest, k)];
}

export function permutations(arr, k) {
  if (k === 0) return [[]];
  const result = [];
  for (let i = 0; i < arr.length; i += 1) {
    const rest = [...arr.slice(0, i), ...arr.slice(i + 1)];
    for (const perm of permutations(rest, k - 1)) result.push([arr[i], ...perm]);
  }
  return result;
}

const isNaturalTarget = (target) => Number.isFinite(target?.natural);
const canonicalDriveSensorPair = (a, b) => (a <= b ? [a, b] : [b, a]);

function constraintsFor1Dof(machineConfig) {
  const dims = Number.isFinite(machineConfig?.dimensions) ? machineConfig.dimensions : 3;
  const fixed = Math.max(1, Math.floor(dims - 1));
  return Math.min(fixed, Math.max(0, machineConfig?.numAnchors ?? fixed));
}

function getMustBeInFixedSet(machineConfig) {
  return Array.isArray(machineConfig?.mustBeInFixedSet)
    ? machineConfig.mustBeInFixedSet.map((e) => Number.parseInt(e, 10)).filter(Number.isFinite)
    : [];
}

export function buildGlobalForceModes(motorIds, force, forbiddenForceAnchors = []) {
  const forbidden = new Set((forbiddenForceAnchors ?? []).filter(Number.isFinite));
  return motorIds.map((_, idx) => (forbidden.has(idx) ? 'position' : force));
}

export function buildSymmetricPulloutModes({
  motorIds, movingAnchors = new Set(), fixedAnchors = [], forbiddenForceAnchors = [],
  forceMid, forceLow, activeAnchors = null, forceMax,
} = {}) {
  const fixedSet = new Set((fixedAnchors ?? []).filter(Number.isFinite));
  const movingSet = movingAnchors instanceof Set ? movingAnchors : new Set((movingAnchors ?? []).filter(Number.isFinite));
  const forbidden = new Set((forbiddenForceAnchors ?? []).filter(Number.isFinite));
  const pullForce = resolveCollectionForce({ forceMid, forceMax, preloadMultiplier: 20 });
  return motorIds.map((_, idx) => {
    if (movingSet.has(idx) || fixedSet.has(idx) || forbidden.has(idx)) return 'position';
    return activeAnchors && !activeAnchors.includes(idx) ? forceLow : pullForce;
  });
}

function constrainFixedTarget(machineConfig, anchorIdx, value) {
  let target = Number.isFinite(value) ? Number(value) : 0;
  const bounds = machineConfig?.fixedTargetBoundsByAnchor?.[anchorIdx] ?? machineConfig?.fixedTargetBoundsByAnchor?.[String(anchorIdx)];
  if (!bounds || typeof bounds !== 'object') return target;
  if (Number.isFinite(bounds.minFixed) && target < bounds.minFixed) target = Number(bounds.minFixed);
  if (Number.isFinite(bounds.maxFixed) && target > bounds.maxFixed) target = Number(bounds.maxFixed);
  return target;
}

export function resolveForcedBuildupFactor({ forceBuildupFactor = null, preserveBuildupFactor = false } = {}) {
  return Number.isFinite(forceBuildupFactor) ? Number(forceBuildupFactor) : (preserveBuildupFactor ? null : null);
}

function parseOptionalNumberList(value, label) {
  if (value == null || value === '') return null;
  const rawItems = Array.isArray(value) ? value : String(value).split(/[,:]/).map((e) => e.trim()).filter(Boolean);
  if (rawItems.length === 0) return null;
  const out = rawItems.map((e) => Number.parseFloat(e));
  if (out.some((e) => !Number.isFinite(e))) throw new Error(`${label} must be numeric.`);
  return out;
}

export function resolveForcedBaseRadii({ forceBaseRadii = null, numAnchors = 0 } = {}) {
  if (!Array.isArray(forceBaseRadii) || forceBaseRadii.length === 0 || !Number.isFinite(numAnchors) || numAnchors <= 0) return null;
  const norm = forceBaseRadii.slice(0, numAnchors).map(Number).filter(Number.isFinite);
  if (norm.length === 0) return null;
  while (norm.length < numAnchors) norm.push(norm[0]);
  return norm;
}

function parseCollectionM666(reply) {
  const values = parseM666(reply);
  return Object.fromEntries([...'RHLJUONWIXTYSQKVZ'].filter((k) => k in values).map((k) => [k, values[k]]));
}

const formatM666Number = (v) => Number(v.toFixed(9)).toString();

export function buildM666AdjustmentCommand({ forcedBaseRadii = null, forcedBuildupFactor = null } = {}) {
  const fields = [];
  if (Array.isArray(forcedBaseRadii) && forcedBaseRadii.length > 0) {
    const parts = forcedBaseRadii.map(Number).filter(Number.isFinite);
    if (parts.length > 0) fields.push(`R${parts.map(formatM666Number).join(':')}`);
  }
  if (Number.isFinite(forcedBuildupFactor)) {
    fields.push(`Q${formatM666Number(Number(forcedBuildupFactor))}`);
    if (Number(forcedBuildupFactor) !== 0) fields.push('K0', 'V0');
  }
  return fields.length > 0 ? `M666 ${fields.join(' ')}` : null;
}

export const computeInitialForceSweepStepMm = (baseRadiusMm) =>
  (Number.isFinite(baseRadiusMm) && baseRadiusMm > 0 ? (baseRadiusMm * Math.PI) / 2 : 100);

export function resolveFixedTargets(fixedAnchors, explicitTargets, maxTravelMm, machineConfig = null) {
  const fixedCount = Array.isArray(fixedAnchors) ? fixedAnchors.length : 0;
  if (fixedCount <= 0) return [];
  let targets;
  if (Array.isArray(explicitTargets)) {
    targets = explicitTargets.slice(0, fixedCount).map((v) => (Number.isFinite(v) || isNaturalTarget(v) ? v : 0));
    while (targets.length < fixedCount) targets.push(0);
  } else {
    const value = Number.isFinite(maxTravelMm) ? maxTravelMm : 0;
    const mustFix = getMustBeInFixedSet(machineConfig);
    targets = fixedAnchors.map((axis) => (mustFix.includes(axis) ? 0 : value * (machineConfig?.defaultFixedTargetScale ?? 1)));
  }
  return targets.map((t, idx) => (isNaturalTarget(t) ? t : constrainFixedTarget(machineConfig, fixedAnchors[idx], t)));
}

export function scaleMeasuredMaxTravelMm(machineConfig, measuredMaxTravelMm) {
  if (!Number.isFinite(measuredMaxTravelMm)) return null;
  const rawScale = Number(machineConfig?.measuredMaxTravelScale);
  const scale = Number.isFinite(rawScale) && rawScale > 0 ? Math.min(1, rawScale) : 1;
  return Math.abs(Number(measuredMaxTravelMm)) * scale;
}

function normalizeSweepOptions(context) {
  if (!context || typeof context !== 'object') throw new Error('collectSweepData requires a context object.');
  const { args = {}, machineType, machineConfig, motorIds, speedup: rawSpeedup } = context;
  const config = machineConfig ?? MACHINE_CONFIGS[machineType];
  if (!config || !machineType) throw new Error(`Unknown machine type: ${machineType}`);
  if (!Array.isArray(motorIds) || motorIds.length !== config.numAnchors) throw new Error(`Motor ID mapping missing or mismatched for ${machineType}`);
  if (!Array.isArray(config.axes) || motorIds.length !== config.axes.length) {
    throw new Error(`Motor ID count (${motorIds.length}) does not match axes count (${config.axes?.length ?? 0}) for ${machineType}`);
  }

  const sweepPointsRaw = parseOptionalNumber(args.sweepPoints, 'sweepPoints', { integer: true });
  if (Number.isFinite(sweepPointsRaw) && sweepPointsRaw < 2) throw new Error('sweepPoints must be at least 2');
  const maxSweeps = parseOptionalNumber(args.maxSweeps, 'maxSweeps', { integer: true });
  const feedRaw = args.feed == null ? null : Number(args.feed);
  if (feedRaw !== null && !(Number.isFinite(feedRaw) && feedRaw > 0)) throw new Error('--feed must be a positive number.');
  const settleMsRaw = parseOptionalNumber(args.settleMs, 'settleMs');
  const forceLowRaw = parseOptionalNumber(args.forceLow, 'force-low');
  const forceMidRaw = parseOptionalNumber(args.forceMid, 'force-mid');
  const forceMaxRaw = parseOptionalNumber(args.forceMax, 'force-max');
  const sensorCollectionForce = parseOptionalNumber(args.sensorCollectionForce ?? args.sensorForce, 'sensor-collection-force');
  const forceBuildupFactor = parseOptionalNumber(args.forceBuildupFactor, 'force-buildup-factor');
  const preserveBuildupFactor = !!args.preserveBuildupFactor;
  const forceBaseRadii = parseOptionalNumberList(args.forceBaseRadii ?? args.baseRadii, 'force-base-radii');
  const noiseSampleCountRaw = parseOptionalNumber(args.noiseSamples ?? args.noiseSampleCount, 'noise-samples', { integer: true });
  const noiseSampleRateRaw = parseOptionalNumber(args.noiseSampleRateHz ?? args.noiseSampleRate ?? args.noiseSampleHz, 'noise-sample-rate');
  const noiseSampleIntervalRaw = parseOptionalNumber(args.noiseSampleIntervalMs ?? args.noiseSampleInterval, 'noise-sample-interval-ms');
  const noiseMinSamplesRaw = parseOptionalNumber(args.noiseMinSamples, 'noise-min-samples', { integer: true });
  const noiseSigmaFloorRaw = parseOptionalNumber(args.noiseSigmaFloorDeg ?? args.noiseSigmaFloor, 'noise-sigma-floor');

  let fixedTargets = null;
  if (args.fixedTargets != null && args.fixedTargets.toString().trim().length > 0) {
    const raw = args.fixedTargets.toString().trim();
    if (raw.includes(';')) throw new Error('Multiple fixed-target groups are no longer supported (super sweep removed).');
    const vals = raw.split(',').map((e) => e.trim()).filter(Boolean).map(parseFloat);
    if (vals.some((v) => !Number.isFinite(v))) throw new Error('Fixed targets must be numeric values.');
    fixedTargets = vals.length ? vals : null;
  }
  let maxTravelRaw = null;
  if (args.maxTravelMm != null && args.maxTravelMm.toString().trim().length > 0) {
    const raw = args.maxTravelMm.toString().trim();
    if (raw.includes(',') || raw.includes(';')) throw new Error('Use --fixed-targets for per-anchor values; --max-travel-mm expects one number.');
    maxTravelRaw = parseFloat(raw);
    if (!Number.isFinite(maxTravelRaw)) throw new Error('max-travel-mm must be a numeric value.');
  }
  if (fixedTargets && maxTravelRaw !== null) throw new Error('Use either --fixed-targets or --max-travel-mm, not both.');
  if (preserveBuildupFactor && forceBuildupFactor !== null) throw new Error('Use either --preserve-buildup-factor or --force-buildup-factor, not both.');
  if (args.matchedPairs && !(config.numAnchors === 5 && config.dimensions === 3 && !args.noExtraSensors)) {
    throw new Error('--matched-pairs needs the extra sensors of a 5-anchor 3D machine (drop --no-extra-sensors).');
  }

  const firmware = String(args.firmware || 'rrf').toLowerCase();
  const jointSweeps = !!args.jointSweeps;
  const parsedSpeedup = parseOptionalNumber(rawSpeedup, 'speedup');
  const noiseMinSamples = Math.max(1, noiseMinSamplesRaw ?? DEFAULT_NOISE_MIN_SAMPLES);
  let noiseSampleRateHz = Number.isFinite(noiseSampleRateRaw) && noiseSampleRateRaw > 0 ? noiseSampleRateRaw : DEFAULT_NOISE_SAMPLE_RATE_HZ;
  let noiseSampleIntervalMs = Number.isFinite(noiseSampleIntervalRaw) && noiseSampleIntervalRaw > 0
    ? noiseSampleIntervalRaw
    : 1000 / Math.max(1e-6, noiseSampleRateHz);
  noiseSampleRateHz = 1000 / noiseSampleIntervalMs;
  const forceLowProvided = forceLowRaw !== null;
  const forceMidProvided = forceMidRaw !== null;
  const forceMaxProvided = forceMaxRaw !== null;
  const forceArgsProvided = forceLowProvided && forceMidProvided && forceMaxProvided;

  return {
    machineType, machineConfig: config, firmware, motorIds,
    speedup: Number.isFinite(parsedSpeedup) && parsedSpeedup > 0 ? parsedSpeedup : 1,
    sweepPoints: sweepPointsRaw ?? DEFAULT_SWEEP_POINTS,
    maxSweeps, maxSweepCount: Math.max(1, maxSweeps ?? DEFAULT_MAX_SWEEPS),
    feed: feedRaw ?? (jointSweeps && firmware === 'rrf' ? JOINT_FEED : DEFAULT_FEED),
    settleMs: Math.max(0, settleMsRaw ?? DEFAULT_SETTLE_MS),
    forceLow: forceLowRaw ?? FORCE_TUNING_DEFAULTS.DEFAULT_FORCE_LOW_N,
    forceMid: forceMidRaw ?? FORCE_TUNING_DEFAULTS.DEFAULT_FORCE_MID_N,
    forceMax: forceMaxRaw ?? FORCE_TUNING_DEFAULTS.DEFAULT_FORCE_MAX_N,
    sensorCollectionForce: Number.isFinite(sensorCollectionForce) ? sensorCollectionForce : null,
    forceBuildupFactor: Number.isFinite(forceBuildupFactor) ? forceBuildupFactor : null,
    preserveBuildupFactor, forceBaseRadii,
    noiseSampleCount: Math.max(noiseMinSamples, noiseSampleCountRaw ?? DEFAULT_NOISE_SAMPLE_COUNT),
    noiseSampleRateHz, noiseSampleIntervalMs, noiseMinSamples,
    noiseSigmaFloorDeg: Math.max(0, noiseSigmaFloorRaw ?? DEFAULT_NOISE_SIGMA_FLOOR_DEG),
    forceLowProvided, forceMidProvided, forceMaxProvided, forceArgsProvided,
    fixedTargets, maxTravelMm: Number.isFinite(maxTravelRaw) ? Math.abs(maxTravelRaw) : null,
    sweepConfigFile: args.sweepConfigFile ?? null,
    sensorForceProfileFile: args.sensorForceProfile ?? null,
    extraSensors: config.numAnchors === 5 && config.dimensions === 3 && !args.noExtraSensors,
    matchedPairs: !!args.matchedPairs, jointSweeps,
    complianceProbe: args.complianceProbe ?? null,
    probeAnchors: args.probeAnchors ?? null,
    redistributeProbeForces: Boolean(args.redistributeProbeForces),
    complianceProbePlacement: args.complianceProbePlacement ?? 'subsweep',
    noComplianceProbe: !!args.noComplianceProbe,
    completedSweeps: parseOptionalNumber(args.completedSweeps, 'completed-sweeps', { integer: true }) ?? 0,
    debugSweep: !!args.debugSweep,
    autoTuneForce: !!args.autoTuneForce || (!args.noAutoTuneForce && !forceArgsProvided),
    noAutoTuneForce: !!args.noAutoTuneForce,
    returnToOrigin: !!args.returnToOrigin,
    outputFile: args.outputFile ?? null,
  };
}

export async function loadSensorForceProfiles(filePath) {
  const profiles = JSON.parse(await fs.readFile(filePath, 'utf8'));
  if (!Array.isArray(profiles) || profiles.length === 0) throw new Error(`Sensor force profile must contain at least one table: ${filePath}`);
  for (const p of profiles) {
    const { drive_mm: driveMm, force_n: forceN } = p;
    if (!Array.isArray(driveMm) || !Array.isArray(forceN) || driveMm.length < 2 || driveMm.length !== forceN.length
      || ![...driveMm, ...forceN].every(Number.isFinite) || forceN.some((v) => v <= 0)
      || (p.extra_sensor_force_n !== undefined && !(Number.isFinite(p.extra_sensor_force_n) && p.extra_sensor_force_n > 0))
      || driveMm.some((v, i) => i > 0 && v <= driveMm[i - 1])) {
      throw new Error(`Invalid sensor force profile in ${filePath}`);
    }
  }
  return profiles;
}

export function sensorForceProfileFor(profiles, driveAnchor, sensorAnchor, fixedAnchors, fixedTargets) {
  const matches = profiles.filter((p) => p.drive_anchor === driveAnchor && p.sensor_anchor === sensorAnchor
    && Array.isArray(p.fixed_anchors) && Array.isArray(p.fixed_lengths)
    && p.fixed_anchors.length === fixedAnchors.length && p.fixed_lengths.length === fixedTargets.length
    && fixedAnchors.every((anchor, i) => p.fixed_anchors[i] === anchor && Math.abs(p.fixed_lengths[i] - fixedTargets[i]) <= 1e-3));
  if (matches.length !== 1) {
    throw new Error(`Sensor force profile needs exactly one entry for drive ${driveAnchor}, sensor ${sensorAnchor}, fixed [${fixedAnchors}] at [${fixedTargets}]; found ${matches.length}`);
  }
  return matches[0];
}

export function sensorForceAt(profile, driveMm) {
  const { drive_mm: xs, force_n: forces } = profile;
  if (driveMm <= xs[0]) return forces[0];
  if (driveMm >= xs.at(-1)) return forces.at(-1);
  let hi = 1;
  while (xs[hi] < driveMm) hi += 1;
  return forces[hi - 1] + ((driveMm - xs[hi - 1]) / (xs[hi] - xs[hi - 1])) * (forces[hi] - forces[hi - 1]);
}

function sweepPairAllowed(config, fixed, drive, sensor) {
  const top = getMustBeInFixedSet(config);
  const lowCount = config.numAnchors - top.length;
  if (top.length !== 1 || top[0] !== config.numAnchors - 1 || lowCount < 4 || lowCount % 2) return true;
  const oppositeFixed = fixed.filter((axis) => axis < lowCount).map((axis) => (axis + lowCount / 2) % lowCount);
  return !oppositeFixed.includes(drive) && !oppositeFixed.includes(sensor);
}

export function generateSweepConfigs(machineType) {
  const cfg = MACHINE_CONFIGS[machineType];
  if (!cfg) return [];
  const all = range(cfg.numAnchors);
  const mustBeFixed = getMustBeInFixedSet(cfg);
  const configs = [];
  for (const fixedAnchors of combinations(all, constraintsFor1Dof(cfg))) {
    if (mustBeFixed.some((a) => !fixedAnchors.includes(a))) continue;
    const free = all.filter((idx) => !fixedAnchors.includes(idx));
    for (const [a, b] of combinations(free, 2)) {
      const [driveAnchor, sensorAnchor] = canonicalDriveSensorPair(a, b);
      if (sweepPairAllowed(cfg, fixedAnchors, driveAnchor, sensorAnchor)) {
        configs.push({ fixedAnchors, driveAnchor, sensorAnchor });
      }
    }
  }
  return configs;
}

function selectSizeTunePair(sweepConfigs, fixedOnlyAnchors = [], numAnchors = 0) {
  if (fixedOnlyAnchors.length === 1 && numAnchors > 4) {
    return range(numAnchors).filter((axis) => !fixedOnlyAnchors.includes(axis)).slice(0, 2);
  }
  const fixedOnly = new Set(fixedOnlyAnchors ?? []);
  const found = (sweepConfigs ?? []).find((c) => !fixedOnly.has(c.driveAnchor) && !fixedOnly.has(c.sensorAnchor) && c.driveAnchor !== c.sensorAnchor);
  return found ? [found.driveAnchor, found.sensorAnchor] : null;
}

export function selectRepresentativeConfigs(allConfigs, machineConfig, maxSweeps) {
  if (!Array.isArray(allConfigs) || allConfigs.length <= maxSweeps) return allConfigs || [];
  const cfg = machineConfig || {};
  const axes = range(cfg.numAnchors ?? 0);
  const mustBeFixed = getMustBeInFixedSet(cfg);
  const chosen = [];
  for (const fixedAnchors of combinations(axes, constraintsFor1Dof(cfg))) {
    if (mustBeFixed.some((a) => !fixedAnchors.includes(a))) continue;
    const free = axes.filter((idx) => !fixedAnchors.includes(idx));
    for (const [a, b] of combinations(free, 2)) {
      const [driveAnchor, sensorAnchor] = canonicalDriveSensorPair(a, b);
      const found = allConfigs.find((e) => e.driveAnchor === driveAnchor && e.sensorAnchor === sensorAnchor && e.fixedAnchors.join(',') === fixedAnchors.join(','));
      if (found) {
        chosen.push(found);
        if (chosen.length >= maxSweeps) return chosen;
      }
    }
  }
  return chosen.length > 0 ? chosen : allConfigs.slice(0, maxSweeps);
}

function normalizeSweepConfig(config, machineConfig) {
  if (!config || !machineConfig) return config;
  const order = (config.fixedAnchors ?? []).map((_, idx) => idx).sort((a, b) => config.fixedAnchors[a] - config.fixedAnchors[b]);
  const [driveAnchor, sensorAnchor] = canonicalDriveSensorPair(config.driveAnchor, config.sensorAnchor);
  return {
    ...config,
    fixedAnchors: order.map((idx) => config.fixedAnchors[idx]),
    driveAnchor,
    sensorAnchor,
    ...(config.fixedTargets ? { fixedTargets: order.map((idx) => config.fixedTargets[idx]) } : {}),
  };
}

export function expandSubSweepsForConfig(sweepConfig, machineConfig) {
  if (!sweepConfig) return [];
  const norm = normalizeSweepConfig(sweepConfig, machineConfig);
  const blocked = new Set([...getMustBeInFixedSet(machineConfig), ...(norm.fixedAnchors || [])]);
  const out = [];
  for (const [driveAnchor, sensorAnchor] of [[norm.driveAnchor, norm.sensorAnchor], [norm.sensorAnchor, norm.driveAnchor]]) {
    if (!Number.isFinite(driveAnchor) || !Number.isFinite(sensorAnchor) || driveAnchor === sensorAnchor) continue;
    if (blocked.has(driveAnchor) || blocked.has(sensorAnchor)) continue;
    if (!out.some((c) => c.driveAnchor === driveAnchor && c.sensorAnchor === sensorAnchor)) {
      out.push({ ...norm, driveAnchor, sensorAnchor });
    }
  }
  return out;
}

function remapDataPointsToCanonical(dataPoints, canonicalConfig, actualConfig) {
  if (!Array.isArray(dataPoints) || dataPoints.length === 0) return [];
  const same = canonicalConfig.driveAnchor === actualConfig.driveAnchor && canonicalConfig.sensorAnchor === actualConfig.sensorAnchor;
  if (same) return dataPoints.map((pt) => ({ ...pt }));
  return dataPoints.map((pt) => {
    const p = { ...pt, l_drive: pt.l_sensor, l_sensor: pt.l_drive, source_drive_anchor: actualConfig.driveAnchor, source_sensor_anchor: actualConfig.sensorAnchor };
    if ('l_drive_mu' in pt || 'l_sensor_mu' in pt) { p.l_drive_mu = pt.l_sensor_mu; p.l_sensor_mu = pt.l_drive_mu; }
    if ('assumed_tension_drive_n' in pt || 'assumed_tension_sensor_n' in pt) {
      p.assumed_tension_drive_n = pt.assumed_tension_sensor_n;
      p.assumed_tension_sensor_n = pt.assumed_tension_drive_n;
    }
    return p;
  });
}

async function prepareSweepPositioning(sendFn, sweepConfig, {
  motorIds, axes, mmPerDeg, forceMid, forceLow, forceMax, forbiddenForceAnchors = [],
  fixedTargets = [], feed = DEFAULT_FEED, recoveryFeed = feed, speedup,
}) {
  await applyForceModeState(sendFn, { motorIds, modes: motorIds.map(() => 'position') });
  const fixedAnchors = sweepConfig.fixedAnchors || [];
  const numeric = fixedAnchors.filter((_, idx) => !isNaturalTarget(fixedTargets[idx]));
  const natural = numeric.length < fixedAnchors.length;
  const moveHeld = async (targetByAnchor, heldAnchors) => {
    const starts = await getCurrentLengths(sendFn, motorIds, mmPerDeg);
    const targets = motorIds.map((_, idx) => (Number.isFinite(targetByAnchor[idx]) ? targetByAnchor[idx] : null));
    const moving = new Set(targets.flatMap((t, idx) => (t !== null && Math.abs(t - starts[idx]) > 1e-6 ? [idx] : [])));
    if (moving.size === 0) return starts;
    await applyForceModeState(sendFn, {
      motorIds,
      modes: buildSymmetricPulloutModes({
        motorIds, movingAnchors: moving, fixedAnchors: heldAnchors, forbiddenForceAnchors,
        forceMid, forceMax, forceLow, activeAnchors: natural ? [] : [sweepConfig.driveAnchor, sweepConfig.sensorAnchor],
      }),
    });
    const parts = [...moving].map((idx) => `${axes[idx]}${(targets[idx] - starts[idx]).toFixed(3)}`);
    await runMoveWithWait(sendFn, `G1 H2 ${parts.join(' ')} F${feed}`, speedup, { axes });
    return settleOnTargets(sendFn, { motorIds, axes, mmPerDeg, targets, starts, feed: recoveryFeed, speedup });
  };
  const first = new Array(motorIds.length).fill(null);
  fixedAnchors.forEach((a, idx) => { if (!isNaturalTarget(fixedTargets[idx])) first[a] = Number.isFinite(fixedTargets[idx]) ? fixedTargets[idx] : 0; });
  let lengths = await moveHeld(first, numeric);
  if (natural) {
    const second = new Array(motorIds.length).fill(null);
    fixedAnchors.forEach((a, idx) => { second[a] = isNaturalTarget(fixedTargets[idx]) ? lengths[a] + fixedTargets[idx].natural : lengths[a]; });
    lengths = await moveHeld(second, fixedAnchors);
  }
  return fixedAnchors.map((a) => lengths[a]);
}

function buildFixedTargetByAnchor(fixedAnchors, fixedTargets, motorCount) {
  if (!Array.isArray(fixedAnchors) || fixedAnchors.length === 0) return null;
  const targets = new Array(motorCount).fill(null);
  fixedAnchors.forEach((anchorIdx, i) => {
    if (Number.isFinite(anchorIdx)) targets[anchorIdx] = Array.isArray(fixedTargets) && Number.isFinite(fixedTargets[i]) ? fixedTargets[i] : 0;
  });
  return targets;
}

async function enforceFixedAnchors(sendFn, {
  motorIds, axes, mmPerDeg, fixedTargetByAnchor, feed = DEFAULT_FEED, speedup, toleranceMm = DEFAULT_FIXED_TOLERANCE_MM,
} = {}) {
  if (!Array.isArray(fixedTargetByAnchor) || fixedTargetByAnchor.length === 0) return null;
  const lengths = await getCurrentLengths(sendFn, motorIds, mmPerDeg);
  const moveParts = [];
  for (let idx = 0; idx < fixedTargetByAnchor.length; idx += 1) {
    const target = fixedTargetByAnchor[idx];
    if (!Number.isFinite(target) || !Number.isFinite(mmPerDeg?.[idx]) || !Number.isFinite(lengths[idx])) continue;
    const delta = target - lengths[idx];
    if (Math.abs(delta) > toleranceMm && axes[idx]) moveParts.push(`${axes[idx]}${delta.toFixed(3)}`);
  }
  if (moveParts.length === 0) return lengths;
  await runMoveWithWait(sendFn, `G1 H2 ${moveParts.join(' ')} F${feed}`, speedup, { axes });
  await waitForStableEncoders(sendFn, motorIds, speedup);
  return getCurrentLengths(sendFn, motorIds, mmPerDeg);
}

export async function measureMaxTravelMm(sendFn, {
  motorIds, mmPerDeg, forceLow, forceMax, pairAnchors, forbiddenForceAnchors = [], speedup, settleOptions = {},
} = {}) {
  const forbidden = new Set(forbiddenForceAnchors ?? []);
  const pairSet = new Set(pairAnchors);
  const allPos = motorIds.map(() => 'position');
  await applyForceModeState(sendFn, { motorIds, modes: allPos });
  const startLengths = await getCurrentLengths(sendFn, motorIds, mmPerDeg);
  try {
    for (const [i, fraction] of [0.25, 0.5, 0.75].entries()) {
      const modes = motorIds.map((_, idx) => (forbidden.has(idx) ? 'position' : (pairSet.has(idx) ? forceMax * fraction : forceLow)));
      await applyForceModeState(sendFn, { motorIds, modes });
      if (i < 2) await (sendFn.simulationClock?.sleep ?? baseSleep)(100);
    }
    await waitForStableEncoders(sendFn, motorIds, speedup, {
      timeoutMs: SIZE_TUNE_TRAVEL_TIMEOUT_MS, wallTimeoutMs: SIZE_TUNE_TRAVEL_TIMEOUT_MS + 30000,
      onProgress: (m) => console.log(`; size-tune travel: ${m.replace(/^; /, '')}`), ...settleOptions,
    });
    const endLengths = await getCurrentLengths(sendFn, motorIds, mmPerDeg);
    let maxTravel = 0;
    for (let idx = 0; idx < motorIds.length; idx += 1) {
      if (pairSet.has(idx) || forbidden.has(idx)) continue;
      const delta = Math.abs((endLengths[idx] ?? 0) - (startLengths[idx] ?? 0));
      if (Number.isFinite(delta)) maxTravel = Math.max(maxTravel, delta);
    }
    return Number.isFinite(maxTravel) ? maxTravel : null;
  } finally {
    await applyForceModeState(sendFn, { motorIds, modes: allPos });
  }
}

function parseSweepConfigLine(line, lineNumber) {
  const trimmed = line.trim();
  if (!trimmed || trimmed.startsWith('#')) return null;
  const parts = trimmed.split(/\s+/);
  if (parts.length < 3) throw new Error(`Invalid sweep config line ${lineNumber}: expected fixedAnchors drive sensor [fixed=targets]`);
  const fixedToken = parts[0].replace(/^\[/, '').replace(/\]$/, '');
  const fixedAnchors = fixedToken.length > 0 ? fixedToken.split(',').map((v) => parseInt(v, 10)) : [];
  const driveAnchor = parseInt(parts[1], 10);
  const sensorAnchor = parseInt(parts[2], 10);
  if (fixedAnchors.some((v) => !Number.isFinite(v)) || !Number.isFinite(driveAnchor) || !Number.isFinite(sensorAnchor)) {
    throw new Error(`Invalid sweep config line ${lineNumber}: anchors must be integers`);
  }
  if (parts.length < 4) return { fixedAnchors, driveAnchor, sensorAnchor };
  const fixedTargets = parts[3].replace(/^fixed=/, '').split(',').map((token) => {
    const nat = /^n([+-]\d+(?:\.\d+)?)?$/.exec(token);
    return nat ? { natural: Number(nat[1] ?? 0) } : Number(token);
  });
  if (!parts[3].startsWith('fixed=') || fixedTargets.length !== fixedAnchors.length
      || !fixedTargets.every((t) => Number.isFinite(t) || isNaturalTarget(t))) {
    throw new Error(`Invalid sweep config line ${lineNumber}: expected fixed=<one length or n[+-offset] per fixed anchor>`);
  }
  return { fixedAnchors, driveAnchor, sensorAnchor, fixedTargets };
}

export async function loadSweepConfigFile(filePath, machineConfig) {
  const lines = (await fs.readFile(filePath, 'utf8')).split(/\r?\n/);
  const configs = [];
  const seen = new Set();
  for (let i = 0; i < lines.length; i += 1) {
    const parsed = parseSweepConfigLine(lines[i], i + 1);
    if (!parsed) continue;
    const norm = normalizeSweepConfig(parsed, machineConfig);
    const key = `${norm.fixedAnchors.join(',')}|${norm.driveAnchor}|${norm.sensorAnchor}|${JSON.stringify(norm.fixedTargets ?? null)}`;
    if (seen.has(key)) continue;
    validateSweepConfig(norm, machineConfig);
    configs.push(norm);
    seen.add(key);
  }
  if (configs.length === 0) throw new Error(`No sweep configurations found in ${filePath}`);
  return configs;
}

export function validateSweepConfig(config, machineConfig) {
  const errors = [];
  const fixedCount = constraintsFor1Dof(machineConfig);
  const mustBeFixed = getMustBeInFixedSet(machineConfig);
  if (!Array.isArray(config.fixedAnchors) || config.fixedAnchors.length !== fixedCount) errors.push(`expected ${fixedCount} fixed anchors`);
  const all = [...config.fixedAnchors, config.driveAnchor, config.sensorAnchor];
  if (all.some((idx) => idx < 0 || idx >= machineConfig.numAnchors)) errors.push('anchor index out of range');
  if (new Set(all).size !== config.fixedAnchors.length + 2) errors.push('duplicate anchor roles in sweep config');
  if (mustBeFixed.some((a) => !config.fixedAnchors.includes(a))) errors.push(`anchors [${mustBeFixed.join(', ')}] must remain fixed`);
  if (errors.length > 0) {
    throw new Error(`Invalid sweep config (fix [${config.fixedAnchors.join(', ')}], drive ${config.driveAnchor}, sensor ${config.sensorAnchor}): ${errors.join('; ')}`);
  }
}

function spareRangeMoved(points, anchor, sigmaFloorDeg) {
  const forward = points.filter((p) => !p.approach_angles_deg);
  if (forward.length < 3) return false;
  const [a, b, c] = forward.slice(-3);
  if (b.step_index !== a.step_index + 1 || c.step_index !== b.step_index + 1) return false;
  const resolved = (from, to) => {
    const change = to.mu[anchor] - from.mu[anchor];
    const noise = Math.hypot(Math.max(sigmaFloorDeg, from.sigma[anchor]), Math.max(sigmaFloorDeg, to.sigma[anchor]));
    return Math.abs(change) > 5 * noise ? Math.sign(change) : 0;
  };
  return resolved(a, b) * resolved(b, c) === 1;
}

export function pulloutDeceleration(driveAnchor, mmPerDeg, startMm) {
  let previous = null;
  let previousSpeed = 0;
  let peak = 0;
  let slowPolls = 0;
  return ({ anglesDeg, timestampMs }) => {
    const position = anglesDeg[driveAnchor] * mmPerDeg[driveAnchor];
    const dt = timestampMs - previous?.time;
    const speed = ((previous?.position - position) * 1000) / dt;
    previous = { position, time: timestampMs };
    if (!Number.isFinite(speed) || dt < 400 || dt >= 1000) {
      previousSpeed = slowPolls = 0;
      return false;
    }
    peak = Math.max(peak, Math.min(previousSpeed, speed));
    previousSpeed = speed;
    slowPolls = speed >= -0.5 && speed < 0.16 * peak ? slowPolls + 1 : 0;
    return slowPolls >= 3 && peak > 3 && startMm - position > 60;
  };
}

export async function performForceSweep(sendFn, sweepConfig, options) {
  const {
    axes, motorIds, sweepPoints, feed, recoveryFeed = feed, speedup, mmPerDeg, stepMmByAnchor = [],
    datasetStartMs, forceLow, forceMid, forceMax, sensorCollectionForce: constantSensorForce = null,
    sensorForceProfile = null, extraSensors = false, noiseSampleCount, noiseSampleIntervalMs,
    noiseMinSamples, noiseSigmaFloorDeg, fixedAnchors, fixedTargets, forbiddenForceAnchors = [],
    baseRadiusMm = null, sensorSpoolGearRatio = 1, probeSpoolReserve = false, jointSweeps = false,
    matchedPairs = false, complianceProbeMultiples = null, redistributeProbeForces = false,
    maxSensorForceN = null, maxForceByAnchor = null, probeAnchors = null,
    mechanicalAdvantageByAnchor = null, strandsByAnchor = null, extraLengthByAnchor = null,
    weightN = 0, stepsPerRevByAnchor = null,
  } = options;
  const { driveAnchor, sensorAnchor } = sweepConfig;
  const driveAxis = axes[driveAnchor];
  const forbidden = new Set(forbiddenForceAnchors ?? []);
  const fixedSet = new Set(fixedAnchors ?? []);
  const extraForce = sensorForceProfile
    ? sensorForceProfile.extra_sensor_force_n
    : (extraSensors ? resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce: constantSensorForce }) : null);
  const extraAnchors = Number.isFinite(extraForce) && extraForce > 0
    ? motorIds.map((_, idx) => idx).filter((idx) => idx !== driveAnchor && idx !== sensorAnchor && !fixedSet.has(idx) && !forbidden.has(idx))
    : [];
  const measurementSensors = [sensorAnchor, ...extraAnchors];
  const measurementSensorForces = Object.fromEntries(extraAnchors.map((idx) => [idx, extraForce]));
  if (extraAnchors.length) {
    console.log(`; measurement sensors [${measurementSensors.join(', ')}]; extra force ${extraForce.toFixed(3)} N; pullout keeps the idle force`);
  }
  const fixedTargetByAnchor = buildFixedTargetByAnchor(fixedAnchors, fixedTargets, motorIds.length);
  const settleOptions = { validateAngles: (angles) => assertFixedAnchorAngles(angles, { fixedTargetByAnchor, mmPerDeg }) };
  const travelWaitOpts = (label) => ({
    ...settleOptions, timeoutMs: FORCE_TRAVEL_TIMEOUT_MS, wallTimeoutMs: FORCE_TRAVEL_TIMEOUT_MS + 30000,
    onProgress: (m) => console.log(`; ${label}: ${m.replace(/^; /, '')}`),
  });

  await waitForStableEncoders(sendFn, motorIds, speedup, travelWaitOpts('sweep preparation'));
  let driveStartPointMm = (await getCurrentLengths(sendFn, motorIds, mmPerDeg))[driveAnchor] ?? 0;

  const decelerating = jointSweeps ? pulloutDeceleration(driveAnchor, mmPerDeg, driveStartPointMm) : null;
  const endPullout = new Error('Pullout slowed');
  const pulloutForce = resolveCollectionForce({ forceMid, forceMax, preloadMultiplier: 20 });
  await applyForceModeState(sendFn, {
    motorIds,
    modes: motorIds.map((_, idx) => (idx === driveAnchor ? pulloutForce : (fixedSet.has(idx) || forbidden.has(idx) ? 'position' : forceLow))),
  });
  try {
    await waitForStableEncoders(sendFn, motorIds, speedup, {
      ...travelWaitOpts('sweep pullout'),
      onSample: (s) => { if (decelerating?.(s)) throw endPullout; },
      watchMotorIndices: [driveAnchor], stableWindowMs: 2000, toleranceDeg: 2.0,
    });
  } catch (error) {
    if (error !== endPullout && !(error instanceof EncoderStabilityTimeoutError)) throw error;
    console.log(error === endPullout
      ? '; sweep pullout slowed; holding drive before settling'
      : '; sweep pullout reached travel time limit; holding drive before settling');
  }

  const sensorPayoutMm = (await getCurrentLengths(sendFn, motorIds, mmPerDeg))[sensorAnchor];
  await applyForceModeState(sendFn, {
    motorIds,
    modes: motorIds.map((_, idx) => (idx === driveAnchor || fixedSet.has(idx) || forbidden.has(idx)
      ? 'position'
      : (measurementSensors.includes(idx) ? forceMid * 2.0 : forceLow))),
  });
  const forceStable = await waitForStableEncoders(sendFn, motorIds, speedup, travelWaitOpts('sweep pullout preload'));
  const endLengths = forceStable.anglesDeg.map((a, idx) => angleToLength(a, idx, mmPerDeg));

  let driveEndPointMm = endLengths[driveAnchor] ?? driveStartPointMm;
  const rawDriveInterval = [driveEndPointMm, driveStartPointMm];
  const rawDirection = Math.sign(driveStartPointMm - driveEndPointMm);
  if (sensorForceProfile) {
    const lo = Math.max(Math.min(...rawDriveInterval), sensorForceProfile.drive_mm[0]);
    const hi = Math.min(Math.max(...rawDriveInterval), sensorForceProfile.drive_mm.at(-1));
    if (hi - lo <= DEFAULT_FIXED_TOLERANCE_MM) {
      throw new UnmeasurableSweepError('No measured interval lies inside the force profile support', { rawDriveInterval });
    }
    driveEndPointMm = rawDirection >= 0 ? lo : hi;
    driveStartPointMm = rawDirection >= 0 ? hi : lo;
  }
  const totalDelta = driveStartPointMm - driveEndPointMm;
  if (!Number.isFinite(totalDelta) || Math.abs(totalDelta) <= DEFAULT_FIXED_TOLERANCE_MM) {
    throw new UnmeasurableSweepError('No measured drive interval remains for this sweep', { rawDriveInterval });
  }
  const stepDirection = Math.sign(totalDelta);
  const initialStepMm = Math.min(Math.abs(totalDelta), computeInitialForceSweepStepMm(baseRadiusMm));
  const sensorReserveMm = 180 * sensorSpoolGearRatio * mmPerDeg[sensorAnchor];
  if (!(Number.isFinite(sensorPayoutMm) && sensorReserveMm > 0)) {
    throw new Error('Cannot establish the sensor half-turn reserve from encoder gearing');
  }
  const forceAt = (target) => (sensorForceProfile
    ? sensorForceAt(sensorForceProfile, target)
    : resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce: constantSensorForce }));

  // The return to the start is a commanded move too. Allow the same
  // firmware step quantization as on the outward move, on the drive only.
  const trackingTol = DEFAULT_FIXED_TOLERANCE_MM + (stepMmByAnchor[driveAnchor] ?? 0);
  let reserveForceActive = null;
  const moveForReserve = async (target, sensorForce = forceAt(target)) => {
    if (reserveForceActive !== sensorForce) {
      if (reserveForceActive !== null && (!jointSweeps || sensorForce < reserveForceActive)) {
        await applyDataPointPreloadModes(sendFn, {
          motorIds, driveAnchor, sensorAnchors: measurementSensors, fixedAnchors, forbiddenForceAnchors,
          forceMax, forceMin: forceMid, forceMid, compliantForce: forceLow, sensorCollectionForce: sensorForce, speedup, settleOptions,
        });
      }
      await applyForceModeState(sendFn, {
        motorIds,
        modes: motorIds.map((_, idx) => (idx === driveAnchor || fixedSet.has(idx) || forbidden.has(idx)
          ? 'position'
          : (idx === sensorAnchor ? sensorForce : (measurementSensorForces[idx] ?? forceLow)))),
      });
      reserveForceActive = sensorForce;
    }
    await enforceFixedAnchors(sendFn, { motorIds, axes, mmPerDeg, fixedTargetByAnchor, feed: recoveryFeed, speedup });
    const current = await getCurrentLengths(sendFn, motorIds, mmPerDeg);
    const delta = target - current[driveAnchor];
    if (Math.abs(delta) > 1e-6) await runMoveWithWait(sendFn, `G1 H2 ${driveAxis}${delta.toFixed(3)} F${feed}`, speedup, { axes });
    let stable = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
    const correction = target - stable.anglesDeg[driveAnchor] * mmPerDeg[driveAnchor];
    if (Number.isFinite(correction) && Math.abs(correction) > trackingTol && (Math.abs(delta) <= 1e-6 || Math.abs(correction) < Math.abs(delta) * 0.5)) {
      await runMoveWithWait(sendFn, `G1 H2 ${driveAxis}${correction.toFixed(3)} F${recoveryFeed}`, speedup, { axes });
      stable = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
    }
    const measuredClockMs = sendFn.simulationClock?.now() ?? Date.now();
    const sample = await sampleEncoderNoise(sendFn, motorIds, { sampleCount: noiseSampleCount, sampleIntervalMs: noiseSampleIntervalMs, speedup });
    settleOptions.validateAngles(sample.muByMotorDeg);
    if (sample.sampleCount < noiseMinSamples || sample.muByMotorDeg.length !== motorIds.length || !sample.muByMotorDeg.every(Number.isFinite)) {
      throw new Error('Insufficient encoder evidence for the spool reserve');
    }
    const reachedMm = sample.muByMotorDeg[driveAnchor] * mmPerDeg[driveAnchor];
    if (Math.abs(reachedMm - target) > trackingTol) {
      throw new Error(`Drive did not track the spool-reserve probe target: target ${target.toFixed(3)} mm, reached ${reachedMm.toFixed(3)} mm, move ${delta.toFixed(3)} mm, tolerance ${trackingTol.toFixed(3)} mm`);
    }
    return { ...sample, stableData: stable, measuredClockMs };
  };

  const rewindMm = (s) => sensorPayoutMm - s.muByMotorDeg[sensorAnchor] * mmPerDeg[sensorAnchor];
  const needsProbe = (s) => rewindMm(s) < sensorReserveMm + 5 * Math.max(noiseSigmaFloorDeg, s.sigmaByMotorDeg[sensorAnchor]) * mmPerDeg[sensorAnchor];

  let measurementStartMm = driveEndPointMm + stepDirection * initialStepMm;
  let reserved = null;
  if (!probeSpoolReserve) {
    reserved = await moveForReserve(measurementStartMm);
    while (rewindMm(reserved) < sensorReserveMm) {
      const remaining = stepDirection * (driveStartPointMm - measurementStartMm);
      if (remaining <= DEFAULT_FIXED_TOLERANCE_MM) throw new Error('Measured sweep is too short to wind the sensor in half a spindle turn');
      const rewind = rewindMm(reserved);
      const advance = jointSweeps && rewind > sensorReserveMm * 0.5
        ? initialStepMm * Math.max(0.15, (sensorReserveMm - rewind) / rewind + 0.05)
        : initialStepMm;
      measurementStartMm += stepDirection * Math.min(initialStepMm, advance, remaining);
      reserved = await moveForReserve(measurementStartMm);
    }
  }
  const guardedStartMm = measurementStartMm;
  let reserveProbe = { accepted: false, reason: 'initial half-turn reserve' };
  const couplingProbes = [];
  if (!probeSpoolReserve && Math.abs(driveStartPointMm - measurementStartMm) <= DEFAULT_FIXED_TOLERANCE_MM) {
    throw new Error('No measurement interval remains after establishing the sensor reserve');
  }

  let sensorCollectionForce = constantSensorForce;
  let measurementClockMs = null;
  const dataPoints = [];
  const validateMeasurementAngles = (angles) => {
    if (angles.length !== motorIds.length || !angles.every(Number.isFinite)) {
      throw new Error('Incomplete encoder readings cannot establish the sensor reserve');
    }
    settleOptions.validateAngles(angles);
    const force = resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce });
    const driveMm = angles[driveAnchor] * mmPerDeg[driveAnchor];
    if (sensorForceProfile && (driveMm < sensorForceProfile.drive_mm[0] - DEFAULT_FIXED_TOLERANCE_MM
        || driveMm > sensorForceProfile.drive_mm.at(-1) + DEFAULT_FIXED_TOLERANCE_MM)) {
      throw new Error('Measurement is outside the force profile support');
    }
    const tested = reserveProbe.tested_drive_mm;
    const locallyProbed = reserveProbe.accepted && Math.abs(force - reserveProbe.sensor_force_n) < 1e-9
      && driveMm >= Math.min(...tested) - DEFAULT_FIXED_TOLERANCE_MM
      && driveMm <= Math.max(...tested) + DEFAULT_FIXED_TOLERANCE_MM;
    if (!locallyProbed && sensorPayoutMm - angles[sensorAnchor] * mmPerDeg[sensorAnchor] < sensorReserveMm) {
      throw new Error('Sensor left the reserved half-turn interval before measurement');
    }
  };
  const recordPoint = (angles, driveSetpointMm, stepIndex, stepCount, extraFields = null) => {
    validateMeasurementAngles(angles);
    const lengths = angles.map((a, idx) => angleToLength(a, idx, mmPerDeg));
    const clockMs = measurementClockMs ?? sendFn.simulationClock?.now() ?? Date.now();
    const point = {
      l_drive: lengths[driveAnchor], l_sensor: lengths[sensorAnchor],
      timestamp_ms: clockMs - datasetStartMs, clock_time_ms: clockMs,
      clock_source: sendFn.simulationClock ? 'simulation' : 'wall', raw_angles_deg: angles,
      spool_trace_session: sendFn.spoolTrace?.session_id, spool_trace_reads: sendFn.spoolTrace?.read_count,
      drive_setpoint_mm: driveSetpointMm, step_index: stepIndex, step_count: stepCount,
      collection_attempt: options.collectionAttempt ?? 0,
      fixed_target_angles_deg: fixedTargetByAnchor.map((t, idx) => (Number.isFinite(t) ? t / mmPerDeg[idx] : null)),
      fixed_error_angles_deg: fixedTargetByAnchor.map((t, idx) => (Number.isFinite(t) ? angles[idx] - t / mmPerDeg[idx] : null)),
      sensor_force_n: resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce }),
      ...(extraAnchors.length ? { extra_sensor_ranges: extraAnchors.map((anchor) => ({ anchor, force_n: extraForce, length_mm: lengths[anchor], accepted: false })) } : {}),
      spool_reserve_method: reserveProbe.accepted ? 'local_encoder_coupling' : 'half_turn',
      ...(extraFields && typeof extraFields === 'object' ? extraFields : {}),
    };
    dataPoints.push(point);
    return lengths;
  };

  const stepCount = Math.max(2, sweepPoints + 1) - 1;
  const stepDelta = (driveStartPointMm - measurementStartMm) / (Math.max(1, stepCount - 1) + (jointSweeps ? 0.6 : 0));
  let currentDrive = measurementStartMm;
  let measurementPreloadActive = false;
  const pairing = matchedPairs && (probeSpoolReserve || extraAnchors.length > 0);
  const pairOvershootMm = (stepDirection * Math.abs(probeSpoolReserve ? totalDelta / (stepCount + 1) : stepDelta)) / 2;
  const visits = range(stepCount).flatMap((i) => (pairing ? [[i + 1, false], [i + 1, true]] : [[i + 1, false]]));
  let forwardRecorded = false;

  for (const [stepIdx, reversed] of visits) {
    if (reversed && !forwardRecorded) continue;
    forwardRecorded = false;
    let target = probeSpoolReserve
      ? driveEndPointMm + totalDelta * (jointSweeps ? (stepIdx - 0.5) / stepCount : stepIdx / (stepCount + 1))
      : measurementStartMm + stepDelta * (stepIdx - 1);
    const delta = target - currentDrive;
    if (sensorForceProfile) sensorCollectionForce = forceAt(target);
    let settledMeasurement = null;
    let settledNoiseStats = null;
    let approach = null;
    measurementClockMs = null;

    if (probeSpoolReserve || extraAnchors.length) {
      let force = forceAt(target);
      approach = reversed ? await moveForReserve(target + pairOvershootMm, force) : null;
      let sample = reserved && stepIdx === 1 && !reversed ? reserved : await moveForReserve(target, force);
      if (!reversed) reserveProbe = { accepted: false, reason: 'measured half-turn reserve' };
      if (jointSweeps && probeSpoolReserve && !pairing && stepIdx === 1 && needsProbe(sample)) {
        target += (totalDelta * 0.5) / stepCount;
        force = forceAt(target);
        sensorCollectionForce = force;
        sample = await moveForReserve(target, force);
      }
      if (!reversed && probeSpoolReserve && needsProbe(sample)) {
        const radius = Math.min(initialStepMm, Math.abs(target - driveEndPointMm), Math.abs(target - driveStartPointMm)) / 2;
        const { sample: returned, ...evidence } = await probeSpoolInterval((v) => moveForReserve(v, force), {
          startSample: sample, start: target, away: target + stepDirection * radius, toward: target - stepDirection * radius,
          driveAnchor, sensorAnchor, mmPerDeg, sigmaFloorDeg: noiseSigmaFloorDeg, driveToleranceMm: trackingTol,
        });
        reserveProbe = { ...evidence, sensor_force_n: force };
        couplingProbes.push(reserveProbe);
        if (!reserveProbe.accepted) continue;
        sample = returned;
      }
      settledMeasurement = sample.stableData;
      settledNoiseStats = sample;
      measurementClockMs = sample.measuredClockMs;
    } else if (Number.isFinite(delta) && Math.abs(delta) > 1e-6) {
      if (!measurementPreloadActive) {
        await applyDataPointPreloadModes(sendFn, {
          motorIds, driveAnchor, sensorAnchors: measurementSensors, fixedAnchors, forbiddenForceAnchors,
          forceMax, forceMin: forceMid, compliantForce: forceLow, forceMid, sensorCollectionForce, speedup, settleOptions,
        });
      }
      if (fixedTargetByAnchor) await enforceFixedAnchors(sendFn, { motorIds, axes, mmPerDeg, fixedTargetByAnchor, feed: recoveryFeed, speedup });
      await runMoveWithWait(sendFn, `G1 H2 ${driveAxis}${delta.toFixed(3)} F${feed}`, speedup, { axes });
      const settled = await waitForStableEncoders(sendFn, motorIds, speedup, settleOptions);
      if (measurementPreloadActive && !sensorForceProfile) settledMeasurement = settled;
    }

    const collected = await collectDataPoint(sendFn, {
      motorIds, axes, mmPerDeg, driveAnchor, sensorAnchors: measurementSensors, fixedAnchors, forbiddenForceAnchors,
      forceMax, forceMin: forceMid, compliantForce: forceLow, forceMid, sensorCollectionForce, speedup, settleOptions,
      recordPoint, driveSetpointMm: target, stepIndex: stepIdx - 1, stepCount,
      settledMeasurement, settledNoiseStats, skipReturnModePrep: Number.isFinite(delta) && Math.abs(delta) > 1e-6,
      encoderNoiseOptions: { sampleCount: noiseSampleCount, sampleIntervalMs: noiseSampleIntervalMs, speedup },
    });
    measurementPreloadActive = true;
    forwardRecorded = true;
    const point = dataPoints.at(-1);
    if (approach) point.approach_angles_deg = approach.muByMotorDeg;
    const ns = collected?.noiseStats;
    if (ns && point) {
      Object.assign(point, { mu: ns.muByMotorDeg, sigma: ns.sigmaByMotorDeg, sample_count: ns.sampleCount, sampling_hz: ns.samplingHz });
      if (Number.isFinite(ns.durationMs)) {
        point.sample_duration_ms = ns.durationMs;
        point.noise_clock_end_ms = sendFn.simulationClock?.now() ?? Date.now();
        point.noise_clock_start_ms = point.noise_clock_end_ms - ns.durationMs;
      }
      if (Array.isArray(ns.muByMotorDeg)) {
        validateMeasurementAngles(ns.muByMotorDeg);
        point.fixed_error_angles_mu_deg = point.fixed_target_angles_deg.map((t, idx) => (Number.isFinite(t) ? ns.muByMotorDeg[idx] - t : null));
        const muLengths = ns.muByMotorDeg.map((a, idx) => angleToLength(a, idx, mmPerDeg));
        if (Number.isFinite(muLengths[driveAnchor])) point.l_drive_mu = muLengths[driveAnchor];
        if (Number.isFinite(muLengths[sensorAnchor])) point.l_sensor_mu = muLengths[sensorAnchor];
        for (const extra of point.extra_sensor_ranges ?? []) {
          extra.length_mu_mm = muLengths[extra.anchor];
          extra.accepted = spareRangeMoved(dataPoints, extra.anchor, noiseSigmaFloorDeg);
          extra.reason = extra.accepted ? 'encoder followed consecutive sweep steps' : 'insufficient resolved sweep motion';
        }
      }
      const warnings = summarizeNoiseWarnings(ns, { minSamples: noiseMinSamples, sigmaFloorDeg: noiseSigmaFloorDeg });
      if (warnings.length > 0) point.noise_warnings = warnings;
    }
    await options.onPoint?.(point, sweepConfig);
    if (Array.isArray(collected?.lengths)) currentDrive = collected.lengths[driveAnchor] ?? currentDrive;
  }

  if (dataPoints.filter((p) => !p.approach_angles_deg).length < Math.min(5, sweepPoints)) {
    throw new UnmeasurableSweepError('Insufficient coupled measurement points in the observed sweep interval', {
      rawDriveInterval, retained_points: dataPoints.length, coupling_probes: couplingProbes,
    });
  }
  const complianceProbes = await probeComplianceWithAntiphase(sendFn, {
    axes, motorIds, mmPerDeg, feed, speedup, settleOptions, driveAnchor, sensorAnchor, fixedSet, forbidden,
    measurementSensorForces, forceLow, validatePhaseAngles: validateMeasurementAngles,
    lastPoint: dataPoints.at(-1), prevPoint: dataPoints.filter((p) => !p.approach_angles_deg).at(-2) ?? null,
    redistributeProbeForces, multiples: complianceProbeMultiples, maxSensorForceN, maxForceByAnchor, probeAnchors,
    mechanicalAdvantageByAnchor, strandsByAnchor, extraLengthByAnchor, weightN,
    stepsPerRev: Array.isArray(stepsPerRevByAnchor) ? stepsPerRevByAnchor[sensorAnchor] : stepsPerRevByAnchor,
    noiseOptions: { sampleCount: noiseSampleCount, sampleIntervalMs: noiseSampleIntervalMs, speedup },
  });
  return {
    dataPoints, complianceProbe: complianceProbes[0] ?? null, complianceProbes,
    driveRange: { start: driveEndPointMm, end: driveStartPointMm },
    spoolReserve: {
      sensor_payout_mm: sensorPayoutMm, required_sensor_rewind_mm: sensorReserveMm,
      raw_measured_drive_interval_mm: rawDriveInterval,
      guarded_sensor_rewind_mm: reserved ? rewindMm(reserved) : null,
      guarded_start_drive_mm: reserved ? guardedStartMm : null,
      first_drive_mm: dataPoints[0].drive_setpoint_mm, initial_half_turn_required: !probeSpoolReserve,
      coupling_probes: couplingProbes,
    },
  };
}

const COMPLIANCE_TRACE_FAST_POLL_MS = 25;
const COMPLIANCE_TRACE_FAST_WINDOW_MS = 300;
const COMPLIANCE_TRACE_POLL_MS = 50;
const COMPLIANCE_SETTLE_TOLERANCE_DEG = 0.75;
const COMPLIANCE_TRACE_MAX_SAMPLES = 240;
const DISABLED_COMPLIANCE_PROBE_TOKENS = new Set(['0', 'off', 'false', 'none', 'disabled']);
const COMPLIANCE_PROBE_FORCE_LIMIT_FRACTION = 0.85;
const COMPLIANCE_PROBE_SLOPE_MARGIN = 1.15;
const COMPLIANCE_PROBE_MAX_STIFFNESS_COND = 1e4;

export function resolveComplianceProbeMultiples({ complianceProbe, noComplianceProbe }) {
  if (noComplianceProbe) return [];
  const spec = complianceProbe ?? (process.env.HP_SIM5_COMPLIANCE_PROBE !== undefined ? process.env.HP_SIM5_COMPLIANCE_PROBE : null);
  if (spec === null) return [];
  const trimmed = String(spec).trim().toLowerCase();
  if (!trimmed || DISABLED_COMPLIANCE_PROBE_TOKENS.has(trimmed)) return [];
  const values = trimmed.split(',').filter(Boolean).map(Number);
  if (!values.length || values.some((v) => !Number.isFinite(v) || v < 1.0)) {
    throw new Error(`Compliance probe multipliers must be finite numbers >= 1.0 (got "${spec}"); multipliers below 1.0 drop sensor tension below the verified sweep baseline.`);
  }
  return values;
}

function solveLinearSystem(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col += 1) {
    let pivot = col;
    for (let row = col + 1; row < n; row += 1) if (Math.abs(M[row][col]) > Math.abs(M[pivot][col])) pivot = row;
    if (Math.abs(M[pivot][col]) < 1e-12) return null;
    if (pivot !== col) [M[col], M[pivot]] = [M[pivot], M[col]];
    const diag = M[col][col];
    for (let j = col; j <= n; j += 1) M[col][j] /= diag;
    for (let row = 0; row < n; row += 1) {
      if (row === col) continue;
      const factor = M[row][col];
      for (let j = col; j <= n; j += 1) M[row][j] -= factor * M[col][j];
    }
  }
  return M.map((row) => row[n]);
}

function symmetricEigenvalues(matrix) {
  const n = matrix.length;
  const A = matrix.map((row) => row.slice());
  for (let iter = 0; iter < 40; iter += 1) {
    let p = 0; let q = 1; let maxOff = 0;
    for (let i = 0; i < n; i += 1) {
      for (let j = i + 1; j < n; j += 1) {
        const v = Math.abs(A[i][j]);
        if (v > maxOff) { maxOff = v; p = i; q = j; }
      }
    }
    if (maxOff < 1e-12) break;
    const [app, aqq, apq] = [A[p][p], A[q][q], A[p][q]];
    const tau = (aqq - app) / (2 * apq);
    const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
    const c = 1 / Math.hypot(1, t);
    const s = t * c;
    for (let k = 0; k < n; k += 1) {
      if (k === p || k === q) continue;
      const [akp, akq] = [A[k][p], A[k][q]];
      A[k][p] = A[p][k] = c * akp - s * akq;
      A[k][q] = A[q][k] = s * akp + c * akq;
    }
    A[p][p] = c * c * app - 2 * s * c * apq + s * s * aqq;
    A[q][q] = s * s * app + 2 * s * c * apq + c * c * aqq;
    A[p][q] = A[q][p] = 0;
  }
  return range(n).map((i) => A[i][i]);
}

function estimatePoseFromLengths(anchors, lengthsMm) {
  const dims = anchors[0].length;
  const valid = [];
  for (let i = 0; i < anchors.length; i += 1) {
    if (Array.isArray(anchors[i]) && anchors[i].length === dims && anchors[i].every(Number.isFinite) && Number.isFinite(lengthsMm[i])) {
      const homeDist = Math.hypot(...anchors[i]);
      if (homeDist > 1e-6) valid.push({ anchor: anchors[i], target: homeDist + lengthsMm[i] });
    }
  }
  if (valid.length < dims) return null;
  const pos = new Array(dims).fill(0);
  let lastStep = Infinity;
  for (let iter = 0; iter < 20; iter += 1) {
    const H = range(dims).map((i) => range(dims).map((j) => (i === j ? 1e-6 : 0)));
    const g = new Array(dims).fill(0);
    for (const { anchor, target } of valid) {
      const diff = pos.map((v, d) => v - anchor[d]);
      const dist = Math.hypot(...diff);
      if (dist < 1e-6) continue;
      const dir = diff.map((v) => v / dist);
      const err = dist - target;
      for (let i = 0; i < dims; i += 1) {
        g[i] += dir[i] * err;
        for (let j = 0; j < dims; j += 1) H[i][j] += dir[i] * dir[j];
      }
    }
    const step = solveLinearSystem(H, g);
    if (!step || !step.every(Number.isFinite)) return null;
    for (let d = 0; d < dims; d += 1) pos[d] -= step[d];
    lastStep = Math.hypot(...step);
    if (lastStep < 1e-4) break;
  }
  return pos.every(Number.isFinite) && lastStep <= 1e-2 ? pos : null;
}

const perAnchorOrDefault = (values, idx, fallback, { allowZero = false } = {}) => {
  const raw = Array.isArray(values) ? Number(values[idx]) : Number(values);
  return Number.isFinite(raw) && (allowZero ? raw >= 0 : raw > 0) ? raw : fallback;
};

export function computeSafeProbeMaxForceN({
  baseForce, sensorAnchor, heldAnchors, constantForceAnchors = [], constantForces = {},
  maxForceByAnchor = null, maxSensorForceN = null, forceLow = 0, anchors = null, lengthsMm = null,
  mechanicalAdvantageByAnchor = null, strandsByAnchor = null, extraLengthByAnchor = null, weightN = 0,
}) {
  if (!Number.isFinite(baseForce) || baseForce <= 0 || !Array.isArray(heldAnchors) || heldAnchors.length === 0) return null;
  const limitOf = (idx) => {
    const raw = Array.isArray(maxForceByAnchor) ? Number(maxForceByAnchor[idx]) : (idx === sensorAnchor ? Number(maxSensorForceN) : Number(maxForceByAnchor));
    return Number.isFinite(raw) && raw > 0 ? raw : null;
  };
  const sensorLimit = limitOf(sensorAnchor);
  const heldLimits = heldAnchors.map(limitOf);
  if (sensorLimit === null || heldLimits.some((l) => l === null)) return null;

  const maxIdx = Math.max(sensorAnchor, ...heldAnchors, ...(constantForceAnchors ?? []));
  if (!Array.isArray(anchors) || !Array.isArray(lengthsMm) || anchors.length <= maxIdx || lengthsMm.length <= maxIdx) return null;
  const dims = Array.isArray(anchors[0]) ? anchors[0].length : 0;
  // The probe cap needs the absolute held-line tensions. With more held cables
  // than dimensions, different prestress distributions can satisfy the same
  // equilibrium, so the baseline tensions cannot be inferred.
  if (dims < 2 || heldAnchors.length !== dims) return null;
  if (![sensorAnchor, ...heldAnchors, ...constantForceAnchors].every((idx) => Array.isArray(anchors[idx]) && anchors[idx].length === dims && anchors[idx].every(Number.isFinite) && Math.hypot(...anchors[idx]) > 1e-3)) return null;

  const pos = estimatePoseFromLengths(anchors, lengthsMm);
  if (!pos) return null;
  const geomOf = (idx) => {
    const v = anchors[idx].map((a, d) => a - pos[d]);
    const dist = Math.hypot(...v);
    return dist > 1e-3 ? { dist, unit: v.map((x) => x / dist) } : null;
  };
  const gSensor = geomOf(sensorAnchor);
  const gHeld = heldAnchors.map(geomOf);
  const gConst = constantForceAnchors.map(geomOf);
  if (!gSensor || gHeld.some((g) => !g) || gConst.some((g) => !g)) return null;

  const invR = heldAnchors.map((idx, k) => {
    const ma = perAnchorOrDefault(mechanicalAdvantageByAnchor, idx, 1);
    const strands = perAnchorOrDefault(strandsByAnchor, idx, 1);
    const extra = perAnchorOrDefault(extraLengthByAnchor, idx, 0, { allowZero: true });
    const relC = (ma * gHeld[k].dist + extra) / (ma * ma * strands);
    return Number.isFinite(relC) && relC > 0 ? 1 / relC : null;
  });
  if (invR.some((v) => v === null)) return null;

  const kSys = range(dims).map((i) => range(dims).map((j) => gHeld.reduce((acc, g, k) => acc + invR[k] * g.unit[i] * g.unit[j], 0)));
  const eigs = symmetricEigenvalues(kSys);
  const minEig = Math.min(...eigs);
  if (!eigs.every(Number.isFinite) || minEig <= 0 || Math.max(...eigs) / minEig > COMPLIANCE_PROBE_MAX_STIFFNESS_COND) return null;

  const rhsBase = new Array(dims).fill(0);
  if (dims >= 3 && Number.isFinite(weightN) && weightN > 0) rhsBase[dims - 1] += weightN;
  for (let d = 0; d < dims; d += 1) {
    rhsBase[d] -= baseForce * gSensor.unit[d];
    constantForceAnchors.forEach((idx, k) => {
      const fc = Number(constantForces[idx] ?? forceLow);
      if (Number.isFinite(fc) && fc > 0) rhsBase[d] -= fc * gConst[k].unit[d];
    });
  }

  const yBase = solveLinearSystem(kSys, rhsBase);
  const qVec = solveLinearSystem(kSys, gSensor.unit);
  if (!yBase?.every(Number.isFinite) || !qVec?.every(Number.isFinite)) return null;
  const dot = (a, b) => a.reduce((acc, v, d) => acc + v * b[d], 0);
  const tBase = gHeld.map((g, k) => invR[k] * dot(g.unit, yBase));
  const slope = gHeld.map((g, k) => -invR[k] * dot(g.unit, qVec));
  if (!tBase.every(Number.isFinite) || !slope.every(Number.isFinite)) return null;

  const eqResid = rhsBase.map((target, d) => gHeld.reduce((acc, g, k) => acc + g.unit[d] * tBase[k], 0) - target);
  if (Math.hypot(...eqResid) > 1e-3 * (1 + Math.hypot(...rhsBase))) return null;

  const minTaut = Math.max(0.5 * (Number.isFinite(forceLow) && forceLow > 0 ? forceLow : 0), 0.05);
  let safeCap = COMPLIANCE_PROBE_FORCE_LIMIT_FRACTION * sensorLimit;
  for (let k = 0; k < heldAnchors.length; k += 1) {
    const maxHeld = COMPLIANCE_PROBE_FORCE_LIMIT_FRACTION * heldLimits[k];
    if (tBase[k] <= minTaut || tBase[k] >= maxHeld) return null;
    if (slope[k] > 1e-6) safeCap = Math.min(safeCap, baseForce + (maxHeld - tBase[k]) / (slope[k] * COMPLIANCE_PROBE_SLOPE_MARGIN));
    else if (slope[k] < -1e-6) safeCap = Math.min(safeCap, baseForce + (minTaut - tBase[k]) / (slope[k] * COMPLIANCE_PROBE_SLOPE_MARGIN));
  }
  return Number.isFinite(safeCap) && safeCap > baseForce ? safeCap : null;
}

export async function probeCompliance(sendFn, {
  motorIds, mmPerDeg, speedup, settleOptions, driveAnchor, sensorAnchor, fixedSet, forbidden,
  measurementSensorForces, forceLow, lastPoint, multiples = null, redistributeProbeForces = false, maxSensorForceN = null,
  maxForceByAnchor = null, probeAnchors = null, mechanicalAdvantageByAnchor = null,
  strandsByAnchor = null, extraLengthByAnchor = null, weightN = 0, noiseOptions,
}) {
  const resolved = Array.isArray(multiples) ? multiples : (process.env.HP_SIM5_COMPLIANCE_PROBE ?? '').split(',').filter(Boolean).map(Number);
  if (resolved.some((v) => !Number.isFinite(v) || v < 1.0)) throw new Error('Compliance probe multipliers must be finite numbers >= 1.0');
  if (!resolved.length || !lastPoint) return null;
  const base = lastPoint.sensor_force_n;
  const baseAngles = lastPoint.mu ?? lastPoint.raw_angles_deg;
  if (!Number.isFinite(base) || base <= 0 || !Array.isArray(baseAngles) || baseAngles.length !== motorIds.length) return null;

  const heldAnchors = motorIds.map((_, idx) => idx).filter((idx) => idx === driveAnchor || fixedSet.has(idx) || forbidden.has(idx));
  const heldSet = new Set(heldAnchors);
  const constantForceAnchors = motorIds.map((_, idx) => idx).filter((idx) => idx !== sensorAnchor && !heldSet.has(idx));
  const constantForces = Object.fromEntries(constantForceAnchors.map((idx) => [idx, measurementSensorForces[idx] ?? forceLow]));
  const cap = computeSafeProbeMaxForceN({
    baseForce: base, sensorAnchor, heldAnchors, constantForceAnchors, constantForces, maxForceByAnchor, maxSensorForceN, forceLow,
    anchors: probeAnchors, lengthsMm: Array.isArray(mmPerDeg) ? baseAngles.map((a, i) => angleToLength(a, i, mmPerDeg)) : null,
    mechanicalAdvantageByAnchor, strandsByAnchor, extraLengthByAnchor, weightN,
  });
  if (!Number.isFinite(cap) || cap <= base + 0.05) {
    console.log(`; compliance probe on sensor ${sensorAnchor} skipped (no safe finite force headroom above ${base.toFixed(2)} N)`);
    return null;
  }

  const probeModesFor = (sensorForce) => motorIds.map((_, idx) => (heldSet.has(idx) ? 'position' : (idx === sensorAnchor ? sensorForce : (constantForces[idx] ?? forceLow))));
  const now = () => sendFn.simulationClock?.now() ?? Date.now();
  const roundAngles = (angles) => angles.map((v) => Number(Number(v).toFixed(4)));
  const basePollMs = Number.isFinite(settleOptions?.pollIntervalMs) ? settleOptions.pollIntervalMs : 500;
  const baseTolDeg = Number.isFinite(settleOptions?.toleranceDeg) ? settleOptions.toleranceDeg : 1.5;
  const targetNoiseSamples = Math.max(1, Math.floor(Number.isFinite(noiseOptions?.sampleCount) ? noiseOptions.sampleCount : DEFAULT_NOISE_SAMPLE_COUNT));

  const settleStepWithTrace = async (commandClockMs, prevLevel) => {
    const tMs = [0];
    const anglesDeg = [roundAngles(prevLevel.mu_deg)];
    const startRead = sendFn.spoolTrace && prevLevel.spool_trace_session === sendFn.spoolTrace.session_id ? prevLevel.spool_trace_reads : null;
    const reads = Number.isInteger(startRead) ? [startRead] : null;
    const settleResult = await waitForStableEncoders(sendFn, motorIds, speedup, {
      ...(settleOptions || {}),
      pollIntervalMs: Math.min(basePollMs, COMPLIANCE_TRACE_POLL_MS),
      pollIntervalFn: (el) => Math.min(basePollMs, el < COMPLIANCE_TRACE_FAST_WINDOW_MS ? COMPLIANCE_TRACE_FAST_POLL_MS : COMPLIANCE_TRACE_POLL_MS),
      toleranceDeg: Math.min(baseTolDeg, COMPLIANCE_SETTLE_TOLERANCE_DEG),
      onSample: ({ timestampMs, anglesDeg: sampleAngles }) => {
        const dt = Number(Math.max(0, timestampMs - commandClockMs).toFixed(1));
        if (dt <= 0 && tMs.length === 1) return;
        const rounded = roundAngles(sampleAngles);
        if (tMs.length < COMPLIANCE_TRACE_MAX_SAMPLES) {
          tMs.push(dt); anglesDeg.push(rounded); reads?.push(sendFn.spoolTrace.read_count);
        } else {
          tMs[tMs.length - 1] = dt; anglesDeg[anglesDeg.length - 1] = rounded;
          if (reads) reads[reads.length - 1] = sendFn.spoolTrace.read_count;
        }
      },
    });
    return { settleResult, trace: { t_ms: tMs, angles_deg: anglesDeg, ...(reads && { reads }) } };
  };

  const tracePlace = () => (sendFn.spoolTrace ? { spool_trace_session: sendFn.spoolTrace.session_id, spool_trace_reads: sendFn.spoolTrace.read_count } : {});
  const baselinePlace = sendFn.spoolTrace && lastPoint.spool_trace_session != null && Number.isInteger(lastPoint.spool_trace_reads)
    ? { spool_trace_session: lastPoint.spool_trace_session, spool_trace_reads: lastPoint.spool_trace_reads }
    : tracePlace();
  const levels = [{
    force_n: base, mu_deg: baseAngles, sigma_deg: lastPoint.sigma ?? null,
    clock_ms: lastPoint.noise_clock_end_ms ?? lastPoint.clock_time_ms ?? now(), direction: 'baseline', ...baselinePlace,
  }];

  const captureLevel = async (force, previousForce, commandClockMs, stepCapture) => {
    const quiet = stepCapture?.settleResult?.quietSamples;
    let sample;
    if (Array.isArray(quiet) && quiet.length >= targetNoiseSamples) {
      const tail = quiet.slice(-targetNoiseSamples);
      const durationMs = Math.max(0, tail.at(-1).timestampMs - tail[0].timestampMs);
      sample = summarizeEncoderSamples(motorIds.map((_, idx) => tail.map((e) => e.anglesDeg[idx])), {
        durationMs, intervalMs: tail.length > 1 ? durationMs / (tail.length - 1) : 0,
      });
    } else {
      sample = await sampleEncoderNoise(sendFn, motorIds, noiseOptions);
    }
    if (Array.isArray(mmPerDeg) && Array.isArray(sample.muByMotorDeg)) {
      for (const h of heldAnchors) {
        if (!Number.isFinite(mmPerDeg[h]) || !Number.isFinite(sample.muByMotorDeg[h]) || !Number.isFinite(baseAngles[h])) continue;
        const driftMm = Math.abs((sample.muByMotorDeg[h] - baseAngles[h]) * mmPerDeg[h]);
        if (driftMm > DEFAULT_FIXED_TOLERANCE_MM) {
          console.log(`; compliance probe on sensor ${sensorAnchor} aborted: held anchor ${h} drifted ${driftMm.toFixed(2)} mm`);
          return false;
        }
      }
    }
    levels.push({
      force_n: force, mu_deg: sample.muByMotorDeg, sigma_deg: sample.sigmaByMotorDeg, clock_ms: now(),
      force_command_clock_ms: commandClockMs, direction: force > previousForce ? 'loading' : 'unloading',
      ...(stepCapture?.trace?.t_ms.length >= 2 ? { trace: stepCapture.trace } : {}), ...tracePlace(),
    });
    return true;
  };

  let currentForce = base;
  let aborted = false;
  let probeError = null;
  try {
    const peak = Math.max(...resolved);
    const scale = redistributeProbeForces && peak > 1 ? Math.min(base, (cap - base) / (peak - 1)) : base;
    for (const multiple of resolved) {
      const requested = scale === base ? base * multiple : base + (multiple - 1) * scale;
      const force = Math.min(Math.max(requested, base), cap);
      const prevLevel = levels.at(-1);
      if (!Number.isFinite(force) || force <= 0 || Math.abs(force - prevLevel.force_n) < 0.05) continue;
      currentForce = force;
      const commandClockMs = now();
      await applyForceModeState(sendFn, { motorIds, modes: probeModesFor(force) });
      const stepCapture = await settleStepWithTrace(commandClockMs, prevLevel);
      if (!await captureLevel(force, prevLevel.force_n, commandClockMs, stepCapture)) { aborted = true; break; }
    }
  } catch (err) {
    probeError = err;
    throw err;
  } finally {
    if (Math.abs(currentForce - base) >= 0.05) {
      const prevLevel = levels.at(-1);
      const commandClockMs = now();
      let stepCapture = null;
      try {
        await applyForceModeState(sendFn, { motorIds, modes: probeModesFor(base) });
        stepCapture = await settleStepWithTrace(commandClockMs, prevLevel);
      } catch (restoreErr) {
        const msg = `Failed to restore compliance probe base force (${base.toFixed(2)} N) on sensor ${sensorAnchor}: ${restoreErr?.message ?? restoreErr}`;
        // oxlint-disable-next-line no-unsafe-finally -- Restoration failure takes priority and includes the probe error.
        throw new Error(probeError ? `${msg} (after probe error: ${probeError?.message ?? probeError})` : msg, { cause: restoreErr });
      }
      if (!aborted && !probeError) aborted = !await captureLevel(base, currentForce, commandClockMs, stepCapture);
    }
  }
  if (aborted || levels.length < 2) return null;
  console.log(`; compliance probe on sensor ${sensorAnchor}: ${levels.map((l) => l.force_n.toFixed(2)).join(', ')} N`);
  return {
    drive_anchor: driveAnchor, sensor_anchor: sensorAnchor, held_anchors: heldAnchors,
    constant_force_anchors: constantForceAnchors, constant_forces_n: constantForces,
    clock_source: sendFn.simulationClock ? 'simulation' : 'wall', levels,
  };
}

export async function probeComplianceWithAntiphase(sendFn, options) {
  const first = await probeCompliance(sendFn, options);
  if (!first) return [];
  const pairId = `pair_d${options.driveAnchor}_s${options.sensorAnchor}`;
  Object.assign(first, { pair_id: pairId, phase_role: 'primary', antiphase_verified: false });
  const now = () => sendFn.simulationClock?.now() ?? Date.now();
  const phaseStart = now();
  const { report, sample } = await positionComplianceAntiphase(sendFn, options, first);
  report.elapsed_ms = now() - phaseStart;
  first.antiphase_positioning = report;
  if (!sample) {
    console.log(`; antiphase compliance probe skipped on sensor ${options.sensorAnchor}: ${report.status}`);
    return [first];
  }
  const second = await probeCompliance(sendFn, {
    ...options,
    lastPoint: {
      sensor_force_n: options.lastPoint.sensor_force_n, mu: sample.muByMotorDeg,
      sigma: sample.sigmaByMotorDeg, clock_time_ms: sample.clockMs, ...(sample.spoolTracePlace ?? {}),
    },
  });
  if (!second) { report.status = 'companion_rejected'; return [first]; }
  const phaseLevels = compareCompliancePhaseLevels(first, second, report.period_deg);
  const phaseMeta = {
    pair_id: pairId, antiphase_verified: phaseLevels.every((l) => l.verified),
    achieved_sensor_delta_deg: report.achieved_sensor_delta_deg,
    achieved_electrical_phase_deg: report.achieved_electrical_phase_deg,
    phase_levels: phaseLevels,
  };
  Object.assign(first, phaseMeta);
  Object.assign(second, phaseMeta, { phase_role: 'antiphase' });
  return [first, second];
}

export async function collectSweepData(send, context) {
  const options = normalizeSweepOptions(context);
  const {
    machineType, machineConfig, firmware, motorIds, speedup, sweepPoints, maxSweepCount, feed, settleMs,
    noiseSampleCount, noiseSampleRateHz, noiseSampleIntervalMs, noiseMinSamples, noiseSigmaFloorDeg,
    fixedTargets: fixedTargetsSpec, maxTravelMm: maxTravelOverride, debugSweep, autoTuneForce, returnToOrigin,
    outputFile: outputFileOverride, forceMaxProvided, forceBuildupFactor, preserveBuildupFactor, forceBaseRadii,
  } = options;
  const recoveryFeed = options.jointSweeps ? Math.min(feed, DEFAULT_FEED) : feed;
  const positioningFeed = options.jointSweeps && machineConfig.numAnchors === 5 ? Math.min(feed, FIVE_LINE_POSITIONING_FEED) : recoveryFeed;
  let { forceLow, forceMid, forceMax, sensorCollectionForce } = options;
  const outputFile = outputFileOverride || `sweep_data_${machineType}_${Date.now()}.json`;

  const sweepConfigs = options.sweepConfigFile
    ? await loadSweepConfigFile(options.sweepConfigFile, machineConfig)
    : (() => {
      const all = generateSweepConfigs(machineType);
      return all.length > maxSweepCount ? selectRepresentativeConfigs(all, machineConfig, maxSweepCount) : all;
    })();
  const sensorForceProfiles = options.sensorForceProfileFile ? await loadSensorForceProfiles(options.sensorForceProfileFile) : null;
  const profileModels = new Set((sensorForceProfiles ?? []).map((p) => p.strain_model ?? 'legacy'));
  if (profileModels.size > 1) throw new Error('Cannot mix sensor force profile strain models');
  const profileModel = sensorForceProfiles ? [...profileModels][0] : null;
  if (options.matchedPairs && options.completedSweeps < 3 && sensorForceProfiles?.some((p) => !(p.extra_sensor_force_n > 0))) {
    throw new Error('--matched-pairs needs extra_sensor_force_n in every sensor force profile.');
  }

  if (debugSweep) {
    console.log(`Planned sweeps (${sweepConfigs.length}):`);
    for (const sweep of sweepConfigs) {
      const sub = expandSubSweepsForConfig(sweep, machineConfig);
      console.log(`  fix [${sweep.fixedAnchors.join(', ')}], drive ${sweep.driveAnchor}, sensor ${sweep.sensorAnchor}${sub.length > 1 ? ` (sub-sweeps: ${sub.map((c) => `[d${c.driveAnchor}->s${c.sensorAnchor}]`).join(', ')})` : ''}`);
    }
  }

  const sweeps = [];
  const rejectedSweeps = [];
  const datasetStartMs = send.simulationClock?.now() ?? Date.now();
  const m666Before = parseCollectionM666((await send('M666'))?.reply);
  const complianceProbeMultiples = resolveComplianceProbeMultiples(options);

  if (options.jointSweeps) {
    const q = Number(m666Before.Q ?? 0);
    if (forceBaseRadii != null || forceBuildupFactor != null) throw new Error('Joint calibration requires fixed spool radii and no M666 overrides');
    if (!Number.isFinite(m666Before.S) || m666Before.S <= 0) throw new Error('Joint calibration requires configured positive rope stiffness (M666 S)');
    if (q !== 0 && (!Number.isFinite(q) || q < 0 || m666Before.K || m666Before.V
        || m666Before.O == null || [m666Before.O].flat().some((n) => n !== 1)
        || options.matchedPairs || complianceProbeMultiples.length)) {
      throw new Error('Joint buildup needs one line per spool, K0 V0 and no compliance probes or matched pairs');
    }
  }
  if (firmware === 'rrf') {
    try {
      const cVal = parseM666_1((await send('M666.1'))?.reply).C;
      if (cVal !== undefined) {
        const cList = Array.isArray(cVal) ? cVal : [cVal];
        if (cList.length > 0 && cList.every((v) => Number.isFinite(v) && v >= 0)) m666Before.structural_compliance = cList;
      }
    } catch { /* older firmware without M666.1 */ }
  }
  const { R, V } = parseM669((await send('M669'))?.reply);
  if (firmware === 'rrf') await send('G91');

  const forcedBuildupFactor = resolveForcedBuildupFactor({ forceBuildupFactor, preserveBuildupFactor });
  const forcedBaseRadii = resolveForcedBaseRadii({ forceBaseRadii, numAnchors: machineConfig.numAnchors });
  const m666AdjustmentCommand = buildM666AdjustmentCommand({ forcedBaseRadii, forcedBuildupFactor });
  let m666Adjusted = null;
  if (m666AdjustmentCommand) {
    await send(m666AdjustmentCommand);
    const afterReply = await send('M666');
    m666Adjusted = parseCollectionM666(afterReply?.reply);
    if (Number.isFinite(forcedBuildupFactor) && !(Math.abs(Number(m666Adjusted?.Q) - Number(forcedBuildupFactor)) <= 1e-4)) {
      throw new Error(`Firmware did not accept ${m666AdjustmentCommand}: ${afterReply?.reply}`);
    }
  }

  const m666ForCollection = m666Adjusted && typeof m666Adjusted === 'object' ? m666Adjusted : m666Before;
  await context.configureSimulator?.({
    lineLayeringEnabled: Boolean(context.args?.lineLayering || (Number.isFinite(Number(m666ForCollection?.Q)) && Number(m666ForCollection.Q) !== 0)),
  });
  const mmPerDeg = machineConfig.axes.map((_, idx) => computeMmPerDegree(m666ForCollection, idx));
  const missingAxes = machineConfig.axes.filter((_, idx) => !(mmPerDeg[idx] > 0));
  if (missingAxes.length) throw new Error(`Firmware M666 did not provide encoder scale for [${missingAxes.join(', ')}]`);
  const m92Values = parseM92((await send('M92'))?.reply);
  const stepMmByAnchor = machineConfig.axes.map((axis) => (m92Values[axis] > 0 ? 1 / m92Values[axis] : 0));
  attachDebugState(send, { mmPerDeg });

  const forbiddenForceAnchors = getMustBeInFixedSet(machineConfig);
  const overconstrained = machineConfig.numAnchors > machineConfig.dimensions + 1;
  // Redundant layouts use the tuned low force. Other layouts use the 1 N sequential default.
  const returnOrigin = (midForce) => returnMotorsToOrigin(send, {
    motorIds, axes: machineConfig.axes, mmPerDeg, feed: recoveryFeed, returnFeed: feed, speedup,
    ...(overconstrained ? { midForce, forbiddenForceAnchors, returnFirstAnchors: forbiddenForceAnchors } : {}),
  });

  let forceTuningMeta = null;
  if (autoTuneForce) {
    const forbiddenSet = new Set(forbiddenForceAnchors);
    const autoTuneConfig = sweepConfigs.find((c) => !forbiddenSet.has(c.driveAnchor)) ?? sweepConfigs[0];
    if (!autoTuneConfig) {
      console.log('; auto-tune force skipped (no sweep configs)');
    } else {
      console.log('; auto-tune force start');
      const tuned = await tuneForce(send, { config: autoTuneConfig }, {
        axes: machineConfig.axes, motorIds, mmPerDeg, feed: recoveryFeed, returnFeed: feed, speedup,
        forbiddenForceAnchors, forceLow, forceMid, forceMax, forceMaxProvided,
      });
      ({ forceLow, forceMid, forceMax } = tuned);
      forceTuningMeta = tuned.tuningMeta ?? null;
    }
  }

  const forceTuning = {
    auto_tuned: autoTuneForce, method: autoTuneForce ? 'force-thresholds' : 'manual',
    tuned_at: autoTuneForce ? new Date().toISOString() : undefined,
    force_low_n: forceLow, force_mid_n: forceMid, force_max_n: forceMax,
    pullout_force_n: resolveCollectionForce({ forceMid, forceMax, preloadMultiplier: 20 }),
    ...(forceTuningMeta ?? {}),
  };
  const checkpointFile = `${outputFile}.force-tuning.json`;
  await fs.mkdir(path.dirname(checkpointFile), { recursive: true });
  await fs.writeFile(`${checkpointFile}.tmp`, JSON.stringify({
    version: '1.0',
    stage: !autoTuneForce ? 'manual_force_selection_before_sweeps' : (forceTuningMeta?.tuning_failed ? 'force_tuning_failed_fallback_selected' : 'force_tuning_complete_before_sweeps'),
    timestamp: new Date().toISOString(), machine_type: machineType, firmware, m666: m666ForCollection, mm_per_degree: mmPerDeg,
    requested_sensor_collection_force_n: sensorCollectionForce,
    sensor_collection_force_n: resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce }),
    force_tuning: forceTuning,
  }, null, 2));
  await fs.rename(`${checkpointFile}.tmp`, checkpointFile);
  console.log(`; force-tuning checkpoint saved to ${checkpointFile}`);

  for (const mode of [forceMid, forceMid * 0.5, forceLow, 'position']) {
    await applyForceModeState(send, { motorIds, modes: mode === 'position' ? motorIds.map(() => 'position') : buildGlobalForceModes(motorIds, mode, forbiddenForceAnchors) });
    await waitForStableEncoders(send, motorIds, speedup);
  }

  const useFixedTargets = fixedTargetsSpec !== null || (sweepConfigs.length > 0 && sweepConfigs.every((c) => c.fixedTargets));
  let maxTravelMm = Number.isFinite(maxTravelOverride) ? maxTravelOverride : null;
  const tunedTravel = forceTuningMeta?.d_max_deg * mmPerDeg[forceTuningMeta?.active_anchor];
  if (options.jointSweeps && !useFixedTargets && maxTravelMm === null && Number.isFinite(tunedTravel) && tunedTravel > 0) {
    maxTravelMm = tunedTravel * (machineConfig.numAnchors === 5 ? 0.55 : 0.5);
    console.log(`; starting excursion from force tuning: ${maxTravelMm} mm`);
  }
  if (!useFixedTargets && maxTravelMm === null) {
    const sizeTunePair = selectSizeTunePair(sweepConfigs, forbiddenForceAnchors, machineConfig.numAnchors);
    if (!sizeTunePair) {
      console.log('; size-tune skipped (no force-capable anchor pair)');
    } else {
      const rawTravel = await measureMaxTravelMm(send, {
        motorIds, mmPerDeg, forceLow, forceMax: resolveCollectionForce({ forceMid, forceMax, preloadMultiplier: 20 }),
        pairAnchors: sizeTunePair, forbiddenForceAnchors, speedup,
      });
      maxTravelMm = scaleMeasuredMaxTravelMm(machineConfig, rawTravel);
      if (Number.isFinite(maxTravelMm)) {
        console.log(Number.isFinite(rawTravel) && Math.abs(rawTravel - maxTravelMm) > 1e-9
          ? `; size-tune max travel raw=${rawTravel.toFixed(3)}mm scaled=${maxTravelMm.toFixed(3)}mm`
          : `; size-tune max travel=${maxTravelMm.toFixed(3)}mm`);
      } else {
        console.log('; size-tune failed; using 0.0mm');
      }
      await returnMotorsToOrigin(send, {
        motorIds, axes: machineConfig.axes, mmPerDeg, feed: recoveryFeed, returnFeed: feed, speedup,
        midForce: forceLow, forbiddenForceAnchors, returnFirstAnchors: overconstrained ? forbiddenForceAnchors : [],
      });
    }
  }
  if (!Number.isFinite(maxTravelMm)) maxTravelMm = 0;

  const m666Vec = (key) => machineConfig.axes.map((_, idx) => Number(Array.isArray(m666ForCollection?.[key]) ? m666ForCollection[key][idx] : m666ForCollection?.[key]));
  const m666At = (key, idx, fb = undefined) => (Array.isArray(m666ForCollection?.[key]) ? m666ForCollection[key][idx] : (m666ForCollection?.[key] ?? fb));
  const maxForceByAnchor = m666Vec('X');
  const mechanicalAdvantageByAnchor = m666Vec('U');
  const strandsByAnchor = m666Vec('N');
  const extraLengthByAnchor = m666Vec('Y');
  const stepsPerRevByAnchor = m666Vec('J');
  const weightN = Number.isFinite(Number(m666ForCollection?.W)) ? Number(m666ForCollection.W) * 9.81 : 0;

  let sweepOrdinal = 0;
  for (const sweepConfig of sweepConfigs) {
    sweepOrdinal += 1;
    let fixedTargets = resolveFixedTargets(sweepConfig.fixedAnchors, sweepConfig.fixedTargets ?? fixedTargetsSpec, maxTravelMm, machineConfig);
    const five = machineConfig.numAnchors === 5;
    if (options.jointSweeps && !useFixedTargets && !sweepConfig.fixedTargets && sweepOrdinal === (five ? 3 : 1)) {
      fixedTargets = resolveFixedTargets(
        sweepConfig.fixedAnchors,
        sweepConfig.fixedAnchors.map((axis, i) => (forbiddenForceAnchors.includes(axis) ? -maxTravelMm * (five ? 1 : 0.5) : (five ? 0 : fixedTargets[i]))),
        maxTravelMm, machineConfig,
      );
    }
    const fixedDesc = useFixedTargets ? fixedTargets.map((v) => (isNaturalTarget(v) ? `n${v.natural >= 0 ? '+' : ''}${v.natural}` : v.toFixed(3))).join(', ') : '';
    const subSweeps = expandSubSweepsForConfig(sweepConfig, machineConfig);
    console.log(`\nSweep ${sweepOrdinal}/${sweepConfigs.length}: fix [${sweepConfig.fixedAnchors.join(', ')}], pair ${sweepConfig.driveAnchor}/${sweepConfig.sensorAnchor}${fixedDesc ? `, fixed targets [${fixedDesc}]` : ''}`);
    if (subSweeps.length === 0) { console.warn('  No valid sub-sweeps (fixed-only anchor or invalid config); skipping.'); continue; }

    const aggregatedPoints = [];
    const recoveryEvents = [];
    const directionForces = [];
    const spoolReserves = [];
    const complianceProbes = [];
    let rejected = false;

    for (let i = 0; i < subSweeps.length; i += 1) {
      const subCfg = subSweeps[i];
      console.log(`  Sub-sweep ${i + 1}/${subSweeps.length}: drive ${subCfg.driveAnchor}, sensor ${subCfg.sensorAnchor}`);
      let sweepResult;
      try {
        sweepResult = await collectWithSlipRecovery(send, async (forces, attempt) => {
          if (attempt > 0) {
            await returnMotorsToOrigin(send, {
              motorIds, axes: machineConfig.axes, mmPerDeg, feed: recoveryFeed, speedup,
              midForce: forces.forceLow, forbiddenForceAnchors, returnFirstAnchors: overconstrained ? forbiddenForceAnchors : [],
            });
          }
          if (!options.jointSweeps || i === 0 || attempt > 0 || options.matchedPairs || complianceProbeMultiples.length) {
            const positioned = await prepareSweepPositioning(send, subCfg, {
              motorIds, axes: machineConfig.axes, mmPerDeg, ...forces, forbiddenForceAnchors, fixedTargets,
              feed: attempt > 0 ? recoveryFeed : positioningFeed, recoveryFeed, speedup,
            });
            if (i > 0 && positioned.some((v, j) => Math.abs(v - fixedTargets[j]) > 1e-6)) {
              throw new UnmeasurableSweepError('Reversal could not restore the original fixed lengths');
            }
            fixedTargets = positioned;
          }
          return performForceSweep(send, subCfg, {
            axes: machineConfig.axes, motorIds, sweepPoints, feed, recoveryFeed, speedup, mmPerDeg, stepMmByAnchor,
            datasetStartMs, ...forces, extraSensors: options.extraSensors,
            sensorForceProfile: sensorForceProfiles ? sensorForceProfileFor(sensorForceProfiles, subCfg.driveAnchor, subCfg.sensorAnchor, sweepConfig.fixedAnchors, fixedTargets) : null,
            collectionAttempt: attempt, noiseSampleCount, noiseSampleIntervalMs, noiseMinSamples, noiseSigmaFloorDeg,
            fixedAnchors: sweepConfig.fixedAnchors, fixedTargets, forbiddenForceAnchors, onPoint: context.onPoint,
            baseRadiusMm: m666At('R', subCfg.driveAnchor),
            sensorSpoolGearRatio: m666At('H', subCfg.sensorAnchor, 1) / m666At('L', subCfg.sensorAnchor, 1),
            probeSpoolReserve: options.completedSweeps >= 3, jointSweeps: options.jointSweeps,
            matchedPairs: options.matchedPairs, redistributeProbeForces: options.redistributeProbeForces,
            complianceProbeMultiples: options.complianceProbePlacement === 'sweep-end' && i < subSweeps.length - 1 ? [] : complianceProbeMultiples,
            maxSensorForceN: maxForceByAnchor[subCfg.sensorAnchor], maxForceByAnchor, probeAnchors: options.probeAnchors,
            mechanicalAdvantageByAnchor, strandsByAnchor, extraLengthByAnchor, weightN, stepsPerRevByAnchor,
          });
        }, {
          motorIds, forceLow, forceMid, forceMax, sensorCollectionForce,
          profiled: sensorForceProfiles !== null,
          onRecovery: (r) => context.onRecovery?.({ ...r, sweep: subCfg, direction: i }),
        });
      } catch (error) {
        if (!(error instanceof UnmeasurableSweepError) || options.completedSweeps < 3) throw error;
        await applyForceModeState(send, { motorIds, modes: motorIds.map(() => 'position') });
        await returnMotorsToOrigin(send, {
          motorIds, axes: machineConfig.axes, mmPerDeg, feed: recoveryFeed, speedup,
          midForce: forceLow, forbiddenForceAnchors, returnFirstAnchors: overconstrained ? forbiddenForceAnchors : [],
        });
        rejectedSweeps.push({
          fixed_anchors: sweepConfig.fixedAnchors, fixed_lengths: fixedTargets,
          drive_anchor: sweepConfig.driveAnchor, sensor_anchor: sweepConfig.sensorAnchor,
          direction: i, reason: error.message, evidence: error.evidence,
        });
        console.log(`; rejected unmeasurable sweep after returning to origin: ${error.message}`);
        rejected = true;
        break;
      }
      ({ forceMid, forceMax, sensorCollectionForce } = sweepResult.forces);
      recoveryEvents.push(...sweepResult.recoveries.map((e) => ({ ...e, direction: i })));
      spoolReserves.push({ direction: i, ...sweepResult.spoolReserve });
      const probes = Array.isArray(sweepResult.complianceProbes) && sweepResult.complianceProbes.length
        ? sweepResult.complianceProbes
        : (sweepResult.complianceProbe ? [sweepResult.complianceProbe] : []);
      complianceProbes.push(...probes.map((p) => ({ direction: i, ...p })));
      directionForces.push({
        drive_anchor: subCfg.driveAnchor, sensor_anchor: subCfg.sensorAnchor,
        sensor_force_n: resolveCollectionForce(sweepResult.forces),
        pullout_force_n: resolveCollectionForce({ forceMid, forceMax, preloadMultiplier: 20 }),
      });
      aggregatedPoints.push(...remapDataPointsToCanonical(sweepResult.dataPoints, sweepConfig, subCfg));
    }

    if (rejected) continue;
    const driveVals = aggregatedPoints.map((p) => p?.l_drive).filter(Number.isFinite);
    sweeps.push({
      id: `sweep_${String(sweepOrdinal).padStart(3, '0')}`,
      fixed_anchors: sweepConfig.fixedAnchors,
      fixed_lengths: sweepConfig.fixedAnchors.map((_, idx) => (Number.isFinite(fixedTargets[idx]) ? fixedTargets[idx] : 0)),
      drive_anchor: sweepConfig.driveAnchor, sensor_anchor: sweepConfig.sensorAnchor,
      drive_range: driveVals.length ? { start: Math.min(...driveVals), end: Math.max(...driveVals), unit: 'mm' } : null,
      data_points: aggregatedPoints,
      metadata: {
        sweep_method: 'position', feed_rate: feed,
        sensor_force_n: resolveCollectionForce({ forceMid, forceMax, sensorCollectionForce }),
        sensor_force_profile: sensorForceProfiles !== null, sensor_force_profile_model: profileModel,
        strand_tension_n: sensorForceProfiles?.[0]?.strand_tension_n,
        direction_forces: directionForces, slip_recoveries: recoveryEvents, spool_reserves: spoolReserves,
        ...(complianceProbes.length ? { compliance_probes: complianceProbes } : {}), settle_ms: settleMs,
      },
    });
    console.log(`  Collected ${aggregatedPoints.length} points from ${subSweeps.length} sub-sweep${subSweeps.length === 1 ? '' : 's'}`);
    if (returnToOrigin && sweepOrdinal < sweepConfigs.length) {
      await returnOrigin(forceLow);
      console.log('Returned all motors to encoder origin (between sweeps).');
    }
  }

  Object.assign(forceTuning, {
    force_low_n: forceLow, force_mid_n: forceMid, force_max_n: forceMax,
    pullout_force_n: resolveCollectionForce({ forceMid, forceMax, preloadMultiplier: 20 }),
  });
  const noiseOriginDeg = Array.isArray(forceTuning?.noise_sigma_deg) ? forceTuning.noise_sigma_deg.map((v) => (Number.isFinite(v) ? v : null)) : null;
  const noiseOriginMm = noiseOriginDeg && mmPerDeg.length
    ? noiseOriginDeg.map((v, idx) => (Number.isFinite(v) && Number.isFinite(mmPerDeg[idx]) ? v * mmPerDeg[idx] : null))
    : null;
  const maxTravelMeta = useFixedTargets ? undefined : maxTravelMm;
  const dataset = {
    version: DATASET_VERSION, observation_protocol: 'hardware-v1',
    machine_type: machineType, num_anchors: machineConfig.numAnchors, dimensions: machineConfig.dimensions,
    timestamp: new Date().toISOString(),
    config: {
      angles_unit: 'deg', lengths_unit: 'mm',
      m666_before_data_collection: m666Before, m666_adjusted_by_data_collector: m666Adjusted ?? undefined,
      m669: { R, V }, m92: m92Values, mm_per_degree: mmPerDeg, extra_sensors_enabled: options.extraSensors,
      noise_model: { project_zero_tension: false },
      notes: {
        buildup_factor_forced: Number.isFinite(forcedBuildupFactor) ? forcedBuildupFactor : undefined,
        base_radii_forced_mm: forcedBaseRadii ?? undefined,
      },
      force_tuning: forceTuning,
      max_travel_mm: Number.isFinite(maxTravelMeta) ? maxTravelMeta : undefined,
      encoder_noise_origin_deg: noiseOriginDeg ?? undefined, encoder_noise_origin_mm: noiseOriginMm ?? undefined,
      encoder_noise: {
        method: 'mad', units: 'deg', sigma_floor_deg: noiseSigmaFloorDeg, min_samples: noiseMinSamples,
        sample_count: noiseSampleCount, sample_interval_ms: noiseSampleIntervalMs, sample_rate_hz: noiseSampleRateHz,
      },
    },
    sweeps, acquisition_rejections: rejectedSweeps,
    spool_trace: send.spoolTrace && [{ ...send.spoolTrace, mm_per_degree: mmPerDeg }],
  };

  const outputDir = path.dirname(outputFile);
  if (outputDir && outputDir !== '.') await fs.mkdir(outputDir, { recursive: true });
  await fs.writeFile(outputFile, JSON.stringify(dataset, null, 2));
  console.log(`\nSaved ${sweeps.length} sweeps to ${outputFile}`);

  if (returnToOrigin) {
    await returnOrigin(forceLow);
    console.log('Returned all motors to encoder origin.');
    if (send.spoolTrace) {
      dataset.spool_trace = [{ ...send.spoolTrace, mm_per_degree: mmPerDeg }];
      await fs.writeFile(`${outputFile}.tmp`, JSON.stringify(dataset, null, 2));
      await fs.rename(`${outputFile}.tmp`, outputFile);
    }
  }
  return { sweeps, outputFile, collectionOptions: options };
}
