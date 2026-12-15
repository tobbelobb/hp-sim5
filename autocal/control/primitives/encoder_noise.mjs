import { parseEncoderReply, sleep as baseSleep } from './encoder_utils.mjs';

const MAD_SCALE = 1.4826;
const DEFAULT_NOISE_SAMPLE_COUNT = 16;
const DEFAULT_NOISE_SAMPLE_RATE_HZ = 40;
const DEFAULT_NOISE_MIN_SAMPLES = 8;
const DEFAULT_NOISE_SIGMA_FLOOR_DEG = 0.02;

export const ENCODER_NOISE_DEFAULTS = {
  DEFAULT_NOISE_SAMPLE_COUNT,
  DEFAULT_NOISE_SAMPLE_RATE_HZ,
  DEFAULT_NOISE_MIN_SAMPLES,
  DEFAULT_NOISE_SIGMA_FLOOR_DEG,
  MAD_SCALE,
};

export function median(values) {
  if (!Array.isArray(values) || values.length === 0) return NaN;
  const sorted = values.slice().sort((a, b) => a - b);
  const mid = Math.floor(sorted.length / 2);
  return sorted.length % 2 === 1 ? sorted[mid] : 0.5 * (sorted[mid - 1] + sorted[mid]);
}

export function robustStdMad(values) {
  if (!Array.isArray(values)) return NaN;
  const finite = values.filter(Number.isFinite);
  if (finite.length === 0) return NaN;
  const med = median(finite);
  return Number.isFinite(med) ? MAD_SCALE * median(finite.map((v) => Math.abs(v - med))) : NaN;
}

function meanFinite(values) {
  if (!Array.isArray(values)) return NaN;
  let sum = 0;
  let origin = 0;
  let count = 0;
  for (const v of values) {
    if (!Number.isFinite(v)) continue;
    if (count === 0) origin = v;
    // Sum small deviations to avoid accumulating rounding error from large
    // unwrapped angles, even when all observations are identical.
    sum += v - origin;
    count += 1;
  }
  return count > 0 ? origin + sum / count : NaN;
}

export function applySigmaFloor(sigmas, sigmaFloor) {
  const floor = Number.isFinite(sigmaFloor) && sigmaFloor >= 0 ? sigmaFloor : 0;
  const sigmaEff = [];
  const belowFloor = [];
  const nonFinite = [];
  for (const s of Array.isArray(sigmas) ? sigmas : []) {
    const isBad = !Number.isFinite(s);
    const isLow = isBad || s < floor;
    sigmaEff.push(isLow ? floor : s);
    belowFloor.push(isLow);
    nonFinite.push(isBad);
  }
  return { sigmaEff, belowFloor, nonFinite, sigmaFloor: floor };
}

export function summarizeEncoderSamples(samplesByMotor, { durationMs = 0, intervalMs = 0 } = {}) {
  const sampleCount = Array.isArray(samplesByMotor) && samplesByMotor.length > 0 ? samplesByMotor[0].length : 0;
  return {
    muByMotorDeg: samplesByMotor.map(meanFinite),
    sigmaByMotorDeg: samplesByMotor.map(robustStdMad),
    sampleCount,
    durationMs,
    intervalMs,
    samplingHz: durationMs > 0 ? (sampleCount / durationMs) * 1000 : null,
  };
}

export async function sampleEncoderNoise(sendFn, motorIds, options = {}) {
  if (!Array.isArray(motorIds) || motorIds.length === 0) {
    return { muByMotorDeg: [], sigmaByMotorDeg: [], sampleCount: 0, durationMs: 0, intervalMs: 0, samplingHz: null };
  }
  const {
    sampleCount = DEFAULT_NOISE_SAMPLE_COUNT,
    sampleRateHz = DEFAULT_NOISE_SAMPLE_RATE_HZ,
    sampleIntervalMs = null,
    sleepFn = sendFn.simulationClock?.sleep ?? baseSleep,
    nowFn = sendFn.simulationClock?.now ?? (() => Date.now()),
  } = options;
  const intervalMsEff = Math.max(1, Number.isFinite(sampleIntervalMs)
    ? sampleIntervalMs
    : 1000 / Math.max(1e-6, Number.isFinite(sampleRateHz) ? sampleRateHz : DEFAULT_NOISE_SAMPLE_RATE_HZ));
  const targetSamples = Math.max(1, Math.floor(sampleCount));
  const samplesByMotor = Array.from({ length: motorIds.length }, () => []);
  const startMs = nowFn();

  for (let i = 0; i < targetSamples; i += 1) {
    const angles = parseEncoderReply((await sendFn(`M569.3 P${motorIds.join(':')}`))?.reply);
    if (angles.length === motorIds.length && angles.every(Number.isFinite)) {
      angles.forEach((v, idx) => samplesByMotor[idx].push(v));
    }
    await sleepFn(intervalMsEff);
  }

  return summarizeEncoderSamples(samplesByMotor, { durationMs: nowFn() - startMs, intervalMs: intervalMsEff });
}
