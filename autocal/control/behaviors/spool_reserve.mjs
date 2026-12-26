import { calibration } from '../../../hp_kinematics/bindings/calibration.mjs';

// Verify only the local interval just probed, under one sensor preload. Encoder
// coupling is evidence of a tensioned transmission, not an empty-spool sensor.
export class UnmeasurableSweepError extends Error {
  constructor(message, evidence = {}) { super(message); this.evidence = evidence; }
}

async function portableProbe(moveAndSample, {
  startSample, start, away, toward, driveAnchor, sensorAnchor, mmPerDeg, sigmaFloorDeg, driveToleranceMm = 0,
}) {
  const reading = (sample) => [
    sample?.muByMotorDeg?.[driveAnchor], sample?.muByMotorDeg?.[sensorAnchor],
    sample?.sigmaByMotorDeg?.[driveAnchor], sample?.sigmaByMotorDeg?.[sensorAnchor],
  ].map(value => Number.isFinite(value) ? value : NaN);
  const advance = calibration.startProbe(start, away, toward, mmPerDeg[driveAnchor], sigmaFloorDeg,
    driveToleranceMm, ...(startSample ? reading(startSample) : []));
  let request = advance();
  let sample;
  while (request.action === 'move') {
    sample = await moveAndSample(request.targetMm);
    request = advance(...reading(sample));
  }
  switch (request.action) {
    case 'driveLost': throw new Error('Spool probe did not restore the held drive');
    case 'hysteresis': return { accepted: false, reason: 'hysteretic sensor return' };
    case 'unresolved': return { accepted: false, reason: 'unresolved coupling or return mismatch' };
    case 'accept':
    case 'reject': {
      const accepted = request.action === 'accept';
      return { accepted, reason: accepted ? 'reversible encoder coupling' : 'flat, reversed or hysteretic response',
        sample, tested_drive_mm: [start, toward], sensor_response_deg: request.sensorResponseDeg };
    }
    default: throw new Error('Invalid spool probe reading');
  }
}

export async function probeSpoolInterval(moveAndSample, options) {
  const { startSample, start, away, toward, driveAnchor, sensorAnchor, mmPerDeg,
    sigmaFloorDeg, driveToleranceMm = 0 } = options;
  const scale = mmPerDeg[driveAnchor];
  if (![start, away, toward, scale, sigmaFloorDeg, driveToleranceMm].every(Number.isFinite)
      || scale <= 0 || sigmaFloorDeg < 0 || driveToleranceMm < 0 || driveAnchor === sensorAnchor
      || !((away < start && start < toward) || (toward < start && start < away))) {
    throw new Error('Invalid spool probe limits');
  }
  if (calibration) return portableProbe(moveAndSample, options);
  const valid = (sample, axis) => Number.isFinite(sample?.muByMotorDeg?.[axis])
    && Number.isFinite(sample?.sigmaByMotorDeg?.[axis]) && sample.sigmaByMotorDeg[axis] >= 0;
  const complete = sample => valid(sample, driveAnchor) && valid(sample, sensorAnchor);
  const threshold = (a, b, axis) => 5 * Math.hypot(
    Math.max(sigmaFloorDeg, a.sigmaByMotorDeg[axis]),
    Math.max(sigmaFloorDeg, b.sigmaByMotorDeg[axis]),
  );
  const tracks = (sample, target) => {
    if (!complete(sample)) return false;
    const tolerance = Math.max(5 * Math.max(sigmaFloorDeg, sample.sigmaByMotorDeg[driveAnchor]), driveToleranceMm / scale);
    return Number.isFinite(tolerance) && Math.abs(sample.muByMotorDeg[driveAnchor] - target / scale) <= tolerance;
  };
  const recovers = (a, b, axis) => {
    if (!valid(b, axis)) return false;
    const limit = Math.max(threshold(a, b, axis), axis === driveAnchor ? driveToleranceMm / scale : 0);
    return Number.isFinite(limit) && Math.abs(a.muByMotorDeg[axis] - b.muByMotorDeg[axis]) <= limit;
  };
  // The reserve decision just sampled this target at the probe force.
  // Keep the original repositioning if the tighter probe tolerance needs it.
  const base = startSample && tracks(startSample, start) ? startSample : await moveAndSample(start);
  if (!complete(base)) throw new Error('Invalid spool probe reading');
  const unresolved = { accepted: false, reason: 'unresolved coupling or return mismatch' };
  if (!tracks(base, start)) return unresolved;
  const farther = await moveAndSample(away);
  const returned = await moveAndSample(start);
  if (!recovers(base, returned, driveAnchor)) throw new Error('Spool probe did not restore the held drive');
  if (!recovers(base, returned, sensorAnchor)) return { accepted: false, reason: 'hysteretic sensor return' };
  if (!tracks(farther, away)) return unresolved;
  const outward = farther.muByMotorDeg[sensorAnchor] - base.muByMotorDeg[sensorAnchor];
  if (!Number.isFinite(outward) || Math.abs(outward) <= threshold(base, farther, sensorAnchor)) return unresolved;
  const nearer = await moveAndSample(toward);
  const restored = await moveAndSample(start);
  if (!recovers(base, restored, driveAnchor)) throw new Error('Spool probe did not restore the held drive');
  if (!recovers(base, restored, sensorAnchor)) return { accepted: false, reason: 'hysteretic sensor return' };
  const inward = Number.isFinite(nearer?.muByMotorDeg?.[sensorAnchor])
    ? nearer.muByMotorDeg[sensorAnchor] - base.muByMotorDeg[sensorAnchor] : NaN;
  const accepted = tracks(nearer, toward) && Number.isFinite(inward)
    && Math.abs(inward) > threshold(base, nearer, sensorAnchor) && outward * inward < 0;
  return { accepted, reason: accepted ? 'reversible encoder coupling' : 'flat, reversed or hysteretic response',
    sample: restored,
    tested_drive_mm: [start, toward], sensor_response_deg: inward };
}
