import { runMoveWithWait } from '../primitives/encoder_utils.mjs';
import { sampleEncoderNoise } from '../primitives/encoder_noise.mjs';
import { waitForStableEncoders } from '../primitives/uncalibrated_actions.mjs';

const PHASE_TOLERANCE_DEG = 45;
const MIN_MOVE_MM = 0.001;
const MAX_INTERVAL_FRACTION = 0.45;
const DRIVE_READBACK_TOLERANCE_MM = 0.05;

function electricalShift(sensorDelta, period) {
  return Math.abs(sensorDelta) % period * 360 / period;
}

function isAntiphase(sensorDelta, period) {
  return Math.abs(electricalShift(sensorDelta, period) - 180) <= PHASE_TOLERANCE_DEG;
}

export async function positionComplianceAntiphase(send, options, probe) {
  const {
    axes, motorIds, mmPerDeg, driveAnchor, sensorAnchor, lastPoint, prevPoint,
    feed, speedup, settleOptions, noiseOptions, stepsPerRev = 200, validatePhaseAngles,
  } = options;
  const steps = Number(stepsPerRev);
  const period = 1440 / (Number.isFinite(steps) && steps >= 8 ? steps : 200);
  const reference = probe.levels[0].mu_deg;
  const restored = probe.levels.at(-1);
  const previous = prevPoint?.mu ?? prevPoint?.raw_angles_deg;
  const mmPerDegree = mmPerDeg?.[driveAnchor];
  const endpoint = reference[driveAnchor] * mmPerDegree;
  const interval = previous?.[driveAnchor] * mmPerDegree - endpoint;
  const sensorInterval = previous?.[sensorAnchor] - reference[sensorAnchor];
  const report = { status: 'unreachable', period_deg: period, moves: [] };
  if (!axes?.[driveAnchor] || !Number.isFinite(interval) || Math.abs(interval) <= 1
      || !Number.isFinite(sensorInterval) || Math.abs(sensorInterval) <= 0.2
      || restored.force_n !== lastPoint.sensor_force_n || probe.levels.length < 2) {
    return { report, sample: null };
  }

  const inward = Math.sign(interval);
  const bound = Math.abs(interval) * MAX_INTERVAL_FRACTION;
  let gain = sensorInterval / Math.abs(interval);
  const phaseAt = angles => angles[sensorAnchor] - reference[sensorAnchor];
  const distanceAt = angles => (angles[driveAnchor] * mmPerDegree - endpoint) * inward;
  const inside = distance => Number.isFinite(distance)
    && distance >= -DRIVE_READBACK_TOLERANCE_MM && distance <= bound + DRIVE_READBACK_TOLERANCE_MM;
  const eligible = angles => {
    try {
      validatePhaseAngles?.(angles);
      return true;
    } catch (error) {
      report.status = 'invalid_pose';
      report.reason = error.message;
      return false;
    }
  };
  let phase = phaseAt(restored.mu_deg);
  let position = distanceAt(restored.mu_deg);
  report.restored_sensor_delta_deg = phase;
  if (!Number.isFinite(phase) || !inside(position) || !eligible(restored.mu_deg)) {
    return { report, sample: null };
  }

  // Find the closest half-period image reachable by travelling into the measured interval.
  const projectedPhase = phase + gain * (Math.max(0, position) - position);
  const sign = Math.sign(gain);
  const periodIndex = Math.ceil((sign * projectedPhase - period / 2) / period);
  const targetPhase = sign * (periodIndex + 0.5) * period;
  const target = position + (targetPhase - phase) / gain;
  if (!isAntiphase(phase, period) && (target < 0 || target > bound)) return { report, sample: null };

  // Each sample keeps the trace place of its measurement, for the companion probe's baseline (A14).
  const placeOf = level => (level.spool_trace_session != null && Number.isInteger(level.spool_trace_reads)
    ? { spool_trace_session: level.spool_trace_session, spool_trace_reads: level.spool_trace_reads }
    : null);
  let sample = { muByMotorDeg: restored.mu_deg, sigmaByMotorDeg: restored.sigma_deg, clockMs: restored.clock_ms,
    forceObservation: restored.force_observation, spoolTracePlace: placeOf(restored) };
  for (let attempt = 0; attempt < 2 && !isAntiphase(phase, period); attempt++) {
    const next = position + (targetPhase - phase) / gain;
    if (next < 0 || next > bound || Math.abs(next - position) < MIN_MOVE_MM) break;
    const move = Number(((next - position) * inward).toFixed(3));
    // Include command rounding in the bound. Subsequent corrections stay in the same interval.
    const commanded = position + move * inward;
    if (commanded < 0 || commanded > bound) break;
    await runMoveWithWait(send, `G1 H2 ${axes[driveAnchor]}${move.toFixed(3)} F${feed}`, speedup, { axes });
    await waitForStableEncoders(send, motorIds, speedup, settleOptions);
    sample = await sampleEncoderNoise(send, motorIds, noiseOptions);
    sample.clockMs = send.simulationClock?.now() ?? Date.now();
    sample.spoolTracePlace = send.spoolTrace
      ? placeOf({ spool_trace_session: send.spoolTrace.session_id, spool_trace_reads: send.spoolTrace.read_count })
      : null;
    const reached = distanceAt(sample.muByMotorDeg);
    const measuredPhase = phaseAt(sample.muByMotorDeg);
    report.moves.push({ drive_move_mm: move, drive_inward_mm: reached, sensor_delta_deg: measuredPhase });
    report.status = 'phase_missed';
    if (!Number.isFinite(measuredPhase) || !inside(reached) || !eligible(sample.muByMotorDeg)) {
      return { report, sample: null };
    }
    const measuredGain = (measuredPhase - phase) / (reached - position);
    position = reached;
    phase = measuredPhase;
    // Do not chase an unresponsive or sign-reversed sensor.
    if (!Number.isFinite(measuredGain) || measuredGain * gain <= 0) break;
    gain = measuredGain;
  }
  report.achieved_sensor_delta_deg = phase;
  report.achieved_electrical_phase_deg = electricalShift(phase, period);
  if (!isAntiphase(phase, period)) return { report, sample: null };
  report.status = 'baseline_verified';
  return { report, sample };
}

export function compareCompliancePhaseLevels(primary, companion, period) {
  let matchedHistory = true;
  return primary.levels.map((first, index) => {
    const second = companion.levels[index];
    matchedHistory = matchedHistory && !!second && Math.abs(first.force_n - second.force_n) < 0.1;
    const delta = second?.mu_deg[primary.sensor_anchor] - first.mu_deg[primary.sensor_anchor];
    return {
      primary_level: index,
      companion_level: second ? index : null,
      primary_force_n: first.force_n,
      companion_force_n: second?.force_n ?? null,
      electrical_phase_deg: Number.isFinite(delta) ? electricalShift(delta, period) : null,
      verified: matchedHistory && isAntiphase(delta, period),
    };
  });
}
