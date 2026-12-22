import { applyForceModeState, FixedAnchorDriftError } from '../primitives/uncalibrated_actions.mjs';
import { UnmeasurableSweepError } from './spool_reserve.mjs';

// A held motor that moved more than a full turn did not slip under load: the
// machine no longer matches what the collector believes, so retrying is unsafe.
const GROSS_DRIFT_DEG = 360;

// Retry the whole direction: never mix points from before/after a slip.
export async function collectWithSlipRecovery(send, collect, {
  motorIds, forceLow, forceMid, forceMax, sensorCollectionForce,
  profiled = false, onRecovery, maxRetries = 3,
}) {
  let forces = { forceLow, forceMid, forceMax, sensorCollectionForce };
  const recoveries = [];
  for (let attempt = 0; ; attempt += 1) {
    try {
      const result = await collect(forces, attempt);
      return { ...result, forces, recoveries };
    } catch (error) {
      if (!(error instanceof FixedAnchorDriftError)) throw error;
      await applyForceModeState(send, { motorIds, modes: motorIds.map(() => 'position') });
      if (Math.abs(error.driftDeg) > GROSS_DRIFT_DEG) {
        throw new Error(`Stopping with all motors held: ${error.message}, more than one full turn, which no force reduction can explain`, { cause: error });
      }
      const lower = force => Math.min(force, Math.max(forceLow, force * .5));
      const reduced = {
        forceLow,
        forceMid: lower(forces.forceMid),
        forceMax: lower(forces.forceMax),
        sensorCollectionForce: !profiled && Number.isFinite(forces.sensorCollectionForce)
          ? lower(forces.sensorCollectionForce) : forces.sensorCollectionForce,
      };
      const atIdle = reduced.forceMid === forces.forceMid && reduced.forceMax === forces.forceMax
        && reduced.sensorCollectionForce === forces.sensorCollectionForce;
      if (attempt >= maxRetries || atIdle) {
        const reason = attempt >= maxRetries ? `Slip recovery exhausted after ${maxRetries} retries`
          : 'Cannot reduce sweep forces below idle preload';
        const message = `${reason}: ${error.message}`;
        if (profiled) {
          throw new UnmeasurableSweepError(message, { anchor: error.anchor, drift_deg: error.driftDeg, recoveries });
        }
        throw new Error(message, { cause: error });
      }
      const recovery = { discarded_attempt: attempt, anchor: error.anchor, drift_deg: error.driftDeg,
        previous_forces: forces, reduced_forces: reduced };
      recoveries.push(recovery);
      const action = profiled ? 'lowering positioning and pullout forces, keeping the measurement profile'
        : 'lowering forces';
      console.log(`; slip recovery ${attempt + 1}/${maxRetries}: ${error.message}; ${action} and restarting direction`);
      await onRecovery?.(recovery);
      forces = reduced;
    }
  }
}
