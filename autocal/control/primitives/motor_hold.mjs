import { applyForceModeState } from './uncalibrated_actions.mjs';
import { forceModeOutcomes } from './spool_trace.mjs';

// The collector exits with this code when it could not confirm that the motors hold position.
export const MOTORS_NOT_HELD_EXIT_CODE = 4;
// Together with two holds these stay below COLLECTOR_STOP_TIMEOUT_S in autocal.py.
const IN_FLIGHT_WAIT_MS = 1000;
const LATE_WAIT_MS = 2000;
const HOLD_TIMEOUT_MS = 3000;

// Settles with `promise`, or runs `onTimeout` after `ms`.
function withTimeout(promise, ms, onTimeout) {
  let timer;
  const timeout = new Promise((resolve, reject) => {
    timer = setTimeout(() => { try { resolve(onTimeout()); } catch (error) { reject(error); } }, ms);
  });
  return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

// Accepts only a reply that reports position mode for every motor and an error for none.
function assertHeld(reply, motorCount) {
  const lines = String(reply ?? '').split(/\r?\n/);
  const held = lines.some(line => forceModeOutcomes(line, motorCount).every(outcome => outcome === 'position'));
  if (!held || lines.some(line => /^\s*(?:!!|error\b)/i.test(line))) {
    throw new Error(`the firmware answered ${JSON.stringify(String(reply ?? '').trim())}`);
  }
}

// A collection leaves motors in torque mode between commands, so ending it early must put
// them back in position mode. `sendGcode` should reach the firmware even after the session's
// ordinary transport has failed.
export function createMotorHold(motorIds, sendGcode, {
  inFlightWaitMs = IN_FLIGHT_WAIT_MS, lateWaitMs = LATE_WAIT_MS, timeoutMs = HOLD_TIMEOUT_MS,
} = {}) {
  let stopping = null;
  // Commands without a reply yet, and whether one ended without telling if the firmware got it.
  // Either could still take effect after the hold: nothing guarantees the order of delivery.
  const pending = new Set();
  let lost = false;

  const sendHold = async () => {
    const send = async line => assertHeld((await sendGcode(line, { timeout: timeoutMs }))?.reply, motorIds.length);
    try {
      await withTimeout(
        applyForceModeState(send, { motorIds, modes: motorIds.map(() => 'position') }),
        timeoutMs, () => { throw new Error(`no reply within ${timeoutMs} ms`); },
      );
      return null;
    } catch (error) {
      return `could not confirm position mode (${error?.message || error})`;
    }
  };
  const settle = ms => pending.size ? withTimeout(Promise.all(pending), ms, () => {}) : undefined;

  const hold = async () => {
    await settle(inFlightWaitMs);
    // Checked before the hold: a command answered while the hold awaits its reply may have undone it.
    const hadPending = pending.size > 0;
    let problem = await sendHold();
    if (hadPending) {
      await settle(lateWaitMs);
      if (!pending.size) problem = await sendHold();
    }
    if (!problem && (pending.size || lost)) {
      problem = 'position mode was accepted, but an earlier command got no reply and may still take effect';
    }
    if (!problem) return true;
    console.error(`MOTORS MAY STILL BE PULLING: ${problem}. `
      + 'Use the emergency stop if the machine is not at rest.');
    return false;
  };

  return {
    // Runs one ordinary command. Once a stop has begun, nothing else may reach the motors.
    run(command) {
      if (stopping) throw new Error('Collection stopped; no further G-code is sent');
      const result = command();
      const settled = Promise.resolve(result).then(() => {}, error => {
        // A refused connection never delivered the command.
        if ((error?.cause?.code ?? error?.code) !== 'ECONNREFUSED') lost = true;
      }).finally(() => pending.delete(settled));
      pending.add(settled);
      return result;
    },
    // Resolves to whether the motors are known to hold. Repeated calls share one attempt.
    stop: () => stopping ??= hold(),
  };
}
