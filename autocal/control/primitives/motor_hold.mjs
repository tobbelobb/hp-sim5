import { applyForceModeState } from './uncalibrated_actions.mjs';

// The collector exits with this code when it could not confirm that the motors hold position.
export const MOTORS_NOT_HELD_EXIT_CODE = 4;
const IN_FLIGHT_WAIT_MS = 1000;
const HOLD_TIMEOUT_MS = 4000;

// Settles with `promise`, or runs `onTimeout` after `ms`.
function withTimeout(promise, ms, onTimeout) {
  let timer;
  const timeout = new Promise((resolve, reject) => {
    timer = setTimeout(() => { try { resolve(onTimeout()); } catch (error) { reject(error); } }, ms);
  });
  return Promise.race([promise, timeout]).finally(() => clearTimeout(timer));
}

// A collection leaves motors in torque mode between commands, so ending it early must put
// them back in position mode. `sendGcode` should reach the firmware even after the session's
// ordinary transport has failed.
export function createMotorHold(motorIds, sendGcode, {
  inFlightWaitMs = IN_FLIGHT_WAIT_MS, timeoutMs = HOLD_TIMEOUT_MS,
} = {}) {
  let held = null;
  let inFlight = Promise.resolve();

  const hold = async () => {
    // A torque command already on its way must not land after the hold.
    await withTimeout(inFlight, inFlightWaitMs, () => {});
    const send = async (line) => {
      const result = await sendGcode(line, { timeout: timeoutMs });
      if (/^\s*Error\b/i.test(result?.reply ?? '')) throw new Error(result.reply.trim());
    };
    try {
      await withTimeout(
        applyForceModeState(send, { motorIds, modes: motorIds.map(() => 'position') }),
        timeoutMs, () => { throw new Error(`no reply within ${timeoutMs} ms`); },
      );
      return true;
    } catch (error) {
      console.error(`MOTORS MAY STILL BE PULLING: could not switch them to position mode (${error?.message || error}). `
        + 'Use the emergency stop if the machine is not at rest.');
      return false;
    }
  };

  return {
    // Runs one ordinary command. Once a stop has begun, nothing else may reach the motors.
    run(command) {
      if (held) throw new Error('Collection stopped; no further G-code is sent');
      const result = command();
      inFlight = Promise.resolve(result).catch(() => {});
      return result;
    },
    // Resolves to whether the firmware accepted the hold. Repeated calls share one attempt.
    stop: () => held ??= hold(),
  };
}
