import { rrfMotorId } from './rrfFirmwareModel.js';

export function parseCanMotionRow(line) {
    const fields = line.split(',');
    if (fields.length < 7 || !/^\d+$/.test(fields[0])) {
        return [];
    }
    const [index, canAddress, whenToExecute, accelTicks, steadyTicks, decelTicks] =
        fields.slice(0, 6).map(Number);
    if (!Number.isInteger(canAddress) || canAddress < 0 || canAddress > 126
        || ![whenToExecute, accelTicks, steadyTicks, decelTicks].every(Number.isFinite)) {
        return [];
    }

    // The firmware writes perDrive[0..numDrivers) without compacting empty
    // slots. The final two columns are shared by all drivers in the message.
    // Older HTTP responses may omit the profile fields.
    const profileStart = Math.max(7, fields.length - 2);
    const values = fields.slice(6, profileStart);
    if (values.length > 8 || values.some(value => !value.trim() || !Number.isFinite(Number(value)))) {
        return [];
    }
    const acceleration = Number(fields[profileStart] ?? 0);
    const deceleration = Number(fields[profileStart + 1] ?? 0);
    return values.map((value, driver) => ({
        index,
        canAddress,
        driver,
        motorId: rrfMotorId(canAddress, driver),
        whenToExecute,
        accelTicks,
        steadyTicks,
        decelTicks,
        steps: Number(value),
        // CanCapture writes fixed-point decimals for extruder drives,
        // including when the amount happens to be a whole number.
        isExtruder: value.includes('.'),
        acceleration,
        deceleration,
    }));
}

// A direction row `D,<board>.<driver>,<1|0>,<when>` (see RRF/host/can/CanCapture.h): the
// M569 S direction a remote driver uses for the moves it starts at or after `when`, in the
// motion rows' firmware ticks. Returns null for other rows and throws for a malformed one,
// so a direction is never guessed.
export function parseRrfDirectionRow(line) {
    if (typeof line !== 'string' || !line.startsWith('D,')) {
        return null;
    }
    const [, driver, value, when, extra] = line.split(',');
    const match = /^(\d+)\.(\d+)$/.exec(driver ?? '');
    const whenTicks = Number(when);
    if (!match || (value !== '0' && value !== '1') || !Number.isFinite(whenTicks) || extra !== undefined) {
        throw new Error(`Malformed RRF direction row: ${line}`);
    }
    return {
        motorId: rrfMotorId(Number(match[1]), Number(match[2])),
        driver,
        forwards: value === '1',
        when: whenTicks,
    };
}
