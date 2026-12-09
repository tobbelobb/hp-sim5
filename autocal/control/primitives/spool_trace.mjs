import { randomUUID } from 'node:crypto';
import { parseEncoderReply } from './encoder_utils.mjs';

// Encoder motion below this since the last row is noise, not winding. Dropping it moves the
// replayed storage by under 0.0001 mm on the archived HP5r runs (0.05 deg is 0.013 mm of line).
const MOTION_TOLERANCE_DEG = 0.05;

// RRF (MIN_TORQUE_N) and Klipper (MIN_FORCE_MODE_THRESHOLD_N) select position mode below this |T|.
export const MIN_FORCE_MODE_N = 0.001;

// Firmware outcome of each driver in an M569.4 reply. Both firmwares answer "<torque> Nm" or
// "pos_mode" per driver, in P order; RRF stops at the first failing driver and reports an error.
// "rejected" drivers kept their previous setpoint. "unreported" means the reply does not say.
// Neither reply is driver feedback, so the drive's actual mode stays unobserved.
export function forceModeOutcomes(reply, count) {
  const text = typeof reply === 'string' ? reply.trim() : '';
  const error = /^error\b/i.test(text);
  const tokens = text.replace(/^(error|warning):\s*/i, '').replace(/^M569\.4:\s*/i, '')
    .split(',').map(token => token.trim()).filter(Boolean);
  const outcomes = [];
  let stopped = false;
  for (let i = 0; i < count; i += 1) {
    const token = stopped ? '' : tokens[i] ?? '';
    if (/^pos_mode$/i.test(token)) outcomes.push('position');
    else if (/^-?\d+(\.\d+)?(e[-+]?\d+)?\s*Nm$/i.test(token)) outcomes.push('torque');
    else {
      stopped = true;
      outcomes.push(error ? 'rejected' : 'unreported');
    }
  }
  return outcomes;
}

// Every encoder read that moved an axis or saw a new force request, so autocal can replay each
// drum's winding history (autocal/flex.py SpoolStack). Columns hold one array per axis.
// `requested_forces_n` is the last M569.4 T as written. `command_outcomes` is the firmware's reply
// to it (see forceModeOutcomes). `forces_n` is the direction-force command in effect: the firmware
// applies |T| and selects position mode (null) below MIN_FORCE_MODE_N; a rejected request leaves
// the previous value. `setpoint_outcomes` is the reply to the request that set that value, so a
// rejection changes `command_outcomes` but not `setpoint_outcomes`. `clock` names the clock of
// `time_ms`. These are commands, never measured tensions (physics/force_observation.md).
// `session_id` names this process's clock and encoder history; `read` numbers every encoder read
// of the session, stored or not, and data points record `read_count` at measurement as their
// place in the history.
export function createSpoolTrace(motorIds, { clock = 'collector.Date.now' } = {}) {
  const ids = motorIds.map(Number);
  const forces = ids.map(() => null);
  const requested = ids.map(() => null);
  const outcomes = ids.map(() => null);
  const setpoints = ids.map(() => null);
  const trace = {
    session_id: randomUUID(),
    clock,
    encoder_rezeroed: false,
    read_count: 0,
    read: [],
    time_ms: [],
    angles_deg: ids.map(() => []),
    forces_n: ids.map(() => []),
    requested_forces_n: ids.map(() => []),
    command_outcomes: ids.map(() => []),
    setpoint_outcomes: ids.map(() => []),
  };
  const angles = ids.map(() => null);
  let last = null;
  const axes = line => (line.match(/\sP([-\d.:]+)/)?.[1] ?? '').split(':').map(id => ids.indexOf(Number(id)));
  const record = (line, reply, timeMs) => {
    const words = line?.trim?.().split(/\s+/) ?? [];
    if (words[0] === 'M569.4') {
      const values = (line.match(/\sT([-\d.:eE+]+)/)?.[1] ?? '').split(':').map(Number);
      const targets = axes(line);
      const replies = forceModeOutcomes(reply, targets.length);
      targets.forEach((axis, i) => {
        const force = values.length === 1 ? values[0] : values[i];
        if (axis < 0 || !Number.isFinite(force)) return;
        requested[axis] = force;
        outcomes[axis] = replies[i];
        if (replies[i] === 'rejected') return;
        setpoints[axis] = replies[i];
        const position = replies[i] === 'position' || (replies[i] === 'unreported' && Math.abs(force) < MIN_FORCE_MODE_N);
        forces[axis] = position ? null : Math.round(Math.abs(force) * 1000) / 1000;
      });
    } else if (words[0] === 'M569.3' && words.includes('S')) {
      // A new encoder reference breaks the history autocal replays.
      if (trace.read.length) trace.encoder_rezeroed = true;
    } else if (words[0] === 'M569.3') {
      const read = parseEncoderReply(reply);
      const readAxes = axes(line);
      if (read.length !== readAxes.length || readAxes.includes(-1)) return;
      trace.read_count += 1;
      readAxes.forEach((axis, i) => { angles[axis] = read[i]; });
      const moved = !last || angles.some((angle, axis) => (
        (angle === null) !== (last.angles[axis] === null) || Math.abs(angle - last.angles[axis]) > MOTION_TOLERANCE_DEG));
      const same = (now, before) => now.every((value, axis) => value === before[axis]);
      if (!moved && same(forces, last.forces) && same(requested, last.requested) && same(outcomes, last.outcomes)
        && same(setpoints, last.setpoints)) return;
      last = { angles: [...angles], forces: [...forces], requested: [...requested], outcomes: [...outcomes],
        setpoints: [...setpoints] };
      trace.read.push(trace.read_count - 1);
      trace.time_ms.push(timeMs);
      angles.forEach((angle, axis) => trace.angles_deg[axis].push(angle));
      forces.forEach((force, axis) => trace.forces_n[axis].push(force));
      requested.forEach((force, axis) => trace.requested_forces_n[axis].push(force));
      outcomes.forEach((outcome, axis) => trace.command_outcomes[axis].push(outcome));
      setpoints.forEach((outcome, axis) => trace.setpoint_outcomes[axis].push(outcome));
    }
  };
  return { trace, record };
}
