import { randomUUID } from 'node:crypto';
import { parseEncoderReply } from './encoder_utils.mjs';

// Encoder motion below this since the last row is noise, not winding. Dropping it moves the
// replayed storage by under 0.0001 mm on the archived HP5r runs (0.05 deg is 0.013 mm of line).
const MOTION_TOLERANCE_DEG = 0.05;

// Every encoder read that moved an axis or saw new motor forces, so autocal can replay each
// drum's winding history (autocal/flex.py SpoolStack). Columns hold one array per axis; a null
// force marks position mode. `session_id` names this process's clock and encoder history;
// `read` numbers every encoder read of the session, stored or not, and data points record
// `read_count` at measurement as their place in the history.
export function createSpoolTrace(motorIds) {
  const ids = motorIds.map(Number);
  const forces = ids.map(() => null);
  const trace = {
    session_id: randomUUID(),
    encoder_rezeroed: false,
    read_count: 0,
    read: [],
    time_ms: [],
    angles_deg: ids.map(() => []),
    forces_n: ids.map(() => []),
  };
  const angles = ids.map(() => null);
  let last = null;
  const axes = line => (line.match(/\sP([-\d.:]+)/)?.[1] ?? '').split(':').map(id => ids.indexOf(Number(id)));
  const record = (line, reply, timeMs) => {
    const words = line?.trim?.().split(/\s+/) ?? [];
    if (words[0] === 'M569.4') {
      const values = (line.match(/\sT([-\d.:eE+]+)/)?.[1] ?? '').split(':').map(Number);
      axes(line).forEach((axis, i) => {
        const force = values.length === 1 ? values[0] : values[i];
        if (axis >= 0 && Number.isFinite(force)) forces[axis] = force > 0 ? Math.round(force * 1000) / 1000 : null;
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
      if (!moved && forces.every((force, axis) => force === last.forces[axis])) return;
      last = { angles: [...angles], forces: [...forces] };
      trace.read.push(trace.read_count - 1);
      trace.time_ms.push(timeMs);
      angles.forEach((angle, axis) => trace.angles_deg[axis].push(angle));
      forces.forEach((force, axis) => trace.forces_n[axis].push(force));
    }
  };
  return { trace, record };
}
