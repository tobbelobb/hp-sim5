import { parseEncoderReply } from './encoder_utils.mjs';

// Every encoder read with the motor forces in effect, so autocal can replay each drum's
// winding history (autocal/flex.py SpoolStack). A null force marks position mode.
export function createSpoolTrace(motorIds) {
  const ids = motorIds.map(Number);
  const forces = ids.map(() => null);
  const trace = { time_ms: [], angles_deg: [], forces_n: [] };
  const axes = line => (line.match(/\sP([-\d.:]+)/)?.[1] ?? '').split(':').map(id => ids.indexOf(Number(id)));
  const record = (line, reply, timeMs) => {
    const words = line?.trim?.().split(/\s+/) ?? [];
    if (words[0] === 'M569.4') {
      const values = (line.match(/\sT([-\d.:eE+]+)/)?.[1] ?? '').split(':').map(Number);
      axes(line).forEach((axis, i) => {
        const force = values.length === 1 ? values[0] : values[i];
        if (axis >= 0 && Number.isFinite(force)) forces[axis] = force > 0 ? force : null;
      });
    } else if (words[0] === 'M569.3' && !words.includes('S')) {
      const read = parseEncoderReply(reply);
      const readAxes = axes(line);
      if (read.length !== readAxes.length || readAxes.includes(-1)) return;
      const previous = trace.angles_deg.at(-1);
      const angles = previous ? [...previous] : ids.map(() => null);
      readAxes.forEach((axis, i) => { angles[axis] = read[i]; });
      // Only motion winds or unwinds rope.
      if (previous && angles.every((angle, axis) => angle === previous[axis])) return;
      trace.time_ms.push(timeMs);
      trace.angles_deg.push(angles);
      trace.forces_n.push([...forces]);
    }
  };
  return { trace, record };
}
