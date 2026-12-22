// A torque pulse inside a macro (M569.4 T, G4, M569.4 T0) reaches the simulator with zero length and before the move it follows.
// Oracle: G4 P<ms> holds the torque for that time (Duet G-code dictionary); the M400 before M569.4 makes it start after the move.
import { live, timeline, check, finish, DT } from './_live.mjs';

const pull = 'M569.4 P40.0 T0.05';
const macro = (ms) => `G91\nG1 H2 X10 F1200\nG1 H2 Y10 F1200\nM400\n${pull}\nG4 P${ms}\nM569.4 P40.0 T0\nG1 H2 X10 F1200\nG90\n`;
const moving = (events, axis) => events.filter(([, c], i, all) => {
  const before = all.slice(0, i).findLast(([, p]) => p.type === 'Move' && p[axis] !== undefined);
  return c.type === 'Move' && c[axis] !== undefined && before && Math.abs(c[axis] - before[1][axis]) > 1e-9;
}).map(([t]) => t);

for (const ms of [500, 1000, 2000]) {
  const { commands } = await live(['G92 X0 Y0 Z0', 'M98 P"pulse.g"'], { files: { 'sys/pulse.g': macro(ms) } });
  const { events } = timeline(commands);
  const on = events.find(([, c]) => c.type === 'SetTorqueMode')[0];
  const off = events.find(([, c]) => c.type === 'SetPositionMode')[0];
  const lastB = moving(events, 'B').at(-1);
  const nextA = moving(events, 'A').find((t) => t > lastB);
  console.log(`\nG4 P${ms}: torque on ${on.toFixed(3)} s, off ${off.toFixed(3)} s; B move ends ${lastB.toFixed(3)} s`);
  check('  control, gap between the moves around the pulse', nextA - lastB, ms / 1000, 0.1, 's');
  check('  torque pulse length', off - on, ms / 1000, 0.1, 's');
  check('  torque start after the preceding move', Math.min(0, on - lastB), 0, 2 * DT, 's');
}
finish();
