// A dwell sent as its own live command takes no simulated time, although the same lines in a macro (or file) do.
// Oracle: G4 P<ms> pauses the machine for that time (Duet G-code dictionary); macro playback of the same G-code agrees.
import { live, timeline, check, finish } from './_live.mjs';

for (const ms of [0, 1000, 5000]) {
  const lines = ['G1 X50 F6000', `G4 P${ms}`, 'G1 X0'];
  const start = ['G92 X0 Y0 Z0', 'G1 Z50 F6000'];
  const macro = timeline((await live([...start, 'M98 P"job.g"'], { files: { 'sys/job.g': lines.join('\n') } })).commands).duration;
  const typed = timeline((await live([...start, ...lines])).commands).duration;
  const noDwell = timeline((await live([...start, lines[0], lines[2]])).commands).duration;
  check(`G4 P${ms} in a macro, added time`, macro - noDwell, ms / 1000, 0.1, 's');
  check(`G4 P${ms} as a live command, added time`, typed - noDwell, ms / 1000, 0.1, 's');
}
finish();
