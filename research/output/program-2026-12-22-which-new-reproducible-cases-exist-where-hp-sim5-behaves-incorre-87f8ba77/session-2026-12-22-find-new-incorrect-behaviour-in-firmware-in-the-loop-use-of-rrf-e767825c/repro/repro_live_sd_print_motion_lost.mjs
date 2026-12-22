// Live M32/M24 SD print: RRF runs the whole job, the simulator gets none of the motion made between two HTTP commands.
// Oracle: RRF's M114 after the job, and the same moves sent as a macro (M98), which is captured completely.
import { live, nozzleAfter, check, finish } from './_live.mjs';

const start = ['M83', 'G92 X0 Y0 Z0', 'G1 Z50 F6000'];
const job = 'G1 X100 F3000 E5\nG1 X50 Y50 E5\n';
const files = { 'gcodes/job.g': job, 'sys/job.g': job };
const cases = {
  'control, M98 macro': 'M98 P"job.g"',
  'M32 SD print, next command 3 s later': 'M32 "job.g"',
};
for (const [name, run] of Object.entries(cases)) {
  const { commands, replies } = await live([...start, run, 'M114'], { files, waitMs: { [run]: 3000 } });
  const reply = replies.at(-1);
  const at = (axis) => Number(new RegExp(`${axis}:(-?[\\d.]+)`).exec(reply)[1]);
  console.log(`\n${name}: RRF M114 X${at('X')} Y${at('Y')}`);
  const { nozzle } = nozzleAfter(commands);
  check('  nozzle X', nozzle[0], at('X'), 1, 'mm');
  check('  nozzle Y', nozzle[1], at('Y'), 1, 'mm');
  check('  filament fed', commands.reduce((sum, c) => sum + (c.E ?? 0), 0), 10, 0.05, 'mm');
}
finish();
