// One ordinary live G-code line whose CAN capture exceeds the reply buffer is executed by RRF and lost by the simulator.
// Oracle: after `G1 X400` RRF's own M114 says X400, so the simulated nozzle must be there too.
import { live, nozzleAfter, check, finish } from './_live.mjs';

const start = ['M83', 'G92 X0 Y0 Z0', 'G1 Z50 F6000', 'G1 X-400'];
const cases = {
  'control, same path as two lines': ['G1 X0 F3000 E15', 'G1 X400 E15'],
  'one line': ['G1 X400 F3000 E30'],
};
for (const [name, moves] of Object.entries(cases)) {
  const { commands, replies } = await live([...start, ...moves, 'M114']);
  const m114 = Number(/X:(-?[\d.]+)/.exec(replies.at(-1))[1]);
  const deposited = commands.reduce((sum, c) => sum + (c.E ?? 0), 0);
  console.log(`\n${name}: replies to moves ${JSON.stringify(replies.slice(4, -1))}; RRF M114 X${m114}`);
  check('  nozzle X', nozzleAfter(commands).nozzle[0], m114, 2, 'mm');
  check('  filament fed', deposited, 30, 0.1, 'mm');
}
finish();
