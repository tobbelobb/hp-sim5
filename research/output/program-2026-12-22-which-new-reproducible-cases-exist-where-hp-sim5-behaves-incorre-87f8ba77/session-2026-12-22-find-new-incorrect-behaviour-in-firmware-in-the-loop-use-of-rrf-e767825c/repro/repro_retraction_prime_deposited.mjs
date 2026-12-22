// Slicer retraction: RemoteSpoolSystem drops the retract but deposits the prime, so every retract/prime pair adds plastic.
// Oracle: conservation of filament. Plastic past the nozzle is the running maximum of net E, not the sum of positive E.
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { RrfCanPlayer } from '../../../../../integrations/rrf/rrfCanPlayer.js';
import { FileFormat } from '../../../../../integrations/shared/fileFormatUtils.js';
import { live, nozzleAfter, check, finish } from './_live.mjs';

function netFed(deltas) {
  let e = 0; let peak = 0;
  for (const d of deltas) { e += d; peak = Math.max(peak, e); }
  return peak;
}
for (const [pairs, retract] of [[0, 2], [5, 2], [10, 2], [10, 4]]) {
  const lines = ['M83', 'G92 X0 Y0 Z0', 'G1 X20 F6000 E4'];
  for (let i = 0; i < pairs; i += 1) lines.push(`G1 E-${retract} F2400`, `G1 X${20 * (i % 2)} F6000`, `G1 E${retract} F2400`);
  const { commands } = await live(lines);
  const deposited = nozzleAfter(commands).extrusions.reduce((sum, x) => sum + x.length, 0);
  check(`${pairs} retractions of ${retract} mm, deposited filament`, deposited, netFed(commands.map((c) => c.E ?? 0)), 0.05, 'mm');
}
// The bundled Benchy, as played by the Print menu.
const deltas = [];
const player = new RrfCanPlayer({ sink: { idle() {}, command: (c) => { for (const s of c.commands ?? [c]) if (s.E) deltas.push(s.E); } } });
player.pacer.setAsapMode(true);
await player.run(Readable.toWeb(fs.createReadStream('public/RRF_CAN_commands/3DBenchy_364x188x291_mm_hp4_no_buildup.can')), FileFormat.RRF_CAN_BINARY);
const positive = deltas.reduce((sum, d) => sum + Math.max(0, d), 0);
check('bundled HP4 Benchy, positive E that RemoteSpoolSystem deposits', positive, netFed(deltas), 100, 'mm');
finish();
