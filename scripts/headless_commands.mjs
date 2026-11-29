// Use the browser's production firmware players to schedule native commands.
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { detectFileFormat, isRrfFormat, isKlipperFormat } from '../integrations/shared/fileFormatUtils.js';
import { parseRrfMotorAxisMapFromConfigText } from '../integrations/rrf/rrfFirmwareModel.js';

const [input, output, dt = '0.002', config] = process.argv.slice(2);
if (!input || !output || !Number.isFinite(Number(dt)) || Number(dt) <= 0) {
  throw new Error('Usage: node scripts/headless_commands.mjs INPUT OUTPUT.json [DT] [RRF_CONFIG]');
}
// Consume the worker's own message protocol, as the browser's workerController does.
const commands = [];
globalThis.self = { addEventListener() {} };
globalThis.postMessage = (message) => {
  if (message.type === 'error') throw new Error(message.message);
  if (message.action === 'gcode') commands.push(message.command);
  else if (message.action === 'idle') commands.push({ type: 'Idle', steps: message.steps });
};
const format = detectFileFormat(input);
let player;
if (isRrfFormat(format)) {
  const { RrfCanPlayer } = await import('../integrations/rrf/rrfCanPlayer.js');
  player = new RrfCanPlayer();
  if (config) player.setDriverToAxis(parseRrfMotorAxisMapFromConfigText(fs.readFileSync(config, 'utf8')));
} else if (isKlipperFormat(format)) {
  const { KlipperMcuCommandPlayer } = await import('../integrations/klipper/klipperMcuCommandPlayer.js');
  player = new KlipperMcuCommandPlayer();
} else {
  throw new Error(`Unsupported command format: ${input}`);
}
player.setDt(Number(dt));
player.setAsapMode(true);
await player.run(Readable.toWeb(fs.createReadStream(input)), format);
fs.writeFileSync(output, JSON.stringify(commands) + '\n');
const steps = commands.reduce((sum, command) => sum + (command.type === 'Idle' ? command.steps : 1), 0);
console.log(`${commands.length} commands, ${steps} steps (${steps * Number(dt)} s): ${output}`);
