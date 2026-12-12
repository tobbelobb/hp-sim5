// Use the browser's production firmware players to schedule native commands.
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { detectFileFormat } from '../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount } from '../integrations/shared/scheduledCommands.js';
import {
  parseRrfDriverDirectionsFromConfigText,
  parseRrfMotorAxisMapFromConfigText,
} from '../integrations/rrf/rrfFirmwareModel.js';

const [input, output, dt = '0.002', config] = process.argv.slice(2);
if (!input || !output || !Number.isFinite(Number(dt)) || Number(dt) <= 0) {
  throw new Error('Usage: node scripts/headless_commands.mjs INPUT OUTPUT.json [DT] [RRF_CONFIG]');
}
const configText = config ? fs.readFileSync(config, 'utf8') : null;
const commands = await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(input)), detectFileFormat(input), {
  dt: Number(dt),
  driverToAxis: configText ? parseRrfMotorAxisMapFromConfigText(configText) : null,
  driverDirections: configText ? parseRrfDriverDirectionsFromConfigText(configText) : null,
});
fs.writeFileSync(output, JSON.stringify(commands) + '\n');
const steps = scheduledStepCount(commands);
console.log(`${commands.length} commands, ${steps} steps (${steps * Number(dt)} s): ${output}`);
