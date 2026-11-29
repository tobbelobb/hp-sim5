import assert from 'node:assert/strict';
import fs from 'node:fs';
import { Readable } from 'node:stream';
import { parseRrfMotorAxisMapFromConfigText } from '../../integrations/rrf/rrfFirmwareModel.js';
import { FileFormat } from '../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount } from '../../integrations/shared/scheduledCommands.js';

// Schedule the real bundled logo at the firmware's 2 ms cadence. Keep only
// the prefix needed to expose both the immediate and the later missed steps.
export const commands = await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(
  new URL('../../public/RRF_CAN_commands/Hangprinter_logo6_hp4_w_line_layers.can', import.meta.url))), FileFormat.RRF_CAN_BINARY, {
  dt: .002,
  driverToAxis: parseRrfMotorAxisMapFromConfigText(fs.readFileSync(
    new URL('../../RRF/run/vsd/sys/config_hp4_w_line_layers.g', import.meta.url), 'utf8')),
  maxSteps: 10000,
});
assert.equal(scheduledStepCount(commands), 10000);
