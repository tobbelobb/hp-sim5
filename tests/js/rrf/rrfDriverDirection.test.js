import fs from 'node:fs';
import {
  STEP_ANGLE_RAD,
  parseRrfDriverDirectionCommand,
  parseRrfDriverDirectionsFromConfigText,
} from '../../../integrations/rrf/rrfFirmwareModel.js';
import { RrfCanPlayer } from '../../../integrations/rrf/rrfCanPlayer.js';
import { RrfHttpBridge } from '../../../integrations/rrf/rrfHttpBridge.js';
import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';

// M569 S0 reverses a driver. On real hardware the remote board applies it to the logical
// steps RRF sends over CAN, RRF negates the encoder reading of a reversed driver
// (ReadODrive3Encoder) and flips its torque requests (ComputeODrive3TorqueFromForce).
// The simulator stands in for the remote board and the encoder, so it must do the first
// two; the torque row already carries RRF's sign.

const flatten = (commands) => commands.flatMap((c) => (c?.type === 'Frame' ? flatten(c.commands) : [c]));
const finalAngles = (commands) => Object.assign({}, ...flatten(commands).filter((c) => c?.type === 'Move'));

test('direction settings are read from M569 S lines for CAN drivers only', () => {
  expect(parseRrfDriverDirectionCommand('M569 P43.0 S0 ; D backwards')).toEqual(new Map([[43, false]]));
  expect(parseRrfDriverDirectionCommand('M569 P44.1 S1')).toEqual(new Map([['44.1', true]]));
  expect(parseRrfDriverDirectionCommand('M569 P2 S0')).toBeNull(); // local driver
  expect(parseRrfDriverDirectionCommand('M569.3 P43.0 S')).toBeNull();
  expect(parseRrfDriverDirectionCommand('M569.4 P43.0 T0')).toBeNull();
  expect(parseRrfDriverDirectionCommand('M569 P43.0')).toBeNull();
  const catalogue = parseRrfDriverDirectionsFromConfigText(fs.readFileSync('RRF/run/vsd/sys/config_hp3.g', 'utf8'));
  expect([...catalogue.values()].every(Boolean)).toBe(true);
  expect(catalogue.get(43)).toBe(true);
  const reversed = parseRrfDriverDirectionsFromConfigText('M569 P43.0 S1\nM569 P43.0 S0\n');
  expect(reversed).toEqual(new Map([[43, false]]));
});

test('a capture played with a reversed driver turns that motor the other way; torque rows play unchanged', async () => {
  const csv = ['0,42,0,0,1000,0,100,0,0', '1,43,0,0,1000,0,-340,0,0', 'T,43.0,0.15'].join('\n');
  const play = async (driverDirections) => {
    const commands = [];
    const player = new RrfCanPlayer({ sink: { command: (c) => commands.push(c), idle() {} } });
    player.pacer.setAsapMode(true);
    player.setDriverDirections(driverDirections);
    await player.run(new Blob([csv]).stream(), FileFormat.RRF_CAN);
    return commands;
  };
  const forwards = await play(new Map([[42, true], [43, true]]));
  const reversed = await play(new Map([[42, true], [43, false]]));
  expect(finalAngles(forwards).D).toBeCloseTo(-340 * STEP_ANGLE_RAD, 12);
  expect(finalAngles(reversed).D).toBeCloseTo(340 * STEP_ANGLE_RAD, 12);
  expect(finalAngles(reversed).C).toBeCloseTo(100 * STEP_ANGLE_RAD, 12);
  const torque = (commands) => flatten(commands).find((c) => c.type === 'SetTorqueMode');
  expect(torque(forwards)).toMatchObject({ axis: 'D', torqueNm: 0.15 });
  expect(torque(reversed)).toMatchObject({ axis: 'D', torqueNm: 0.15 });
});

// A fake RRF host: its object model reports each CAN driver's direction, as the real one does.
function fakeRrf({ reversed }) {
  const directions = new Map([[40, true], [41, true], [42, true], [43, !reversed]]);
  const boards = [...directions.keys()];
  const requests = [];
  const fetchImpl = async (url, options = {}) => {
    requests.push(url);
    if (url.includes('/machine/model')) {
      const key = decodeURIComponent(/key=([^&]+)/.exec(url)[1]);
      const [, index, field] = /^boards\[(\d+)\]\.(\w+)$/.exec(key);
      const address = boards[Number(index) - 1];
      const result = address === undefined ? null
        : field === 'canAddress' ? address
          : Array.from({ length: 8 }, (_, i) => ({ config: { direction: i === 0 ? directions.get(address) : true } }));
      return { ok: true, text: async () => JSON.stringify({ key, result }) };
    }
    const { body } = options;
    if (/^M569 P43\.0 S([01])/.test(body)) {
      directions.set(43, body.includes('S1'));
      return { ok: true, text: async () => '' };
    }
    if (body.startsWith('G1')) return { ok: true, text: async () => 'ok\n---MOTION---\n1,43,0,0,1000,0,-340,0,0\n' };
    if (body.startsWith('M569.4')) {
      // RRF negates the torque of a forwards driver only.
      const torque = directions.get(43) ? -0.15 : 0.15;
      return { ok: true, text: async () => `${torque.toFixed(6)} Nm,\n---MOTION---\nT,43.0,${torque}\n` };
    }
    if (body.startsWith('M569.3')) return { ok: true, text: async () => 'Error: M569.3: Message not received' };
    return { ok: true, text: async () => 'ok' };
  };
  return { fetchImpl, requests };
}

test.each([[false], [true]])('live RRF with D reversed=%s: steps, encoder reply and torque agree', async (reversed) => {
  const commands = [];
  const { fetchImpl, requests } = fakeRrf({ reversed });
  const bridge = new RrfHttpBridge({
    fetchImpl,
    remoteSpoolSystem: { addCommand: (command) => commands.push(command) },
    // The simulated encoder reads the physical motor angle.
    encoderResolver: async () => ({ anglesDeg: [finalAngles(commands).D * 180 / Math.PI] }),
  });

  await bridge.sendGCode('G1 Z20');
  const physical = finalAngles(commands).D;
  expect(physical).toBeCloseTo((reversed ? 340 : -340) * STEP_ANGLE_RAD, 12);
  // The reply is the firmware's view: the logical motion, whatever the direction.
  const reply = (await bridge.sendGCode('M569.3 P43.0')).reply;
  expect(Number(reply.replace(/[[\], ]/g, ''))).toBeCloseTo(-340 * STEP_ANGLE_RAD * 180 / Math.PI, 2);
  // A pull acts on the motor the same physical way as the shortening move did.
  await bridge.sendGCode('M569.4 P43.0 T5');
  const torque = flatten(commands).find((c) => c.type === 'SetTorqueMode').torqueNm;
  expect(Math.sign(torque)).toBe(Math.sign(physical));
  // Directions are read once, not on every G-code.
  expect(requests.filter((url) => url.includes('/machine/model')).length).toBe(2 * 4 + 1);
});

test('an M569 S sent at runtime applies to later replies', async () => {
  const commands = [];
  const { fetchImpl } = fakeRrf({ reversed: false });
  const bridge = new RrfHttpBridge({ fetchImpl, remoteSpoolSystem: { addCommand: (c) => commands.push(c) } });
  await bridge.sendGCode('G1 Z20');
  expect(finalAngles(commands).D).toBeCloseTo(-340 * STEP_ANGLE_RAD, 12);
  await bridge.sendGCode('M569 P43.0 S0');
  await bridge.sendGCode('G1 Z40');
  expect(finalAngles(commands).D).toBeCloseTo(0, 12);
});
