import fs from 'node:fs';
import {
  STEP_ANGLE_RAD,
  parseRrfDriverDirectionCommand,
  parseRrfDriverDirectionsFromConfigText,
} from '../../../integrations/rrf/rrfFirmwareModel.js';
import { RrfCanPlayer } from '../../../integrations/rrf/rrfCanPlayer.js';
import { parseRrfDirectionRow } from '../../../integrations/rrf/rrfCanCsv.js';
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

// The host firmware states each remote driver's direction with rows D,<driver>,<1|0>,<tick>:
// for all of them when a G-code starts and again when an M569 S changes one. A move uses
// the direction in force when it starts, as the remote board applies it then.
const newPlayer = () => {
  const commands = [];
  const player = new RrfCanPlayer({ sink: { command: (c) => commands.push(c), idle() {} } });
  player.pacer.setAsapMode(true);
  return { player, commands };
};
const SHORTEN_D = (index, when) => `${index},43,${when},0,1000,0,-340,0,0`;

test('direction rows are parsed strictly', () => {
  expect(parseRrfDirectionRow('D,43.0,0,162500')).toEqual({ motorId: 43, driver: '43.0', forwards: false, when: 162500 });
  expect(parseRrfDirectionRow('D,44.1,1,0')).toMatchObject({ motorId: '44.1', forwards: true });
  expect(parseRrfDirectionRow('0,43,0,0,1000,0,-340,0,0')).toBeNull();
  expect(parseRrfDirectionRow('T,43.0,0.1')).toBeNull();
  for (const bad of ['D,43,1,0', 'D,43.0,2,0', 'D,43.0,1', 'D,43.0,1,x', 'D,43.0,1,0,9']) {
    expect(() => parseRrfDirectionRow(bad)).toThrow('Malformed RRF direction row');
  }
});

// A recording and a live reply interpret the same rows the same way.
const playRecording = async (player, rows) => player.run(new Blob([rows.join('\n')]).stream(), FileFormat.RRF_CAN);
const playLive = async (player, rows) => player.playReply(rows);

describe.each([['live reply', playLive], ['recording', playRecording]])('%s', (_, play) => {
  test.each([
    // M400 before the M569: the first move ends before the change, the second starts after it.
    ['G1; M400; M569 S0; G1', ['D,43.0,1,0', SHORTEN_D(0, 0), 'D,43.0,0,162500', SHORTEN_D(1, 162500)], 0],
    // No M400: RRF runs the M569 before either move starts, so both turn the other way.
    ['G1; M569 S0; G1', ['D,43.0,1,0', 'D,43.0,0,0', SHORTEN_D(0, 0), SHORTEN_D(1, 162500)], 680],
    // A move sent ahead of an M569 but starting after it is reversed too, although its row comes first.
    ['row sent before the change', ['D,43.0,1,0', SHORTEN_D(0, 0), SHORTEN_D(1, 200000), 'D,43.0,0,100000'], 0],
    // Two queued moves, one change between their starts, and a change back after both started.
    ['change between queued moves', ['D,43.0,1,0', SHORTEN_D(0, 0), SHORTEN_D(1, 200000), SHORTEN_D(2, 400000),
      'D,43.0,0,300000', 'D,43.0,1,500000'], -340],
  ])('each direction change applies to the moves that start after it: %s', async (_, rows, steps) => {
    const { player, commands } = newPlayer();
    await play(player, rows);
    expect(finalAngles(commands).D).toBeCloseTo(steps * STEP_ANGLE_RAD, 12);
  });

  test('direction rows out of time order are refused', async () => {
    const { player } = newPlayer();
    await expect(play(player, ['D,43.0,1,100', 'D,43.0,0,50', SHORTEN_D(0, 200)])).rejects.toThrow('changed direction at tick 50, before its previous change at tick 100');
  });
});

test('a recording without direction rows uses its declared directions, then RRF\'s default', async () => {
  const { player, commands } = newPlayer();
  player.setDriverDirections(new Map([[43, false]]));
  await playRecording(player, [SHORTEN_D(0, 0), '1,42,0,0,1000,0,100,0,0']);
  expect(finalAngles(commands)).toMatchObject({ D: expect.closeTo(340 * STEP_ANGLE_RAD, 12), C: expect.closeTo(100 * STEP_ANGLE_RAD, 12) });
});

test('a reply that does not state a moving driver\'s direction is refused, not guessed', async () => {
  const { player } = newPlayer();
  await expect(player.playReply([SHORTEN_D(0, 0)])).rejects.toThrow('reported no direction for RRF driver 43.0');
  const late = newPlayer();
  await expect(late.player.playReply([SHORTEN_D(0, 0), 'D,43.0,1,10'])).rejects.toThrow('reported no direction');
  // Directions declared for recordings do not stand in for the firmware's.
  const declared = newPlayer();
  declared.player.setDriverDirections(new Map([[43, true]]));
  await expect(declared.player.playReply([SHORTEN_D(0, 0)])).rejects.toThrow('reported no direction');
});

test('each reply states its own directions: an earlier reply\'s do not carry over', async () => {
  const { player, commands } = newPlayer();
  await player.playReply(['D,43.0,0,0', SHORTEN_D(0, 0)]);
  expect(finalAngles(commands).D).toBeCloseTo(340 * STEP_ANGLE_RAD, 12);
  await expect(player.playReply([SHORTEN_D(1, 200000)])).rejects.toThrow('reported no direction for RRF driver 43.0');
  expect(finalAngles(commands).D).toBeCloseTo(340 * STEP_ANGLE_RAD, 12);
  // After the firmware clock restarts, the new session's directions apply.
  await player.playReply(['D,43.0,1,0', SHORTEN_D(2, 10)]);
  expect(finalAngles(commands).D).toBeCloseTo(0, 12);
});

// A fake RRF host that states directions as the host build does (see RRF/host/can/CanCapture.h).
function fakeRrf({ reversed, statesDirections = true }) {
  const fake = { requests: [], statesDirections };
  const directions = new Map([[40, true], [41, true], [42, true], [43, !reversed]]);
  let now = 0;
  fake.fetchImpl = async (url, options = {}) => {
    fake.requests.push(url);
    const { body } = options;
    const rows = fake.statesDirections ? [...directions].map(([board, forwards]) => `D,${board}.0,${forwards ? 1 : 0},${now}`) : [];
    let reply = 'ok';
    const change = /^M569 P43\.0 S([01])/.exec(body);
    if (change) {
      directions.set(43, change[1] === '1');
      rows.push(`D,43.0,${change[1]},${now}`);
    } else if (body.startsWith('G1')) {
      rows.push(SHORTEN_D(0, now));
      now += 200000;
    } else if (body.startsWith('M569.4')) {
      // RRF negates the torque of a forwards driver only.
      const torque = directions.get(43) ? -0.15 : 0.15;
      reply = `${torque.toFixed(6)} Nm,`;
      rows.push(`T,43.0,${torque}`);
    } else if (body.startsWith('M569.3')) {
      reply = 'Error: M569.3: Message not received';
    }
    return { ok: true, text: async () => (rows.length > 0 ? `${reply}\n---MOTION---\n${rows.join('\n')}\n` : reply) };
  };
  return fake;
}

const liveBridge = (fake) => {
  const commands = [];
  const bridge = new RrfHttpBridge({
    fetchImpl: fake.fetchImpl,
    remoteSpoolSystem: { addCommand: (command) => commands.push(command) },
    // The simulated encoder reads the physical motor angle.
    encoderResolver: async () => ({ anglesDeg: [(finalAngles(commands).D ?? 0) * 180 / Math.PI] }),
  });
  return { bridge, commands };
};
const encoderDeg = (reply) => Number(reply.replace(/[[\], ]/g, ''));

test.each([[false], [true]])('live RRF with D reversed=%s: steps, encoder reply and torque agree', async (reversed) => {
  const fake = fakeRrf({ reversed });
  const { bridge, commands } = liveBridge(fake);

  await bridge.sendGCode('G1 Z20');
  const physical = finalAngles(commands).D;
  expect(physical).toBeCloseTo((reversed ? 340 : -340) * STEP_ANGLE_RAD, 12);
  // The reply is the firmware's view: the logical motion, whatever the direction.
  const reply = (await bridge.sendGCode('M569.3 P43.0')).reply;
  expect(encoderDeg(reply)).toBeCloseTo(-340 * STEP_ANGLE_RAD * 180 / Math.PI, 2);
  // A pull acts on the motor the same physical way as the shortening move did.
  await bridge.sendGCode('M569.4 P43.0 T5');
  const torque = flatten(commands).find((c) => c.type === 'SetTorqueMode').torqueNm;
  expect(Math.sign(torque)).toBe(Math.sign(physical));
  // Directions come only from the firmware's replies; nothing else is asked.
  expect(fake.requests.every((url) => url.endsWith('/machine/code'))).toBe(true);
});

test('an M569 S sent at runtime applies to later moves and encoder readings', async () => {
  const { bridge, commands } = liveBridge(fakeRrf({ reversed: false }));
  await bridge.sendGCode('G1 Z20');
  expect(finalAngles(commands).D).toBeCloseTo(-340 * STEP_ANGLE_RAD, 12);
  await bridge.sendGCode('M569 P43.0 S0');
  await bridge.sendGCode('G1 Z40');
  expect(finalAngles(commands).D).toBeCloseTo(0, 12);
  await bridge.sendGCode('G1 Z60');
  // The motor turned back past zero; RRF negates a reversed driver's reading.
  expect(encoderDeg((await bridge.sendGCode('M569.3 P43.0')).reply)).toBeCloseTo(-340 * STEP_ANGLE_RAD * 180 / Math.PI, 2);
});

test('without a direction from the firmware, motion and encoder queries fail instead of assuming one', async () => {
  const { bridge, commands } = liveBridge(fakeRrf({ reversed: true, statesDirections: false }));
  await expect(bridge.sendGCode('G1 Z20')).rejects.toThrow('reported no direction for RRF driver 43.0');
  expect(finalAngles(commands).D).toBeUndefined();
  expect((await bridge.sendGCode('M569.3 P43.0')).reply).toBe('Error: M569.3: the firmware did not report the direction of driver 43.0');
});

test('a reply without directions fails even after one that stated them', async () => {
  const fake = fakeRrf({ reversed: true });
  const { bridge, commands } = liveBridge(fake);
  await bridge.sendGCode('G1 Z20');
  expect(finalAngles(commands).D).toBeCloseTo(340 * STEP_ANGLE_RAD, 12);
  fake.statesDirections = false;
  await expect(bridge.sendGCode('G1 Z40')).rejects.toThrow('reported no direction for RRF driver 43.0');
  expect(finalAngles(commands).D).toBeCloseTo(340 * STEP_ANGLE_RAD, 12);
  expect((await bridge.sendGCode('M569.3 P43.0')).reply).toBe('Error: M569.3: the firmware did not report the direction of driver 43.0');
});
