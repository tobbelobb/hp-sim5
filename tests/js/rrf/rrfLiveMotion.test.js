// RRF motion streamed live through HTTP replies and the same motion played from a
// capture go through one decoder, so they give the same per-step inputs.
import { RrfHttpBridge } from '../../../integrations/rrf/rrfHttpBridge.js';
import { MOTOR_AXIS_MAP, STEP_ANGLE_RAD } from '../../../integrations/rrf/rrfFirmwareModel.js';
import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../../integrations/shared/scheduleFirmwareRecording.js';

// Two replies: a torque row and two moves with a 6-step gap; then, after the host
// waited a second of firmware time, a move, a position-mode row and a co-timed move.
const REPLIES = [
  ['T,40.0,0.05', '0,40,0,3000,0,0,10,0,0', '1,40,12000,3000,0,0,10,0,0'],
  ['2,40,800000,3000,0,0,10,0,0', 'T,40.0,0.0', '3,41,803000,1500,0,0,5,0,0'],
];

// Adjacent Idle runs are one hold, however a producer batches them.
function holds(entries) {
  const out = [];
  for (const entry of entries) {
    const last = out.at(-1);
    if (entry.type === 'Idle' && last?.type === 'Idle') last.steps += entry.steps;
    else out.push(entry.type === 'Idle' ? { ...entry } : entry);
  }
  return out;
}

// A new world's decoder first declares the zero of every configured axis, in the step
// of its first output (or as the first step of a leading hold).
const ORIGIN = { type: 'Move', ...Object.fromEntries([...new Set(MOTOR_AXIS_MAP.values())].filter((axis) => axis !== 'E').map((axis) => [axis, 0])) };

function afterOrigin(entries) {
  const [first, ...rest] = entries;
  const commands = first.type === 'Frame' ? first.commands : [first];
  expect(commands[0]).toEqual(ORIGIN);
  const own = commands.slice(1);
  if (own.length === 0) {
    return rest[0]?.type === 'Idle' ? [{ ...rest[0], steps: rest[0].steps + 1 }, ...rest.slice(1)] : [{ type: 'Idle', steps: 1 }, ...rest];
  }
  return [own.length === 1 ? own[0] : { type: 'Frame', commands: own }, ...rest];
}

function liveBridge(replies) {
  const entries = [];
  const bridge = new RrfHttpBridge({
    remoteSpoolSystem: { addCommand: (command) => entries.push(command) },
    fetchImpl: async () => ({ ok: true, text: async () => `ok\n---MOTION---\n${replies.shift().join('\n')}\n` }),
  });
  return { bridge, entries };
}

test('motion streamed in replies plays as its capture does, without the time the host waited between replies', async () => {
  const file = holds(await scheduleFirmwareRecording(new Blob([REPLIES.flat().join('\n')]).stream(), FileFormat.RRF_CAN, { dt: 0.002 }));
  const { bridge, entries } = liveBridge(REPLIES.map((rows) => [...rows]));
  await bridge.sendGCode('G1 A1');
  const firstReply = holds(afterOrigin(entries)).length;
  await bridge.sendGCode('G1 A2');
  const live = holds(afterOrigin(entries));

  // The capture holds the targets while the host waited; live, the simulator steps freely then.
  expect(file[firstReply]).toEqual({ type: 'Idle', steps: expect.any(Number) });
  expect(file[firstReply].steps).toBeGreaterThan(500);
  expect(live).toEqual(file.filter((_, index) => index !== firstReply));
  // Within a reply: a gap holds, and a mode row applies in the step of its co-timed move.
  expect(live).toContainEqual({ type: 'Idle', steps: 6 });
  expect(live).toContainEqual({
    type: 'Frame',
    commands: [expect.objectContaining({ type: 'SetPositionMode', axis: 'A' }), expect.objectContaining({ type: 'Move' })],
  });
});

test('after a simulator reset, live motion counts motor angles from zero', async () => {
  const { bridge, entries } = liveBridge([REPLIES[0], ['5,40,900000,1500,0,0,4,0,0']]);
  await bridge.sendGCode('G1 A1');
  bridge.resetSimulationReference();
  entries.length = 0;
  await bridge.sendGCode('G1 A2');
  expect(afterOrigin(entries)).toEqual([{ type: 'Move', A: expect.closeTo(4 * STEP_ANGLE_RAD, 12) }]);
});

test('a reply to G-code sent before a simulator reset does not move the new world', async () => {
  const entries = [];
  let release;
  const replies = [
    () => new Promise((resolve) => { release = () => resolve(`ok\n---MOTION---\n0,40,0,150000,0,0,100,0,0\n`); }),
    async () => 'ok\n---MOTION---\n1,40,201000,1500,0,0,1,0,0\n',
  ];
  const bridge = new RrfHttpBridge({
    remoteSpoolSystem: { addCommand: (command) => entries.push(command) },
    fetchImpl: async () => ({ ok: true, text: replies.shift() }),
  });
  const delayed = bridge.sendGCode('G1 A100');
  await new Promise((resolve) => setTimeout(resolve, 0));
  bridge.resetSimulationReference();
  release();
  await delayed;
  expect(entries).toEqual([]);
  await bridge.sendGCode('G1 A1');
  expect(afterOrigin(entries)).toEqual([{ type: 'Move', A: expect.closeTo(STEP_ANGLE_RAD, 12) }]);
});

test('a reply that starts inside the bucket where the previous one ended loses no steps', async () => {
  // The first move ends halfway through bucket 1; the next reply starts at that tick.
  const { bridge, entries } = liveBridge([['0,40,0,2250,0,0,30,0,0'], ['1,40,2250,2250,0,0,30,0,0']]);
  await bridge.sendGCode('G1 A1');
  await bridge.sendGCode('G1 A2');
  expect(entries.at(-1).A).toBeCloseTo(60 * STEP_ANGLE_RAD, 12);
});

test('overlapping replies decode in order, and a reset stops a reply still decoding', async () => {
  const long = '0,40,0,900000,0,0,600,0,0';
  const run = async (overlap) => {
    const { bridge, entries } = liveBridge([[long], ['1,40,900000,1500,0,0,1,0,0']]);
    if (overlap) await Promise.all([bridge.sendGCode('G1 A600'), bridge.sendGCode('G1 A1')]);
    else { await bridge.sendGCode('G1 A600'); await bridge.sendGCode('G1 A1'); }
    return entries;
  };
  expect(await run(true)).toEqual(await run(false));

  const { bridge, entries } = liveBridge([[long], ['2,40,2001000,1500,0,0,1,0,0']]);
  const decoding = bridge.sendGCode('G1 A600');
  while (entries.length === 0) await new Promise((resolve) => setTimeout(resolve, 0));
  bridge.resetSimulationReference();
  const stopped = entries.length;
  await decoding;
  expect(entries.length).toBe(stopped);
  expect(stopped).toBeLessThan(600);
  await bridge.sendGCode('G1 A1');
  expect(afterOrigin(entries.slice(stopped))).toEqual([{ type: 'Move', A: expect.closeTo(STEP_ANGLE_RAD, 12) }]);
});

test('an unconfigured motor never takes a configured motor\'s axis, live or from a capture', async () => {
  const rows = ['0,55,0,1500,0,0,3,0,0', '1,40,0,1500,0,0,7,0,0'];
  const file = await scheduleFirmwareRecording(new Blob([rows.join('\n')]).stream(), FileFormat.RRF_CAN, { dt: 0.002 });
  const { bridge, entries } = liveBridge([rows]);
  await bridge.sendGCode('G1');
  expect(afterOrigin(entries)).toEqual(file);
  expect(file.at(-1).A).toBeCloseTo(7 * STEP_ANGLE_RAD, 12);
});

test('a session\'s first move after a reset reaches its full target, whichever axis moves first', async () => {
  const { bridge, entries } = liveBridge([REPLIES[0], ['5,41,900000,1500,0,0,4,0,0']]);
  await bridge.sendGCode('G1 A1');
  bridge.resetSimulationReference();
  entries.length = 0;
  await bridge.sendGCode('G1 B1');
  // The zero of every configured axis, then B's whole first bucket, in one step.
  expect(entries).toEqual([{ type: 'Frame', commands: [ORIGIN, { type: 'Move', B: expect.closeTo(4 * STEP_ANGLE_RAD, 12) }] }]);
});

test('overlapping G-code keeps each reply\'s output with the context it was sent with', async () => {
  const tagged = [];
  const replies = [['0,40,0,900000,0,0,600,0,0'], ['1,41,900000,1500,0,0,1,0,0']];
  const bridge = new RrfHttpBridge({
    remoteSpoolSystem: { addCommand: (command, context) => tagged.push(context.session) },
    fetchImpl: async () => ({ ok: true, text: async () => `ok\n---MOTION---\n${replies.shift().join('\n')}\n` }),
  });
  await Promise.all([
    bridge.sendGCode('G1 A600', { context: { session: 's:1' } }),
    bridge.sendGCode('G1 B1', { context: { session: 's:2' } }),
  ]);
  const last = tagged.lastIndexOf('s:1');
  expect(last).toBeGreaterThan(0);
  expect(tagged.slice(0, last + 1).every((session) => session === 's:1')).toBe(true);
  expect(tagged.slice(last + 1)).toEqual(['s:2']);
});
