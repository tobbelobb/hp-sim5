import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import {
  KlipperMcuCommandPlayer,
  rebaseApiStepperBatch,
  serveKlipperMcuCommandPlayer,
} from '../../../integrations/klipper/klipperMcuCommandPlayer.js';
import {
  EXTRUDER_MM_PER_STEP_KLIPPER,
  STEP_ANGLE_RAD,
  mapStepperNameToAxis,
} from '../../../integrations/klipper/klipperFirmwareModel.js';

const encoder = new TextEncoder();
const stepper = (oid, pin) => `config_stepper oid=${oid} step_pin=gpiochip1/gpio${pin}`;

// Uploads through the production worker protocol, collecting the scheduled entries.
async function startUpload(name, stream) {
  let onMessage;
  const commands = [];
  const events = [];
  let scope;
  const done = new Promise((resolveDone, reject) => {
    scope = {
      addEventListener: (_, listener) => { onMessage = listener; },
      postMessage: (message) => {
        if (message.action === 'gcode') {
          commands.push(message.command);
          events.push(message);
        }
        if (message.action === 'idle') events.push(message);
        if (message.type === 'done') resolveDone();
        if (message.type === 'error') reject(new Error(message.message));
      },
    };
  });
  serveKlipperMcuCommandPlayer(scope);
  const send = (data) => onMessage({ data });
  await send({ type: 'set_asap_mode', enable: true });
  // The upload runs until its stream ends; tests drive it while it is open.
  void send({ type: 'filename_upload', filename: { name, stream: () => stream } });
  return { commands, events, done, send };
}

test('flushes both first step batches together while the upload is still open', async () => {
  let source;
  const stream = new ReadableStream({ start(controller) { source = controller; } });
  const { commands, done, send } = await startUpload('motion.txt', stream);
  const write = (...lines) => source.enqueue(encoder.encode(lines.join('\n') + '\n'));

  write(stepper(0, 0), stepper(1, 3), 'queue_step oid=0 interval=1000000 count=1 add=0');
  await new Promise(setImmediate);
  expect(commands).toHaveLength(0);

  await send({ type: 'pause' });
  write('queue_step oid=1 interval=1000000 count=1 add=0');
  await new Promise(setImmediate);
  expect(commands).toHaveLength(0);
  await send({ type: 'resume' });
  await new Promise(setImmediate);
  expect(commands).toHaveLength(10);
  for (const [i, move] of commands.entries()) {
    expect(move.A / STEP_ANGLE_RAD).toBeCloseTo((i + 1) / 10, 8);
    expect(move.B / STEP_ANGLE_RAD).toBeCloseTo((i + 1) / 10, 8);
  }

  source.close();
  await done;
  expect(commands).toHaveLength(10);
});

test.each([false, true])('preserves quiet-axis and extrusion timing (stationary stepper: %s)', async (stationary) => {
  const lines = [
    stepper(0, 0), stepper(1, 3), stepper(3, 24),
    ...(stationary ? [stepper(2, 6)] : []),
    'queue_step oid=0 interval=100000 count=8 add=0',
    'queue_step oid=1 interval=300000 count=1 add=0',
    'set_next_step_dir oid=1 dir=0',
    'queue_step oid=1 interval=600000 count=1 add=0',
    'queue_step oid=3 interval=450000 count=2 add=50000',
    'set_next_step_dir oid=3 dir=0',
    'queue_step oid=3 interval=160000 count=1 add=0',
  ];
  const stream = new Blob([lines.join('\n')]).stream();
  const { commands, events, done } = await startUpload('motion.txt', stream);
  await done;

  if (stationary) expect(commands.every((move) => move.C === 0)).toBe(true);
  expect(commands[2].B / STEP_ANGLE_RAD).toBeCloseTo(1, 8);
  expect(commands[3].B / STEP_ANGLE_RAD).toBeCloseTo(5 / 6, 8);
  expect(commands.at(-1).B / STEP_ANGLE_RAD).toBeCloseTo(0, 8);
  expect(commands.at(-1).A / STEP_ANGLE_RAD).toBeCloseTo(8, 8);
  // A moves in each of the first eight buckets, then B ends in bucket 8.
  // E fires in buckets 4, 9 and 11. The empty bucket 10 emits an explicit idle step instead of a Move.
  expect(commands).toHaveLength(11);
  expect(commands.map((move) => (move.E || 0) / EXTRUDER_MM_PER_STEP_KLIPPER))
    .toEqual([0, 0, 0, 0, 1, 0, 0, 0, 0, 1, -1]);
  expect(events.map((event) => (event.action === 'idle' ? ['idle', event.steps] : ['gcode', event.command.type])))
    .toEqual([
      ...Array.from({ length: 10 }, () => ['gcode', 'Move']),
      ['idle', 1],
      ['gcode', 'Move'],
    ]);
});

test.each(['txt', 'serial'])('accounts for all signed steps in draw_squares.%s', async (extension) => {
  const name = `draw_squares.${extension}`;
  const bytes = readFileSync(resolve(__dirname, '../../../public/mcu_commands/slideprinter', name));
  const { commands, done } = await startUpload(name, new Blob([bytes]).stream());
  await done;

  const final = commands.at(-1);
  for (const axis of ['A', 'B', 'C']) {
    expect(final[axis] / STEP_ANGLE_RAD).toBeCloseTo(-5, 8);
  }
  const extrusion = commands.reduce((sum, move) => sum + (move.E || 0), 0);
  expect(extrusion / EXTRUDER_MM_PER_STEP_KLIPPER).toBeCloseTo(38209, 6);
});

test('emits co-timed set_position and queue_step as one ordered Frame preserving bucket count', async () => {
  const lines = [
    stepper(0, 0),
    stepper(3, 24),
    'set_position oid=0 pos=100',
    'queue_step oid=0 interval=20000 count=2 add=0',
    // E fires at tick 450,000 (bucket 4), leaving buckets 1..3 idle (3 steps).
    'queue_step oid=3 interval=450000 count=1 add=0',
  ];
  const { events, done } = await startUpload('cotimed.txt', new Blob([lines.join('\n')]).stream());
  await done;

  expect(events).toHaveLength(3);
  expect(events[0].command.type).toBe('Frame');
  expect(events[0].command.commands.map((cmd) => cmd.type)).toEqual(['Add to reference', 'Move']);
  expect(events[0].command.commands[0].A / STEP_ANGLE_RAD).toBeCloseTo(100, 8);
  expect(events[0].command.commands[1].A / STEP_ANGLE_RAD).toBeCloseTo(102, 8);
  expect(events[1]).toEqual({ action: 'idle', steps: 3 });
  expect(events[2].command.type).toBe('Move');
  expect(events[2].command.E / EXTRUDER_MM_PER_STEP_KLIPPER).toBeCloseTo(1, 8);
});

test('a Klipper API session and its MCU log produce identical per-step inputs', async () => {
  const lines = [
    stepper(0, 0), stepper(1, 3), stepper(3, 24),
    'queue_step oid=0 interval=100000 count=8 add=0',
    'queue_step oid=1 interval=300000 count=1 add=0',
    'set_next_step_dir oid=1 dir=0',
    'queue_step oid=1 interval=600000 count=1 add=0',
    'queue_step oid=3 interval=450000 count=2 add=50000',
    'set_next_step_dir oid=3 dir=0',
    'queue_step oid=3 interval=160000 count=1 add=0',
  ];
  const { events, done } = await startUpload('parity.txt', new Blob([lines.join('\n')]).stream());
  await done;
  const fromLog = events.map((event) => (event.action === 'idle' ? { type: 'Idle', steps: event.steps } : event.command));

  const player = new KlipperMcuCommandPlayer();
  const fromApi = player.playApiSession({
    stepperBatches: [
      { name: 'stepper_a', first_clock: 0, start_mcu_position: 0, data: [[100000, 8, 0]] },
      { name: 'stepper_b', first_clock: 0, start_mcu_position: 0, data: [[300000, 1, 0], [600000, -1, 0]] },
      { name: 'extruder', first_clock: 0, start_mcu_position: 0, data: [[450000, 2, 50000], [160000, -1, 0]] },
    ],
  });

  expect(fromApi).toEqual(fromLog);
});

test('rebaseApiStepperBatch aligns inter-stepper start times and maps winch stepper names', () => {
  expect(mapStepperNameToAxis('stepper_a')).toBe('A');
  expect(mapStepperNameToAxis('stepper_e')).toBe('I');
  expect(mapStepperNameToAxis('extruder')).toBe('E');

  const rebased = rebaseApiStepperBatch(
    { name: 'stepper_b', first_time: 1.005, data: [[60000, 2, 0]] },
    { sessionStartTime: 1.0, clockHz: 50_000_000, previousLastStepTick: null },
  );
  expect(rebased.first_clock).toBe(0);
  expect(rebased.data).toEqual([[250000, 1, 0], [60000, 1, 0]]);
  expect(rebased.timeline_last_tick).toBe(310000);
});
