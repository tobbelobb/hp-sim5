import { PlaybackPacer } from '../../../integrations/shared/playbackPacer.js';
import { serveFirmwarePlayer } from '../../../integrations/shared/firmwarePlayerWorker.js';
import { RrfCanPlayer } from '../../../integrations/rrf/rrfCanPlayer.js';
import { KlipperMcuCommandPlayer } from '../../../integrations/klipper/klipperMcuCommandPlayer.js';
import { MoveCommander } from '../../../hp-sim-3d/app/workers/moveCommander.js';

function recordingSink() {
  const out = [];
  return { out, command: (command) => out.push(command), idle: (steps) => out.push({ type: 'Idle', steps }) };
}

test('idle steps coalesce into bounded runs and always precede the next command', async () => {
  const sink = recordingSink();
  const pacer = new PlaybackPacer(sink);
  pacer.setAsapMode(true);
  for (let i = 0; i < 130; i += 1) {
    await pacer.beginStep();
    await pacer.endStep(null);
  }
  await pacer.beginStep();
  await pacer.endStep({ type: 'Move', A: 1 });
  expect(sink.out).toEqual([{ type: 'Idle', steps: 64 }, { type: 'Idle', steps: 64 }, { type: 'Idle', steps: 2 }, { type: 'Move', A: 1 }]);
});

test('a paused pacer holds the next step until resumed', async () => {
  const sink = recordingSink();
  const pacer = new PlaybackPacer(sink);
  pacer.setAsapMode(true);
  pacer.pause();
  const step = pacer.beginStep().then(() => pacer.endStep({ type: 'Move', A: 1 }));
  await new Promise((resolve) => setTimeout(resolve, 5));
  expect(pacer.waiting).toBe(true);
  expect(sink.out).toEqual([]);
  pacer.resume();
  await step;
  expect(sink.out).toEqual([{ type: 'Move', A: 1 }]);
});

test.each([
  ['RrfCanPlayer', RrfCanPlayer],
  ['KlipperMcuCommandPlayer', KlipperMcuCommandPlayer],
  ['MoveCommander', MoveCommander],
])('the worker protocol drives %s through the shared pacer', async (label, Player) => {
  const player = new Player({ sink: recordingSink() });
  expect(player.pacer).toBeInstanceOf(PlaybackPacer);
  let onMessage;
  serveFirmwarePlayer({ addEventListener: (_, listener) => { onMessage = listener; }, postMessage() {} }, player, { label, formatFor: () => null });
  const send = (data) => onMessage({ data });
  await send({ type: 'set_dt', dt: 0.004 });
  await send({ type: 'set_speed_scale', value: 4 });
  await send({ type: 'set_asap_mode', enable: true });
  await send({ type: 'set_fast_mode', enable: true });
  await send({ type: 'pause' });
  expect(player.pacer).toMatchObject({ dt: 0.004, speedScale: 4, asapMode: true, fastMode: true, isPaused: true });
  await send({ type: 'resume' });
  expect(player.pacer.isPaused).toBe(false);
});

// One fixture per file player, small enough to play in real time.
const FIXTURES = [
  ['RrfCanPlayer', () => new RrfCanPlayer({ sink: recordingSink() }), () => new Blob([[
    'T,40.0,0.05', '0,40,0,3000,0,0,10,0,0', '1,40,12000,3000,0,0,10,0,0', '2,41,60000,30000,0,0,40,0,0',
  ].join('\n')]).stream(), 'rrf-can'],
  ['KlipperMcuCommandPlayer', () => new KlipperMcuCommandPlayer({ sink: recordingSink() }), () => new Blob([[
    'config_stepper oid=0 step_pin=gpiochip1/gpio0', 'config_stepper oid=1 step_pin=gpiochip1/gpio3',
    'queue_step oid=0 interval=100000 count=40 add=0', 'queue_step oid=1 interval=900000 count=3 add=0',
  ].join('\n')]).stream(), 'mcu-text'],
  ['MoveCommander', () => {
    const commander = new MoveCommander({ sink: recordingSink() });
    commander.configure('M669 A100:0:0 B0:100:0 C0:0:100\nM666 R30:30:30');
    return commander;
  }, () => new Blob(['G1 X2 F600\nG1 Y1 F300\n']).stream(), 'gcode'],
];

function holds(entries) {
  const out = [];
  for (const entry of entries) {
    if (entry.type === 'Idle' && out.at(-1)?.type === 'Idle') out.at(-1).steps += entry.steps;
    else out.push(entry.type === 'Idle' ? { ...entry } : entry);
  }
  return out;
}

test.each(FIXTURES)('%s schedules the same steps however it is paced, paused or sped up', async (label, create, stream, format) => {
  const asap = create();
  asap.pacer.setAsapMode(true);
  await asap.run(stream(), format);

  const paced = create();
  paced.pacer.setSpeedScale(1000);
  const run = paced.run(stream(), format);
  paced.pacer.pause();
  await new Promise((resolve) => setTimeout(resolve, 5));
  paced.pacer.setFastMode(true);
  paced.pacer.resume();
  await new Promise((resolve) => setTimeout(resolve, 0));
  paced.pacer.setFastMode(false);
  paced.pacer.setSpeedScale(2000);
  await run;

  expect(asap.pacer.sink.out.length).toBeGreaterThan(5);
  expect(holds(paced.pacer.sink.out)).toEqual(holds(asap.pacer.sink.out));
});

test('a player worker refuses a second file while one still plays', async () => {
  const posted = [];
  let onMessage;
  const player = new RrfCanPlayer({ sink: recordingSink() });
  serveFirmwarePlayer({ addEventListener: (_, listener) => { onMessage = listener; }, postMessage: (message) => posted.push(message) },
    player, { label: 'RrfCanPlayer', formatFor: () => 'rrf-can' });
  let source;
  const first = onMessage({ data: { type: 'filename_upload', filename: { name: 'a.csv', stream: () => new ReadableStream({ start(c) { source = c; } }) } } });
  await onMessage({ data: { type: 'filename_upload', filename: { name: 'b.csv', stream: () => new Blob(['0,40,0,1500,0,0,1,0,0']).stream() } } });
  expect(posted).toEqual([{ type: 'error', message: 'RrfCanPlayer is still playing a file' }]);
  source.close();
  await first;
  expect(posted.at(-1)).toEqual({ type: 'done' });
});
