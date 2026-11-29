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
