// Finish a print, pause, open its replay, then press and drag on the machine shown in the replay.
import { openPrint, byId, report } from './harness.mjs';
async function replay(drag) {
  const p = await openPrint({ seconds: 2 });
  while (p.remote.getQueueLength() > 0) p.play(0.01);
  p.world.getResource('printReview').finish();
  p.controls.pause(); // so Exit replay must return to a paused machine
  byId('replayTime').value = '10';
  byId('replayTime').fire('input');
  const before = { time: p.time(), tip: p.extruder.tipPos.clone() };
  if (drag) { p.press(); p.move(150); }
  await new Promise((resolve) => setTimeout(resolve, 150)); // the paused loop polls every 100 ms
  p.play(1);
  if (drag) p.release(150);
  const during = { time: p.time(), tip: p.extruder.tipPos.clone(), open: Boolean(p.renderer.replayWorld) };
  byId('replayLive').click();
  const paused = +p.paused();
  p.controls.pause();
  return { ran: during.time - before.time, moved: during.tip.distanceTo(before.tip) * 1000, open: +during.open, paused };
}
const control = await replay(false), dragged = await replay(true);
report([
  ['control, no press: live simulated time during replay (s)', control.ran, 0, 0],
  ['control, no press: paused after Exit replay', control.paused, 1, 0],
  ['drag in replay: replay still on screen', dragged.open, 1, 0],
  ['drag in replay: live simulated time during replay (s)', dragged.ran, 0, 0],
  ['drag in replay: live nozzle displacement (mm)', dragged.moved, 0, 0.001],
  ['drag in replay: paused after Exit replay', dragged.paused, 1, 0],
]);
