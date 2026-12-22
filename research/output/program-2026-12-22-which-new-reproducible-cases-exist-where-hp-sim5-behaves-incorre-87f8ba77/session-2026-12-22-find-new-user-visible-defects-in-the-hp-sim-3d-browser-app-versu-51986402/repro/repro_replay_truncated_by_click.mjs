// Keep Print Replay, print 4 s of Squares on HP4, press once on the machine at t = 1 s. The replay should span the job.
import { openPrint, byId, report } from './harness.mjs';
async function job(press) {
  const p = await openPrint({ seconds: 4 });
  p.play(1);
  if (press) { p.press(); p.play(0.05); p.release(); }
  while (p.remote.getQueueLength() > 0) p.play(0.01);
  const jobEnd = p.time();
  p.world.getResource('printReview').finish(); // what finishJob() calls when the last command has run
  byId('replayTime').fire('input');            // open the replay at its last sample
  return { jobEnd, replayEnd: Number(byId('replayClock').textContent.split(':')[1]),
    beads: p.renderer.replayWorld.visibleExtrusions, printed: p.extruder.extrusions.length };
}
const control = await job(false), pressed = await job(true);
report([
  ['control, no press: replay end time (s)', control.replayEnd, control.jobEnd, 0.041],
  ['control, no press: extrusion events at replay end', control.beads, control.printed, 0],
  ['one press at 1 s: replay end time (s)', pressed.replayEnd, pressed.jobEnd, 0.041],
  ['one press at 1 s: extrusion events at replay end', pressed.beads, pressed.printed, 0],
]);
