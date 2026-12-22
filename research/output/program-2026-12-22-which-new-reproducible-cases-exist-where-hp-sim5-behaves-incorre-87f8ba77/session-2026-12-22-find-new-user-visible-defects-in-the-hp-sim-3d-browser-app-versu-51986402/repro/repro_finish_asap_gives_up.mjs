// Finish ASAP must run until the job ends or the visitor cancels. Drives the real controller, runner and HP4 world.
import { app, byId, openPrint, report } from './harness.mjs';
const { createCommandJobController } = await app('hp-sim-3d/app/commandJobController.js');
const { createSimulationRuntime } = await app('hp-sim-3d/app/sceneController.js');
const wall = () => Number(process.hrtime.bigint()) / 1e6;
console.warn = () => {}; // the app reports the give-up only here

const p = await openPrint({ seconds: 90 });
const state = { gameControls: p.controls, currentTimeScale: 1, jobSequenceCounter: 0 };
const runtime = createSimulationRuntime({ world: p.world, state });
const dom = { finishAsapBtn: byId('finishAsapBtn'), pauseBtn: byId('pauseBtn'), asapProgress: byId('asapProgress'),
  asapDetail: byId('asapDetail'), asapStatusEl: byId('asapStatus') };
const jobs = createCommandJobController({ world: p.world, state, dom, machines: {}, runtime, workers: { applyTimeScale() {} } });
jobs.bindUi();
jobs.beginJob({ label: 'Squares' });
jobs.setPrintActive(true);
runtime.setTimeScale(2);
const t0 = wall();
let speed, at599;
// Wall time jumps to 599 s after 20 s of simulated time and to 601 s after 40 s, so the test need not wait ten minutes.
performance.now = () => {
  const elapsed = wall() - t0, sim = p.time();
  if (sim < 20) return elapsed;
  speed ??= sim / (elapsed / 1000);
  const drift = elapsed % 900; // keep the runner's 28 ms slices working
  if (sim < 40) return 599_000 + drift;
  at599 ??= +jobs.isFinishAsapActive();
  return 601_000 + elapsed;
};
dom.finishAsapBtn.click();
// Stop at 60 of the job's 90 simulated seconds, or soon after Finish ASAP ends by itself.
while (jobs.isFinishAsapActive() && p.time() < 60) await new Promise((resolve) => setTimeout(resolve, 5));
const active = +jobs.isFinishAsapActive(), scale = runtime.getTimeScale(), left = p.remote.getQueueLength();
p.controls.pause();
const BENCHY = 7_019_089 * 0.002; // s, steps in 3DBenchy_364x188x291_mm_hp4_w_line_layers.can
console.log(`INFO  HP4 ran at ${speed.toFixed(1)}x here. Benchy (${(BENCHY / 3600).toFixed(2)} h simulated) needs ${(BENCHY / 600).toFixed(1)}x to finish in 10 min.`);
console.log(`INFO  At this speed Benchy stops at ${(6e4 * speed / BENCHY).toFixed(0)}%, with ${((BENCHY - 600 * speed) / 3600).toFixed(1)} h left at 1x.`);
report([
  ['control: Finish ASAP active after 599 s', at599, 1, 0],
  ['job still has queued motion (1 = yes)', +(left > 0 && state.printActive), 1, 0],
  ['Finish ASAP active after 601 s with the job unfinished', active, 1, 0],
  ['speed is still above the 2x the visitor had (1 = yes)', +(scale > 2), 1, 0],
]);
