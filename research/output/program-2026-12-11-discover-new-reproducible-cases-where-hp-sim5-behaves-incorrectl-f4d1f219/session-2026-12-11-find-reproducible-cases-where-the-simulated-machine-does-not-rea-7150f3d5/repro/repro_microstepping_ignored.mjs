// M350 microstepping is a firmware command that changes how far a real driver turns the motor
// per step (one step = 2*pi/(fullSteps*microsteps) rad). RRF's Hangprinter kinematics folds it
// into steps/mm (HangprinterKinematics.cpp: stepsPerUnitTimesR = fullStepsPerMotorRev *
// GetMicrostepping * gear ratio / 2pi), so with M350 X32.. it emits twice the steps for the same
// line change. The simulator converts every RRF step with the fixed constant
// STEP_ANGLE_RAD = 2*pi/(200*16) (integrations/rrf/rrfFirmwareModel.js), so it realises twice
// the commanded motor rotation and the mover goes elsewhere.
// Oracle: physical motor angle = counts * 2*pi/(200 * microsteps reported by M350).
import path from 'node:path';
import { startSim, REPO, parseCounts, STEP_ANGLE_RAD } from './_harness.mjs';
const { captureFlightRecorderSnapshot } = await import(path.join(REPO, 'hp-sim-3d/app/flightRecorderSnapshot.js'));
const eff = (w) => captureFlightRecorderSnapshot(w, { geometryDetail: 'compact' }).frames.find((f) => f.kind === 'effector').position;

async function trial(micro) {
  const sim = await startSim({ editConfig: (t) => (micro === 16 ? t : t.replace(/^(M584 .*)$/m, `$1\nM350 X${micro} Y${micro} Z${micro} U${micro}`)) });
  try {
    const m350 = (await sim.gcode('M350')).trim();
    await sim.gcode('G28');
    await sim.gcode('M400');
    await sim.advance(1.0);
    const z0 = eff(sim.world)[2];
    await sim.gcode('G1 Z20 F600');
    await sim.advance(1.0);
    const counts = parseCounts(await sim.gcode('M114'));
    const d = sim.truth('D');
    const z1 = eff(sim.world)[2];
    const reported = Number(/Z:(\d+)/.exec(m350)?.[1]);
    const expectedRad = counts[3] * 2 * Math.PI / (200 * reported);
    return { micro, m350, countD: counts[3], simTargetRad: d.target, expectedRad, ratio: d.target / expectedRad, dz_mm: (z1 - z0) * 1000 };
  } finally { sim.stop(); }
}
let fail = false;
for (const micro of [16, 32]) {
  const r = await trial(micro);
  const bad = Math.abs(r.ratio - 1) > 1e-9;
  fail ||= bad;
  console.log(`microsteps ${micro}: M350 reply "${r.m350}"`);
  console.log(`   G1 Z20: D count ${r.countD}; physical motor angle for these steps ${r.expectedRad.toFixed(5)} rad; sim motor target ${r.simTargetRad.toFixed(5)} rad (x${r.ratio.toFixed(4)}); mover rose ${r.dz_mm.toFixed(2)} mm [${bad ? 'MISMATCH' : 'ok'}]`);
}
console.log(`STEP_ANGLE_RAD = ${STEP_ANGLE_RAD} = 2*pi/${(2 * Math.PI / STEP_ANGLE_RAD).toFixed(1)} (fixed)`);
console.log(fail ? 'FAIL' : 'PASS');
process.exit(fail ? 1 : 0);
