// Measure how closely the simulator reproduces COPacabana's ISO 9283 runs (DaRUS-4614).
//
//   node scripts/reference_data/measure_iso9283.mjs RESULT.json [--wasm-source rebuilt|committed]
//
// Calibrated holdout: fit frame scale, home offset and encoder scale on one PlaneA run
// (20_Std_Load13900) against the WASM solver, then score blind on the 7 other PlaneA runs
// and all 8 CircPath runs. Uncalibrated CircPath and PlaneA replays remain recorded too.
// The tests in tests/benchmark/copacabana_calibrated.test.mjs,
// tests/benchmark/copacabana_circpath.test.mjs and
// tests/js/hp-sim-3d/copacabanaPlaneAReplay.test.js enforce the same limits. This script
// only records the values for the Physics Completion history; it exits non-zero on a crash.
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import { cases, readCase, score, checkLimits } from './circpath_contract.mjs';

const [output, ...rest] = process.argv.slice(2);
if (!output) throw Error('usage: measure_iso9283.mjs RESULT.json [--wasm-source rebuilt|committed]');
const wasmSource = rest[rest.indexOf('--wasm-source') + 1] ?? 'unspecified';
const wasm = fs.readFileSync(new URL('../../public/wasm/cable_solver.wasm', import.meta.url));
const result = { wasm_source: rest.includes('--wasm-source') ? wasmSource : 'unspecified',
  wasm_sha256: createHash('sha256').update(wasm).digest('hex'), calibrated: {}, circpath: {}, planeA: {} };
const save = () => fs.writeFileSync(output, JSON.stringify(result, null, 2) + '\n');
const reason = error => String(error?.message ?? error).split('\n')[0].slice(0, 300);
// The replays use different simulator APIs. Older revisions can support
// one replay even if importing another one fails.
const calibrated = await import('./calibrate_4614_copacabana.mjs').catch(error => ({ error }));
const circPath = await import('./replay_4614_circpath.mjs').catch(error => ({ error }));
const planeA = await import('./validate_4614_replay.mjs').catch(error => ({ error }));

try {
  if (calibrated.error) throw calibrated.error;
  result.calibrated = calibrated.runCalibratedHoldout();
} catch (error) {
  result.calibrated = { error: reason(error) };
}
save();

for (const spec of cases) {
  try {
    if (circPath.error) throw circPath.error;
    const recorded = readCase(spec.id);
    const scored = score(recorded, circPath.simulate(recorded.drive));
    let accepted = true;
    try { checkLimits(scored, 'hp-sim-3d'); } catch { accepted = false; }
    result.circpath[spec.id] = { reflector_rms_mm: scored.reflector_rms_mm, reflector_max_mm: scored.reflector_max_mm,
      controller_pose_rms_mm: scored.controller_pose_rms_mm, accepted };
  } catch (error) {
    result.circpath[spec.id] = { error: reason(error) };
  }
  save();
}
for (const replay of ['planeAEncoders', 'planeATargets']) {
  try {
    if (planeA.error) throw planeA.error;
    const run = await planeA.runCopacabanaReplay(replay);
    result.planeA[replay] = { reflector_rms_mm: run.reflector_rms_mm, reflector_max_mm: run.reflector_max_mm,
      nominal_rms_mm: run.nominal_rms_mm, cable_force_rms_N: run.cable_force_rms_N,
      accepted: planeA.planeALimitFailures(run).length === 0,
      settled: Object.fromEntries(run.settled.map(hold => [hold.pose, hold.reflector_rms_mm])) };
  } catch (error) {
    result.planeA[replay] = { error: reason(error) };
  }
  save();
}
console.log(JSON.stringify(result));
