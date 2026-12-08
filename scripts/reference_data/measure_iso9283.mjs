// Measure how closely the simulator reproduces COPacabana's ISO 9283 runs (DaRUS-4614).
//
//   node scripts/reference_data/measure_iso9283.mjs RESULT.json [--wasm-source rebuilt|committed]
//
// CircPath: eight encoder-driven circular paths, reflector RMS against FARO (path accuracy).
// PlaneA: one 13.9 kg STD cycle through ISO poses P1-P5, replayed from measured encoders and
// from firmware commands; whole-trajectory RMS and the RMS during each settled pose.
// The tests in tests/benchmark/copacabana_circpath.test.mjs and
// tests/js/hp-sim-3d/copacabanaPlaneAReplay.test.js enforce the same limits. This script
// only records the values for the Physics Completion history; it exits non-zero on a crash.
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import { cases, readCase, score, checkLimits } from './circpath_contract.mjs';
import { simulate } from './replay_4614_circpath.mjs';
import { runCopacabanaReplay, planeALimitFailures } from './validate_4614_replay.mjs';

const [output, ...rest] = process.argv.slice(2);
if (!output) throw Error('usage: measure_iso9283.mjs RESULT.json [--wasm-source rebuilt|committed]');
const wasmSource = rest[rest.indexOf('--wasm-source') + 1] ?? 'unspecified';
const wasm = fs.readFileSync(new URL('../../public/wasm/cable_solver.wasm', import.meta.url));
const result = { wasm_source: rest.includes('--wasm-source') ? wasmSource : 'unspecified',
  wasm_sha256: createHash('sha256').update(wasm).digest('hex'), circpath: {}, planeA: {} };
const save = () => fs.writeFileSync(output, JSON.stringify(result, null, 2) + '\n');
const reason = error => String(error?.message ?? error).split('\n')[0].slice(0, 300);

for (const spec of cases) {
  try {
    const scored = score(readCase(spec.id), simulate(readCase(spec.id).drive));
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
    const run = await runCopacabanaReplay(replay);
    result.planeA[replay] = { reflector_rms_mm: run.reflector_rms_mm, reflector_max_mm: run.reflector_max_mm,
      nominal_rms_mm: run.nominal_rms_mm, cable_force_rms_N: run.cable_force_rms_N,
      accepted: planeALimitFailures(run).length === 0,
      settled: Object.fromEntries(run.settled.map(hold => [hold.pose, hold.reflector_rms_mm])) };
  } catch (error) {
    result.planeA[replay] = { error: reason(error) };
  }
  save();
}
console.log(JSON.stringify(result));
