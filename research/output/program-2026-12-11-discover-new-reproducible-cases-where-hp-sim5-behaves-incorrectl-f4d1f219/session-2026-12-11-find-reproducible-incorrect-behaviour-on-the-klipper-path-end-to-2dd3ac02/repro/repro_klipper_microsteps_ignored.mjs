// Confirms end to end (Klipper analogue of the sibling's RRF M350 finding): the simulator
// turns a Klipper motor by a fixed 2*pi/3200 per step on BOTH Klipper transports, so
// `microsteps: 32` makes the simulated spool turn twice as far for the same G-code.
// Oracle: Klipper stepper.py step_dist = rotation_distance / (full_steps * microsteps);
// motor angle for a move = line change / rotation_distance * 2*pi, independent of microsteps.
// usage: node repro_klipper_microsteps_ignored.mjs   (~4 s)
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { REPO, playApi, playSerial } from './_klipper_paths.mjs';

const HERE = path.dirname(new URL(import.meta.url).pathname);
const PY = path.join(REPO, '.venv/bin/python');
const CFG = 'public/klipper/hp4/printer-hp4-linux-mcu.cfg';
let fail = false;
const res = {};
for (const ms of [16, 32]) {
  const out = fs.mkdtempSync(path.join(os.tmpdir(), 'fh-kms-'));
  try {
    const edits = ms === 16 ? [] : ['microsteps: 16\nrotation_distance: 94.247780\nm569_address: 40.0=>microsteps: 32\nrotation_distance: 94.247780\nm569_address: 40.0'];
    execFileSync(PY, [path.join(HERE, '_klippy.py'), CFG, 'G1 Y30 F3000\\nM400', out, ...edits], { stdio: ['ignore', 'ignore', 'inherit'] });
    const batches = JSON.parse(fs.readFileSync(path.join(out, 'batches.json'), 'utf8'));
    const steps = batches.stepper_a.reduce((n, b) => n + b.data.reduce((m, d) => m + d[1], 0), 0);
    res[ms] = { steps, api: playApi(batches).angles.A, serial: (await playSerial(path.join(out, 'out.serial'))).angles.A };
  } finally { fs.rmSync(out, { recursive: true, force: true }); }
}
// Physical angle: steps * 2*pi / (200 * microsteps).
for (const ms of [16, 32]) {
  const r = res[ms];
  const expected = r.steps * 2 * Math.PI / (200 * ms);
  for (const t of ['serial', 'api']) {
    const ok = Math.abs(r[t] - expected) < 1e-9;
    fail ||= !ok;
    console.log(`${ok ? 'PASS' : 'FAIL'}: microsteps ${ms}: Klipper ${r.steps} steps, ${t} A = ${r[t].toFixed(5)} rad, expected ${expected.toFixed(5)} rad (x${(r[t] / expected).toFixed(3)})`);
  }
}
fs.writeFileSync(path.join(HERE, '../evidence/klipper_microsteps.json'), JSON.stringify(res, null, 1));
console.log(fail ? '\nFAIL' : '\nPASS');
process.exit(fail ? 1 : 0);
