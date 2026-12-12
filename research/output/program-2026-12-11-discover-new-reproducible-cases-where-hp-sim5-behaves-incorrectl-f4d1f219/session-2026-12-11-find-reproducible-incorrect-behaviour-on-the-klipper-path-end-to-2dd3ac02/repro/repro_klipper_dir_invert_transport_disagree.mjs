// Finding: `dir_pin: !...` (Klipper direction inversion) turns the simulated motor the
// opposite way on the two Klipper transports of the SAME job, and on the live path it flips
// the M569.4 torque but not the steps.
//   .serial upload  : set_next_step_dir carries the pin level (sdir ^ invert) -> honoured.
//   live API stream : motion_report/dump_stepper step_count is logical (stepcompress.c:
//                     step_count = sdir ? count : -count) -> inversion ignored.
// The live API batches go through the production terminal bridge (playApiViaBridge), so
// this checks what the Klipper terminal actually sends the simulator.
//   M569.4 (live)   : hangprinter_m569 negates torque only when invert_dir is false -> honoured.
// usage: node repro_klipper_dir_invert_transport_disagree.mjs   (~5 s)
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { REPO, playApiViaBridge, playSerial } from './_klipper_paths.mjs';

const HERE = path.dirname(new URL(import.meta.url).pathname);
const PY = path.join(REPO, '.venv/bin/python');
const CFG = 'public/klipper/hp4/printer-hp4-linux-mcu.cfg';
const JOB = 'M569.4 P40.0 T10\\nM569.4 P40.0 T0\\nG1 Y30 F3000\\nM400';
let fail = false;
const check = (ok, msg) => { console.log(`${ok ? 'PASS' : 'FAIL'}: ${msg}`); if (!ok) fail = true; };

async function run(edits) {
  const out = fs.mkdtempSync(path.join(os.tmpdir(), 'fh-kdir-'));
  try {
    execFileSync(PY, [path.join(HERE, '_klippy.py'), CFG, JOB, out, ...edits], { stdio: ['ignore', 'ignore', 'inherit'] });
    const batches = JSON.parse(fs.readFileSync(path.join(out, 'batches.json'), 'utf8'));
    const { replies, invert_dir: inv } = JSON.parse(fs.readFileSync(path.join(out, 'replies.json'), 'utf8'));
    const torque = Number(/(-?\d+\.\d+) Nm/.exec(replies.find((r) => /Nm/.test(r)))[1]);
    const steps = batches.stepper_a.reduce((n, b) => n + b.data.reduce((m, d) => m + d[1], 0), 0);
    return { invert: inv.stepper_a, steps, torque, api: (await playApiViaBridge(batches, path.join(out, 'printer.cfg'))).angles.A, serial: (await playSerial(path.join(out, 'out.serial'))).angles.A };
  } finally {
    fs.rmSync(out, { recursive: true, force: true });
  }
}

const base = await run([]);
const inv = await run(['dir_pin: gpiochip1/gpio1=>dir_pin: !gpiochip1/gpio1']);
const rows = { 'dir_pin: gpiochip1/gpio1': base, 'dir_pin: !gpiochip1/gpio1': inv };
console.log('config                     invert  logical steps  serial A (rad)  live API A (rad)  M569.4 T10 torque');
for (const [k, r] of Object.entries(rows)) {
  console.log(`${k.padEnd(27)}${String(r.invert).padEnd(8)}${String(r.steps).padStart(13)}  ${r.serial.toFixed(5).padStart(14)}  ${r.api.toFixed(5).padStart(16)}  ${r.torque.toFixed(6)} N*m`);
}
check(Math.abs(base.serial - base.api) < 1e-9, `baseline: both transports agree (${base.serial.toFixed(5)} vs ${base.api.toFixed(5)} rad)`);
check(Math.abs(inv.serial - inv.api) < 1e-9, `inverted dir_pin: same Klipper job, .serial turns A by ${inv.serial.toFixed(5)} rad, live API by ${inv.api.toFixed(5)} rad`);
const stepFlip = Math.sign(inv.api) !== Math.sign(base.api);
const torqueFlip = Math.sign(inv.torque) !== Math.sign(base.torque);
check(stepFlip === torqueFlip, `live path consistency under inversion: steps flipped=${stepFlip}, torque flipped=${torqueFlip} (${base.torque} -> ${inv.torque} N*m)`);
fs.mkdirSync(path.join(HERE, '../evidence'), { recursive: true });
fs.writeFileSync(path.join(HERE, '../evidence/klipper_dir_invert.json'), JSON.stringify(rows, null, 1));
console.log(fail ? '\nFAIL' : '\nPASS');
process.exit(fail ? 1 : 0);
