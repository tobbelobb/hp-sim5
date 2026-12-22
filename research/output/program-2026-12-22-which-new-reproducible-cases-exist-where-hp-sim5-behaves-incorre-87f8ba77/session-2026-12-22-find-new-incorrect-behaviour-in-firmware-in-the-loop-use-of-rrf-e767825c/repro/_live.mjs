// Test plumbing only: start the shipped RRF host server on a private copy of its virtual SD card,
// drive it through the production bridge, and play the result in the production headless simulator.
import { spawn } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { RrfHttpBridge } from '../../../../../integrations/rrf/rrfHttpBridge.js';
import { parseRrfMotorAxisMapFromConfigText } from '../../../../../integrations/rrf/rrfFirmwareModel.js';
import { commandSteps } from '../../../../../integrations/shared/scheduledCommands.js';
import { createHeadlessWorld } from '../../../../../hp-sim-3d/app/headlessWorld.js';
import { ExtruderComponent } from '../../../../../hp-sim-3d/app/hangprinter_extruder.js';

export const DT = 0.002;
export async function live(lines, { files = {}, waitMs = {} } = {}) {
  const vsd = fs.mkdtempSync(path.join(os.tmpdir(), 'fwhunt-vsd-'));
  fs.cpSync('RRF/run/vsd/sys', `${vsd}/sys`, { recursive: true });
  fs.mkdirSync(`${vsd}/gcodes`);
  for (const [name, text] of Object.entries(files)) fs.writeFileSync(`${vsd}/${name}`, text);
  const config = `${vsd}/sys/config_hp4.g`;
  fs.appendFileSync(config, '\nM109 S200\n'); // a hot nozzle, as compile_gcode.py's catalogue jobs use
  const port = 18200 + (process.pid % 700);
  const url = `http://127.0.0.1:${port}`;
  const server = spawn('RRF/build/rrf_simulator', ['--vsd', vsd, '-c', 'sys/config_hp4.g', '--server', '-p', `${port}`], { stdio: 'ignore' });
  const commands = [];
  const replies = [];
  try {
    const bridge = new RrfHttpBridge({
      baseUrl: url, dt: DT, remoteSpoolSystem: { addCommand: (c) => commands.push(c) },
      driverToAxis: parseRrfMotorAxisMapFromConfigText(fs.readFileSync(config, 'utf8')),
    });
    for (let i = 0; ; i += 1) {
      try { await bridge.sendGCode('M115', { timeout: 1000 }); break; } catch (e) { if (i > 50) throw e; await new Promise((r) => setTimeout(r, 100)); }
    }
    for (const line of lines) {
      try { replies.push((await bridge.sendGCode(line)).reply); } catch (e) { replies.push(`BRIDGE ERROR: ${e.message}`); }
      if (waitMs[line]) await new Promise((r) => setTimeout(r, waitMs[line]));
    }
  } finally {
    server.kill('SIGKILL');
    fs.rmSync(vsd, { recursive: true, force: true });
  }
  return { commands, replies };
}
// Flattened [time_s, command] list, one physics step per entry.
export function timeline(commands) {
  let step = 0;
  const out = [];
  for (const c of commands) {
    if (c.type === 'Idle') { step += commandSteps(c); continue; }
    for (const sub of c.type === 'Frame' ? c.commands : [c]) out.push([step * DT, sub]);
    step += 1;
  }
  return { events: out, duration: step * DT };
}
// Nozzle position (mm) after the unlayered HP4 scene plays the commands and settles for 1 s.
export function nozzleAfter(commands) {
  const { world, remote, dt } = createHeadlessWorld(fs.readFileSync('public/usd_scenes/hp4.usda', 'utf8'), { lineLayeringEnabled: false });
  const run = (n) => { for (let i = 0; i < n; i += 1) { world.update(dt); remote.afterPhysicsStep(); } };
  run(250);
  remote.commands = commands;
  while (remote.getQueueLength() > 0) run(1);
  run(500);
  const extruder = [...world.getComponentStore(ExtruderComponent).values()][0];
  const p = Object.values(extruder.machineTips)[0];
  return { nozzle: [p.x, p.y, p.z].map((v) => v * 1000), extrusions: extruder.extrusions };
}
let failed = false;
export function check(name, measured, expected, tolerance, unit) {
  const ok = Math.abs(measured - expected) <= tolerance;
  failed ||= !ok;
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}: measured ${measured.toFixed(3)} ${unit}, expected ${expected.toFixed(3)} ± ${tolerance} ${unit}`);
}
export function finish() { process.exit(failed ? 1 : 0); }
