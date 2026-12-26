// Short upload-to-print regression. Compile each distinct firmware profile once,
// then replay its complete recording in a fresh world for each scene and backend.
import assert from 'node:assert/strict';
import { spawnSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { Readable } from 'node:stream';
import test, { after } from 'node:test';
import { fileURLToPath } from 'node:url';
import { SCENES, machineForScene } from '../machines/catalog.js';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { parseGcodeText } from '../hp-sim-3d/app/inspectionToolsController.js';
import { parseRrfDriverDirectionsFromConfigText, parseRrfMotorAxisMapFromConfigText } from '../integrations/rrf/rrfFirmwareModel.js';
import { detectFileFormat } from '../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../integrations/shared/scheduleFirmwareRecording.js';
import { scheduledStepCount } from '../integrations/shared/scheduledCommands.js';
import { WasmPhysicsEngine } from '../src/js/cable_joints_3d/wasm_physics_engine.js';
import { preparePhysicsArtifacts } from './benchmark/physics_artifacts.mjs';

const root = fileURLToPath(new URL('../', import.meta.url));
const read = file => fs.readFileSync(path.join(root, file), 'utf8');
preparePhysicsArtifacts('rrf', 'native', 'wasm');
const wasm = new WebAssembly.Module(fs.readFileSync(path.join(root, 'public/wasm/cable_solver.wasm')));
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'print-journey-'));
after(() => fs.rmSync(tmp, { recursive: true, force: true }));

// Give the planner a deliberately wrong origin. Batch G28 must rebase it
// at the authored home before the first move. Slideprinters ride on the bed.
function job(z, firmware) {
  // Klipper G92 sets a work offset that survives winch homing. Change the
  // kinematic position itself so both planners start 7 mm off in X.
  const start = firmware === 'rrf' ? 'G92 X7 Y-4' : 'SET_KINEMATIC_POSITION X=7 Y=-4 Z=0';
  return `${start}
G28
G90
M83
G1 X-12 Y0 Z${z} F2400
G2 X0 Y0 I6 J0 E1.2 F1800
G3 X12 Y0 I6 J0 E1.2
G1 X12 Y9 E0.9
M400
G1 X4 Y9 F2400
M400
`;
}

const recordings = new Map();
async function compile(machine, firmware, z) {
  const key = [firmware, machine[firmware + '_config'], z].join('/');
  if (recordings.has(key)) return recordings.get(key);
  const input = path.join(tmp, `part-${recordings.size}.gcode`);
  const output = input.replace('.gcode', firmware === 'rrf' ? '.can' : '.serial');
  const source = job(z, firmware);
  fs.writeFileSync(input, source);
  const result = spawnSync(path.join(root, '.venv/bin/python'), ['scripts/compile_gcode.py', input,
    '--machine', machine.nicknames[0], '--firmware', firmware], { cwd: root, encoding: 'utf8', timeout: 30000 });
  if (result.error) throw result.error;
  assert.equal(result.status, 0, result.stdout + result.stderr);
  assert.doesNotMatch(result.stderr, /skipped unknown command/i);
  const { segments } = parseGcodeText(source, { firmware });
  let e = 0;
  for (const segment of segments) {
    e += segment.extrusion;
    assert(distance(segment.end, expected(e, z)) < .001, `reference path at E${e}: ${segment.end}`);
  }
  assert(Math.abs(e - 3.3) < 1e-8, `reference truncated at E${e}`);
  const config = read(machine.rrf_config);
  const commands = await scheduleFirmwareRecording(Readable.toWeb(fs.createReadStream(output)), detectFileFormat(output), {
    dt: .002, driverToAxis: parseRrfMotorAxisMapFromConfigText(config),
    driverDirections: parseRrfDriverDirectionsFromConfigText(config),
  });
  const steps = scheduledStepCount(commands);
  assert(steps > 0 && steps < 2500, `unexpected duration of ${steps} ticks`);
  const recording = { commands, steps };
  recordings.set(key, recording);
  return recording;
}

// Independent of firmware segmentation and playback timing. The two
// semicircles have opposite handedness and consume 1.2 mm of filament each.
function expected(filament, z) {
  if (filament >= 2.4) return [12, (filament - 2.4) * 10, z];
  const sign = filament < 1.2 ? 1 : -1;
  const angle = Math.PI * (filament % 1.2) / 1.2;
  return [-6 * sign - 6 * Math.cos(angle), sign * 6 * Math.sin(angle), z];
}
const distance = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));

function print({ world, remote, dt }, { commands, steps }, z) {
  const [tool] = world.getResource('printContact').tools.values();
  const tip = () => {
    const p = tool.orientation.transformVector(tool.local).add(tool.position);
    return [p.x * 1000, p.y * 1000, p.z * 1000];
  };
  const advance = ticks => {
    for (let i = 0; i < ticks; i++) {
      world.update(dt);
      assert(!world.getResource('errorState')?.hasError && !world.getResource('pauseState')?.paused, `stopped at tick ${i}`);
      const p = tip();
      assert(p.every(Number.isFinite) && p[2] >= -.01, `invalid tip or bed penetration at tick ${i}: ${p} mm`);
    }
  };
  advance(75);
  assert(distance(tip(), [0, 0, 0]) < .1, `home ${tip()} mm`);
  let executed = 0;
  remote.setCommandExecutedListener(() => { executed++; });
  const events = [];
  remote.setExtrusionListener(event => events.push(event));
  remote.commands = commands;
  assert.equal(remote.getQueueLength(), steps);
  advance(steps);
  assert(remote.isDrained(), 'unconsumed firmware commands');
  const scheduled = commands.filter(c => c.type !== 'Idle').flatMap(c => c.type === 'Frame' ? c.commands : [c]);
  assert.equal(executed, scheduled.length, 'lost or duplicated commands');
  assert.equal(events.length, scheduled.filter(c => c.E > 0).length, 'lost or duplicated deposits');
  advance(75);
  assert(distance(tip(), [4, 9, z]) < .5, `missing or inaccurate final travel: ${tip()} mm`);
  let filament = 0, squared = 0, peak = 0;
  for (const { length, pos } of events) {
    const p = pos.map(v => v * 1000);
    const error = distance(p, expected(filament + length / 2, z));
    assert(p[2] > (z ? 2 : .02), `nozzle at ${p[2]} mm while printing`);
    squared += error ** 2;
    peak = Math.max(peak, error);
    filament += length;
  }
  // Half a filament step is ~0.0052 mm. Check the G-code total independently
  // of the queue, so even a cleanly drained but partial recording fails.
  assert(events.length > 0 && Math.abs(filament - 3.3) < .006, `${events.length} deposits, ${filament} mm of 3.3 mm`);
  const rms = Math.sqrt(squared / events.length);
  assert(rms < .4 && peak < 1, `tracking error RMS ${rms} mm, peak ${peak} mm`);
}

for (const scene of Object.keys(SCENES)) {
  for (const layered of [false, true]) {
    // COPacabana's zero-width rope has no buildup profile. Exercise both
    // runtime settings against its one fixed-radius firmware configuration.
    const machine = machineForScene(scene, layered)
      ?? (scene === 'public/usd_scenes/copacabana.usda' && machineForScene(scene, false));
    assert(machine, `missing catalog profile for ${scene}, layering=${layered}`);
    const z = machine.scene.includes('slideprinter') ? 0 : 3;
    for (const firmware of ['rrf', 'klipper']) {
      for (const solver of ['native', 'wasm']) {
        test(`${machine.nicknames[0]} layering=${layered} ${firmware} ${solver}`, async () => {
          const recording = await compile(machine, firmware, z);
          const sim = createHeadlessWorld(read(machine.scene), {
            lineLayeringEnabled: layered, printContact: true,
            cableSolverBackend: solver === 'wasm' ? new WasmPhysicsEngine(wasm) : undefined,
          });
          const backend = sim.world.getResource('cableSolverBackend');
          try {
            assert.equal(backend.physicsEngine, 'rust-' + solver);
            assert.equal(sim.world.getResource('enableLayering'), layered);
            print(sim, recording, z);
          } finally {
            backend.dispose();
          }
        });
      }
    }
  }
}
