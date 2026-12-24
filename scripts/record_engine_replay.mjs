// Record the exact inputs the host feeds the Rust physics step, so a native Rust
// harness (src/wasm/cable_solver/examples/replay_bench.rs) can replay a real
// HP3/HP4/HP5 trajectory with no Node/JS in the loop.
//
// The Rust world is fully determined by (a) its prepared records, (b) per-cable
// spool parameters and (c) whatever the JS systems write into the shared records
// between steps (motor commands, torque-mode flags...). (c) is captured as sparse
// diffs against the state left by the previous step, which is exact.
//
// Usage: node scripts/record_engine_replay.mjs --machine hp4 --commands cmds.json \
//          --layering on --start 0 --steps 30000 --output out.hpr [--native-addon PATH]
//   or  --events trace.jsonl (a frozen autocalibration event trace, e.g. from profile_headless --events)
//        instead of --commands, with --closed-loop --layering off as autocalibration runs.
//   --legacy-solver-iterations N only for a --native-addon built before PR #196.
import fs from 'node:fs';
import path from 'node:path';
import { parseArgs } from 'node:util';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { NativePhysicsEngine } from '../src/js/cable_joints_3d/native_physics_engine.js';
import { ENTITY_LEN } from '../src/js/cable_joints_3d/rust_physics_engine.js';
import { findMachine } from '../machines/catalog.js';
import { setClosedLoopMotorFeatureFlags } from '../hp-sim-3d/app/closed-loop-flags.js';
import { normalizeServoSpeedup } from '../hp-sim-3d/app/servo-tracking.js';
import { loadWorkload } from './profile_headless.mjs';
import { applyLegacySolverIterations, parseLegacySolverIterations } from './legacy_solver_iterations.mjs';

const root = fileURLToPath(new URL('../', import.meta.url));
const { values: a } = parseArgs({ options: {
  machine: { type: 'string' }, scene: { type: 'string' }, commands: { type: 'string' }, output: { type: 'string' },
  layering: { type: 'string', default: 'on' }, 'closed-loop': { type: 'boolean', default: false }, 'servo-speedup': { type: 'string', default: 'perfect' },
  start: { type: 'string', default: '0' }, steps: { type: 'string' }, 'native-addon': { type: 'string' },
  'legacy-solver-iterations': { type: 'string' }, events: { type: 'string' },
} });
if (!a.machine || (!a.commands && !a.events) || !a.output || !a.steps) throw new Error('--machine --commands --steps --output are required');
const start = Number(a.start), steps = Number(a.steps);
const scene = fs.readFileSync(a.scene ?? path.join(root, findMachine(a.machine).scene), 'utf8');
const backend = applyLegacySolverIterations(new NativePhysicsEngine({ addonPath: a['native-addon'] }),
  parseLegacySolverIterations(a['legacy-solver-iterations']));
const inst = createHeadlessWorld(scene, { lineLayeringEnabled: a.layering === 'on',
  closedLoopMotorsEnabled: a['closed-loop'], closedLoopServoSpeedup: normalizeServoSpeedup(a['servo-speedup'] === 'perfect' ? 'perfect' : Number(a['servo-speedup'])), cableSolverBackend: backend });
// --commands: a scheduled command list handed over at step 0. --events: a frozen autocal trace,
// whose command and closed-loop boundaries are applied at their recorded steps (as profile_headless does).
const workload = a.events ? loadWorkload(fs.readFileSync(a.events, 'utf8'), true) : null;
if (!workload) for (const c of JSON.parse(fs.readFileSync(a.commands, 'utf8'))) inst.remote.addCommand(c);
let boundaryIndex = 0;

const params = new Map();           // path index -> [kr, strained, initF, series]
const origParams = backend.transport.setCableSpoolParams;
const origSeries = backend.transport.setCableSeriesCompliance;
backend.transport.setCableSpoolParams = (p, kr, s, f) => {
  const old = params.get(p) ?? [kr, s, f, 0];
  params.set(p, [kr, s, f, old[3]]); return origParams(p, kr, s, f);
};
backend.transport.setCableSeriesCompliance = (p, c) => {
  const old = params.get(p) ?? [0, 0, 0, c];
  old[3] = c; params.set(p, old); return origSeries(p, c);
};

const origStep = backend.transport.step;
let n = 0, recording = false, previous = null, initial = null;
const diffs = [], dts = [];
const lengths = () => backend.regions.map(r => r.data.length);
backend.transport.step = dt => {
  if (n === start) {
    backend.refreshMemory();
    recording = true;
    initial = backend.regions.map(r => Float64Array.from(r.data));
    previous = initial.map(r => Float64Array.from(r));
    initial.lengthsAtStart = lengths();
    initial.spool = backend.pathIds.map((_, p) => Float64Array.from(backend.transport.exportSpoolState(p)));
  } else if (recording && n < start + steps) {
    backend.refreshMemory();
    const d = [];
    // Only entity and option records are host-written during a run; cable path
    // records belong to Rust (topology changes detach them), so they are not diffed.
    backend.regions.slice(0, 2).forEach((r, ri) => {
      if (r.data.length !== previous[ri].length) throw new Error('Region resized; topology change not supported');
      for (let i = 0; i < r.data.length; i++) if (!Object.is(r.data[i], previous[ri][i])) d.push([ri, i, r.data[i]]);
    });
    diffs.push(d); dts.push(dt);
  }
  if (recording && n === start) { diffs.push([]); dts.push(dt); }
  const out = origStep(dt);
  if (recording) {
    backend.refreshMemory();
    backend.regions.slice(0, 2).forEach((r, ri) => previous[ri].set(r.data));
  }
  n++;
  return out;
};

for (let i = 0; i < start + steps; i++) {
  while (workload && boundaryIndex < workload.boundaries.length && workload.boundaries[boundaryIndex].step === i) {
    const boundary = workload.boundaries[boundaryIndex++];
    for (const command of boundary.commands ?? []) inst.remote.addCommand(command);
    if (boundary.closedLoop !== undefined) setClosedLoopMotorFeatureFlags(inst.world, boundary.closedLoop);
  }
  inst.world.update(inst.dt);
}
if (!initial) throw new Error('Never reached the recording start');

const parts = [];
const u32 = x => { const b = Buffer.alloc(4); b.writeUInt32LE(x); return b; };
const f64s = arr => Buffer.from(new Float64Array(arr).buffer);
// HPR2: the entity width follows the magic (HPR1 files have 160).
parts.push(u32(0x32525048), u32(ENTITY_LEN), u32(initial.length));
for (const r of initial) parts.push(u32(r.length));
parts.push(u32(backend.pathIds.length));
for (let p = 0; p < backend.pathIds.length; p++) parts.push(f64s(params.get(p) ?? [-1, -1, 0, 0]));
for (const r of initial) parts.push(f64s(r));
for (const s of initial.spool) { parts.push(u32(s.length)); parts.push(f64s(s)); }
parts.push(u32(dts.length));
for (let i = 0; i < dts.length; i++) {
  parts.push(f64s([dts[i]]), u32(diffs[i].length));
  const b = Buffer.alloc(diffs[i].length * 16);
  diffs[i].forEach(([ri, idx, val], k) => { b.writeUInt32LE(ri, k * 16); b.writeUInt32LE(idx, k * 16 + 4); b.writeDoubleLE(val, k * 16 + 8); });
  parts.push(b);
}
fs.mkdirSync(path.dirname(a.output), { recursive: true });
fs.writeFileSync(a.output, Buffer.concat(parts));
backend.refreshMemory();
fs.writeFileSync(a.output + '.final.f64', Buffer.from(new Float64Array(backend.regions[0].data).buffer));
const total = diffs.reduce((s, d) => s + d.length, 0);
console.log(`recorded ${dts.length} steps from step ${start}, ${total} host writes, ${initial.length} regions -> ${a.output}`);
backend.dispose?.();
