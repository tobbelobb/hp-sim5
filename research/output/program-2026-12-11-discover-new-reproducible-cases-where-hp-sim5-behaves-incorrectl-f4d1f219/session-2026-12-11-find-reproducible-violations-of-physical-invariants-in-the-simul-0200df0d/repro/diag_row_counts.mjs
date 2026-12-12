// DIAGNOSTIC ONLY: needs a Wasm built from an instrumented scratch copy of the crate that exports
// dbg_max_rows/dbg_max_group/dbg_steps_gt64/dbg_max_passes (see report). Ramps every spool of a
// shipped scene by `angle` rad over 1 s, holds 1 s, and reports the largest solver row count.
// usage: WASM=path node diag_row_counts.mjs SCENE angle
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../../../../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../../../../src/js/cable_joints_3d/wasm_physics_engine.js';
const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../../../..');
const mod = await WebAssembly.compile(fs.readFileSync(process.env.WASM));
const [sceneFile, angleS] = process.argv.slice(2);
const angle = Number(angleS);
const backend = new WasmPhysicsEngine(mod);
const { world, dt, remote } = createHeadlessWorld(fs.readFileSync(path.join(root, sceneFile), 'utf8'), { lineLayeringEnabled: true, cableSolverBackend: backend });
const base = remote.sentAngles(world);
const axes = Object.keys(base);
let fail = null, maxT = 0;
for (let k = 0; k < 2 / dt; k++) {
  const f = Math.min(1, (k + 1) * dt);
  remote.addCommand({ type: 'Move', ...Object.fromEntries(axes.map(a => [a, base[a] + angle * f])) });
  try { world.update(dt); } catch (e) { fail = `step ${k}: ${e.message}`; break; }
  if (k % 50 === 0) for (let i = 0; i < backend.pathIds.length; i++) { const d = backend.transport.path(i); const n = d[0]; for (let j = 0; j < n; j++) maxT = Math.max(maxT, d[9 + (n + 1) * 5 + j * 16 + 11]); }
}
const x = backend.exports;
console.log(`${sceneFile} axes ${axes.join('')} angle ${angle}: ${fail ?? 'ok'}; max tension ${maxT.toFixed(2)} N; max rows ${x.dbg_max_rows()}, max connected group ${x.dbg_max_group()}, steps with >64 rows ${x.dbg_steps_gt64()}, max passes to balance ${x.dbg_max_passes()}`);
