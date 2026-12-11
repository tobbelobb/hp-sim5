// Steps the shipped HP5 pulley-reduced scene idle (motors holding) with the cable
// stiffness scaled. Reports the first rejected step, if any.
// usage: node hp5r_stiffness_scan.mjs [steps] [scale ...]
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../../../../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../../../../src/js/cable_joints_3d/wasm_physics_engine.js';
const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../../../..');
const mod = await WebAssembly.compile(fs.readFileSync(path.join(root, 'public/wasm/cable_solver.wasm')));
const [steps = 2000, ...scales] = process.argv.slice(2).map(Number);
const scene0 = fs.readFileSync(path.join(root, process.env.SCENE ?? 'public/usd_scenes/hp5_pulley_reduced.usda'), 'utf8');
for (const s of scales.length ? scales : [1]) {
  const scene = scene0.replace(/(cablePath:stiffnessPerUnitLength = )([0-9.e+-]+)/g, (_, p, v) => p + String(Number(v) * s));
  const backend = new WasmPhysicsEngine(mod);
  const { world, dt } = createHeadlessWorld(scene, { lineLayeringEnabled: process.env.LAYERING !== '0', cableSolverBackend: backend });
  let fail = null; const t0 = Date.now();
  for (let k = 0; k < steps; k++) {
    try { world.update(dt); } catch (e) { fail = `step ${k}: ${e.message}`; break; }
  }
  const T = []; for (let i = 0; i < backend.pathIds.length; i++) { const d = backend.transport.path(i); const n = d[0]; for (let j = 0; j < n; j++) T.push(d[9 + (n + 1) * 5 + j * 16 + 11]); }
  console.log(`  tensions N: min ${Math.min(...T).toFixed(3)} max ${Math.max(...T).toFixed(3)} segments ${T.length}`);
  console.log(`stiffness x${s}: ${fail ?? `ok ${steps} steps`} (${((Date.now() - t0) / 1000).toFixed(1)} s)`);
}
