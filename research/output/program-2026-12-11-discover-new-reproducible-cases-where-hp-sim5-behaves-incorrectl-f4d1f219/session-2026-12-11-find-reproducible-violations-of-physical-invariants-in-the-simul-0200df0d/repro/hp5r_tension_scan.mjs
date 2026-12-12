// Ramps all HP5r spool targets by `angle` rad over 1 s, holds 1 s, with stiffness scaled.
// usage: node hp5r_tension_scan.mjs angle scale [scale...]
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../../../../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../../../../src/js/cable_joints_3d/wasm_physics_engine.js';
const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../../../..');
const mod = await WebAssembly.compile(fs.readFileSync(path.join(root, 'public/wasm/cable_solver.wasm')));
const [angle, ...scales] = process.argv.slice(2).map(Number);
const scene0 = fs.readFileSync(path.join(root, process.env.SCENE ?? 'public/usd_scenes/hp5_pulley_reduced.usda'), 'utf8');
const axes = (process.env.AXES ?? 'A,B,C,D,I').split(',');
for (const s of scales) {
  const scene = scene0.replace(/(cablePath:stiffnessPerUnitLength = )([0-9.e+-]+)/g, (_, p, v) => p + String(Number(v) * s));
  const backend = new WasmPhysicsEngine(mod);
  const { world, dt, remote } = createHeadlessWorld(scene, { lineLayeringEnabled: true, cableSolverBackend: backend });
  const base = remote.sentAngles(world);
  const ramp = Math.round(1 / dt), hold = Math.round(1 / dt);
  let fail = null, maxT = 0;
  for (let k = 0; k < ramp + hold; k++) {
    const f = Math.min(1, (k + 1) / ramp);
    remote.addCommand({ type: 'Move', ...Object.fromEntries(axes.map(a => [a, base[a] + angle * f])) });
    try { world.update(dt); } catch (e) { fail = `step ${k}: ${e.message}`; break; }
    if (k % 50 === 0) for (let i = 0; i < backend.pathIds.length; i++) { const d = backend.transport.path(i); const n = d[0]; for (let j = 0; j < n; j++) maxT = Math.max(maxT, d[9 + (n + 1) * 5 + j * 16 + 11]); }
  }
  console.log(`angle ${angle} stiffness x${s}: ${fail ?? 'ok'}; max sampled tension ${maxT.toFixed(2)} N`);
}
