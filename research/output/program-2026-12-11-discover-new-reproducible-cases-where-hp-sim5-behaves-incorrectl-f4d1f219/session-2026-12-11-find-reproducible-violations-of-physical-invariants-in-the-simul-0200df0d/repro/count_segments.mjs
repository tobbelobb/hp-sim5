// Counts cable paths and segments in every shipped scene (Wasm backend).
// Segment count is an upper bound on solver rows (rows merge segments joined by sliding contacts).
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../../../../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../../../../src/js/cable_joints_3d/wasm_physics_engine.js';
const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../../../../..');
const mod = await WebAssembly.compile(fs.readFileSync(path.join(root, 'public/wasm/cable_solver.wasm')));
for (const f of fs.readdirSync(path.join(root, 'public/usd_scenes')).filter(f => f.endsWith('.usda'))) {
  for (const layering of [false, true]) {
    try {
      const backend = new WasmPhysicsEngine(mod);
      const { world } = createHeadlessWorld(fs.readFileSync(path.join(root, 'public/usd_scenes', f), 'utf8'), { lineLayeringEnabled: layering, cableSolverBackend: backend, requireRrfTimestep: false });
      backend.prepare(world);
      let segs = [], n = backend.pathIds.length;
      for (let i = 0; i < n; i++) segs.push(backend.transport.path(i)[0]);
      console.log(f.padEnd(34), 'layering', String(layering).padEnd(5), 'paths', n, 'segments', segs.reduce((a, b) => a + b, 0), JSON.stringify(segs));
    } catch (e) { console.log(f, 'layering', layering, 'ERROR', e.message.split('\n')[0]); }
  }
}
