// Bounded, deterministic PGO training. No recording, firmware or browser.
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { createHeadlessWorld } from '../hp-sim-3d/app/headlessWorld.js';
import { NativePhysicsEngine } from '../src/js/cable_joints_3d/native_physics_engine.js';
import { PositionComponent } from '../src/js/cable_joints_3d/ecs.js';
import { findMachine } from '../machines/catalog.js';

const root = new URL('../', import.meta.url);
const worlds = [];
// The coupled-solve option (coupledSolveTolerance) is trained too so its code is not
// treated as cold by the profile; the default Gauss-Seidel path stays the default.
for (const [machine, layering, coupled] of [['hp3', true, 0], ['hp3', false, 0], ['hp4', true, 0], ['hp4', false, 0],
  ['hp3', false, 1e-7], ['hp4', false, 1e-7], ['hp5', false, 1e-7]]) {
  const source = fs.readFileSync(new URL(findMachine(machine).scene, root), 'utf8');
  const { world, remote, dt, bakedScene } = createHeadlessWorld(source, {
    lineLayeringEnabled: layering, cableSolverBackend: new NativePhysicsEngine({ addonPath: process.argv[2] }),
  });
  try {
    if (coupled) world.setResource('coupledSolveTolerance', coupled);
    for (let step = 0; step < 10000; step++) {
      if (step === 2500 || step === 4000) world.setResource('closedLoopMotorsEnabled', step === 2500);
      remote.addCommand(step < 5000 ? { type: 'Move', A: -.002 * step }
        : step === 5000 ? { type: 'SetTorqueMode', axis: 'B', torqueNm: -.003 } : {});
      world.update(dt);
    }
    for (const id of world.query([PositionComponent])) {
      const p = world.getComponent(id, PositionComponent).pos;
      if (![p.x, p.y, p.z].every(Number.isFinite)) throw new Error('Non-finite PGO training position');
    }
    if (world.getResource('errorState')?.hasError || world.getResource('pauseState')?.paused) {
      throw new Error('PGO training stopped before completing its fixed steps');
    }
    worlds.push({ machine, layering, coupled, dt, steps: 10000,
      bakedSceneSha256: createHash('sha256').update(bakedScene).digest('hex') });
  } finally { world.getResource('cableSolverBackend').dispose(); }
}
fs.writeFileSync(process.argv[3], JSON.stringify({ worlds, steps: worlds.length * 10000,
  trainer: fileURLToPath(import.meta.url) }, null, 2) + '\n');
