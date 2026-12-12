// An explicitly selected native physics addon (HP_SIM5_NATIVE_ENGINE, or the addonPath option) skips
// the staleness check by design ("explicit experiment choice"), but nothing checks that the addon's
// ABI matches the JS engine. A stale addon built from older Rust/C sources loads and runs: the
// cable solve returns zero line forces and the HP3 mover free-falls, with no error or warning.
// Usage: node repro_stale_native_addon_silent_zero_force.mjs [ADDON_PATH]
// Default ADDON_PATH: the main checkout's current addon (stale against its own sources on
// 2026-12-11: node_bridge.c, abi.rs, engine.rs, lib.rs changed after it was built).
// Oracle: a 0.081 kg mover hanging from three D lines must carry ~0.8 N total (0.265 N/line) and
// stay near its start height; any engine that cannot do that must refuse to run.
import fs from 'node:fs'; import path from 'node:path'; import crypto from 'node:crypto';
import { REPO } from './_harness.mjs';
const addon = path.resolve(process.argv[2] || '/home/torbjorn/repos/hp-sim5/src/wasm/cable_solver/target/native/physics.node');
const real = fs.realpathSync(addon);
const meta = fs.existsSync(`${real}.json`) ? JSON.parse(fs.readFileSync(`${real}.json`)) : null;
const crate = path.join(path.dirname(addon), '../..');
const stale = meta ? Object.entries(meta.sources).filter(([f, h]) => !fs.existsSync(path.join(crate, f)) || crypto.createHash('sha256').update(fs.readFileSync(path.join(crate, f))).digest('hex') !== h).map(([f]) => f) : ['(no build record)'];
console.log(`addon ${real}\n  sources changed since its build (in its own checkout): ${stale.join(', ') || 'none'}`);
const { createHeadlessWorld } = await import(path.join(REPO, 'hp-sim-3d/app/headlessWorld.js'));
const { NativePhysicsEngine } = await import(path.join(REPO, 'src/js/cable_joints_3d/native_physics_engine.js'));
const { captureFlightRecorderSnapshot } = await import(path.join(REPO, 'hp-sim-3d/app/flightRecorderSnapshot.js'));
let err = null, z, forces;
try {
  const { world, dt } = createHeadlessWorld(fs.readFileSync(path.join(REPO, 'public/usd_scenes/hp3.usda'), 'utf8'),
    { lineLayeringEnabled: false, cableSolverBackend: new NativePhysicsEngine({ addonPath: addon }) });
  for (let i = 0; i < 500; i++) world.update(dt);
  const s = captureFlightRecorderSnapshot(world, { geometryDetail: 'compact' });
  z = s.frames.find((f) => f.kind === 'effector').position[2];
  forces = s.cables.map((c) => c.segments.at(-1).force_n);
} catch (e) { err = e.message; }
if (err) { console.log(`engine refused to run: ${err}\nPASS`); process.exit(0); }
const total = forces.reduce((a, b) => a + b, 0);
console.log(`after 1 s: mover z ${z.toFixed(4)} m (start 0.1000), distal forces [${forces.map((f) => f.toFixed(3)).join(' ')}] N, sum ${total.toFixed(3)} N (weight 0.795 N)`);
const ok = Math.abs(z - 0.1) < 0.01 && Math.abs(total - 0.795) < 0.1;
console.log(ok ? 'PASS' : 'FAIL');
process.exit(ok ? 0 : 1);
