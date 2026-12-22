import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

import { cableWasmSourceSection } from './cable_wasm_sources.mjs';
import { lockPhysicsBuild } from './physics_build_lock.mjs';

lockPhysicsBuild(import.meta.url);
const root = fileURLToPath(new URL('../', import.meta.url));
execFileSync('cargo', ['build', '--manifest-path', 'src/wasm/cable_solver/Cargo.toml',
  '--release', '--target', 'wasm32-unknown-unknown', '--locked'], { cwd: root, stdio: 'inherit', env: { ...process.env, CARGO_TARGET_DIR: fileURLToPath(new URL('../src/wasm/cable_solver/target', import.meta.url)) } });
const destination = new URL('../public/wasm/cable_solver.wasm', import.meta.url);
fs.mkdirSync(fileURLToPath(new URL('.', destination)), { recursive: true });
const section = cableWasmSourceSection();
const built = Buffer.concat([
  fs.readFileSync(new URL('../src/wasm/cable_solver/target/wasm32-unknown-unknown/release/hp_sim5_cable_solver.wasm', import.meta.url)), section]);
const existing = fs.existsSync(destination) ? fs.readFileSync(destination) : Buffer.alloc(0);
// The file is in Git, and every Rust version gives other bytes for the same sources.
// Leave it alone until they change, except in CI, which always tests the new build.
if (!process.env.CI && existing.subarray(-section.length).equals(section)) {
  console.log(`Cable solver is current: ${fileURLToPath(destination)}`);
} else {
  if (!built.equals(existing)) {
    const temporary = `${fileURLToPath(destination)}.${process.pid}.tmp`;
    fs.writeFileSync(temporary, built);
    fs.renameSync(temporary, destination);
  }
  console.log(`Built ${built.length} byte cable solver: ${fileURLToPath(destination)}`);
}
