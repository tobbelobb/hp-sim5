import { execFileSync } from 'node:child_process';
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

import { lockPhysicsBuild } from './physics_build_lock.mjs';

lockPhysicsBuild(import.meta.url);
const root = fileURLToPath(new URL('../', import.meta.url));
execFileSync('cargo', ['build', '--manifest-path', 'src/wasm/cable_solver/Cargo.toml',
  '--release', '--target', 'wasm32-unknown-unknown', '--locked'], { cwd: root, stdio: 'inherit', env: { ...process.env, CARGO_TARGET_DIR: fileURLToPath(new URL('../src/wasm/cable_solver/target', import.meta.url)) } });
const destination = new URL('../public/wasm/cable_solver.wasm', import.meta.url);
fs.mkdirSync(fileURLToPath(new URL('.', destination)), { recursive: true });
const built = fs.readFileSync(new URL('../src/wasm/cable_solver/target/wasm32-unknown-unknown/release/hp_sim5_cable_solver.wasm', import.meta.url));
if (!fs.existsSync(destination) || !built.equals(fs.readFileSync(destination))) {
  const temporary = `${fileURLToPath(destination)}.${process.pid}.tmp`;
  fs.writeFileSync(temporary, built);
  fs.renameSync(temporary, destination);
}
console.log(`Built ${fs.statSync(destination).size} byte cable solver: ${fileURLToPath(destination)}`);
