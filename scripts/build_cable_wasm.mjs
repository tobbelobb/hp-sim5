import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

import { lockPhysicsBuild } from './physics_build_lock.mjs';

lockPhysicsBuild(import.meta.url);
const root = fileURLToPath(new URL('../', import.meta.url));
const crate = new URL('../src/wasm/cable_solver/', import.meta.url);
const destination = new URL('../public/wasm/cable_solver.wasm', import.meta.url);

// The file is in Git, and every Rust version gives other bytes for the same sources. End the file
// with a custom section that identifies its sources, and leave it alone until they change.
// CI always tests a new build.
const sources = createHash('sha256').update(fs.readFileSync(fileURLToPath(import.meta.url)));
for (const file of ['Cargo.toml', 'Cargo.lock', ...fs.readdirSync(new URL('src/', crate), { recursive: true })
  .filter(name => name.endsWith('.rs')).sort().map(name => `src/${name}`)]) {
  sources.update(`\0${file}\0`).update(fs.readFileSync(new URL(file, crate)));
}
const name = Buffer.from('hp-sim5-sources');
const content = Buffer.concat([Buffer.from([name.length]), name, sources.digest()]);
const section = Buffer.concat([Buffer.from([0, content.length]), content]);
const existing = fs.existsSync(destination) ? fs.readFileSync(destination) : Buffer.alloc(0);
if (!process.env.CI && existing.subarray(-section.length).equals(section)) {
  console.log(`Cable solver is current: ${fileURLToPath(destination)}`);
  process.exit(0);
}

execFileSync('cargo', ['build', '--manifest-path', 'src/wasm/cable_solver/Cargo.toml',
  '--release', '--target', 'wasm32-unknown-unknown', '--locked'], { cwd: root, stdio: 'inherit', env: { ...process.env, CARGO_TARGET_DIR: fileURLToPath(new URL('target', crate)) } });
fs.mkdirSync(fileURLToPath(new URL('.', destination)), { recursive: true });
const built = Buffer.concat([
  fs.readFileSync(new URL('target/wasm32-unknown-unknown/release/hp_sim5_cable_solver.wasm', crate)), section]);
if (!built.equals(existing)) {
  const temporary = `${fileURLToPath(destination)}.${process.pid}.tmp`;
  fs.writeFileSync(temporary, built);
  fs.renameSync(temporary, destination);
}
console.log(`Built ${built.length} byte cable solver: ${fileURLToPath(destination)}`);
