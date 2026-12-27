import { createHash } from 'node:crypto';
import fs from 'node:fs';

/** Crate-relative Rust sources shared by native, Wasm and profile fingerprints. */
export function cableRustSources() {
  const src = new URL('../src/wasm/cable_solver/src/', import.meta.url);
  return fs.readdirSync(src, { recursive: true })
    .filter(file => file.endsWith('.rs')).sort().map(file => `src/${file}`);
}

/** Wasm custom section that identifies the sources of public/wasm/cable_solver.wasm. */
export function cableWasmSourceSection() {
  const root = new URL('../', import.meta.url);
  const crate = 'src/wasm/cable_solver/';
  const sources = cableRustSources().map(file => crate + file);
  const hash = createHash('sha256');
  for (const file of ['scripts/build_cable_wasm.mjs', `${crate}Cargo.toml`, `${crate}Cargo.lock`, ...sources]) {
    hash.update(`\0${file}\0`).update(fs.readFileSync(new URL(file, root)));
  }
  const name = Buffer.from('hp-sim5-sources');
  const content = Buffer.concat([Buffer.from([name.length]), name, hash.digest()]);
  return Buffer.concat([Buffer.from([0, content.length]), content]);
}
