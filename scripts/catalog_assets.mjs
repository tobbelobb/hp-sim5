import { createReadStream, createWriteStream, readFileSync, statSync } from 'node:fs';
import { mkdir } from 'node:fs/promises';
import { pipeline } from 'node:stream/promises';
import { createGzip } from 'node:zlib';
import { dirname, resolve } from 'node:path';

// Preset URLs are looked up at runtime, so Vite cannot detect missing inputs.
export function catalogAssets(root, command) {
  const { scenes, machines } = JSON.parse(readFileSync(resolve(root, 'machines/catalog.json'), 'utf8'));
  const files = new Set(['public/wasm/cable_solver.wasm', ...Object.keys(scenes)]);
  for (const machine of machines) {
    files.add(machine.scene);
    files.add(machine.klipper_config);
    files.add(machine.rrf_config);
    for (const [gcode, outputs] of Object.entries(machine.compiled_commands)) {
      files.add(gcode);
      for (const path of Object.values(outputs)) files.add(path);
    }
    for (const path of Object.values(machine.reference_replay?.streams ?? {})) files.add(path);
  }
  const missing = [...files].filter(path => !statSync(resolve(root, path), { throwIfNoEntry: false })?.isFile());
  if (missing.length) {
    const message = `Missing ${missing.length} simulator assets including ${missing[0]}. `
      + 'Restore print presets with .venv/bin/python scripts/fetch_assets.py --group commands.';
    if (command === 'build') throw new Error(message);
    console.warn(message);
  }
  return [...files].filter(path => path.startsWith('public/'));
}

// Both static sites request .can.gz. Development and local uploads keep plain .can.
export async function compressCan(source, target) {
  await mkdir(dirname(target), { recursive: true });
  await pipeline(createReadStream(source), createGzip(), createWriteStream(target + '.gz'));
}
