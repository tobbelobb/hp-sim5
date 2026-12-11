// Replays the scenes written by `rust/parity_dump` through a Wasm build of the same crate and
// compares with the native trajectory. usage: node parity_wasm.mjs SCENES.json [WASM ...]
import fs from 'node:fs';
const [scenesFile, ...wasms] = process.argv.slice(2);
const scenes = JSON.parse(fs.readFileSync(scenesFile, 'utf8'));
const dec = a => Float64Array.from(a, x => typeof x === 'string' ? Number(x) : x);
const E = 160, H = 9, L = 5, J = 16;
for (const file of wasms.length ? wasms : [new URL('../../../../../public/wasm/cable_solver.wasm', import.meta.url).pathname]) {
  const mod = new WebAssembly.Module(fs.readFileSync(file));
  console.log(`== ${file}`);
  let worst = 0;
  for (const sc of scenes) {
    const ex = new WebAssembly.Instance(mod, {}).exports;
    const bodies = dec(sc.entities);
    const paths = sc.paths.map(dec);
    let len = 0; for (const p of paths) len += 1 + p.length;
    const stack = new Float64Array(len); let o = 0;
    for (const p of paths) { stack[o++] = p.length; stack.set(p, o); o += p.length; }
    const ptr = ex.alloc_buffer(bodies.length + stack.length);
    let mem = new Float64Array(ex.memory.buffer);
    mem.set(bodies, ptr / 8); mem.set(stack, ptr / 8 + bodies.length);
    const h = ex.engine_create(ptr, bodies.length / E, ptr + bodies.byteLength, paths.length);
    ex.free_buffer(ptr, bodies.length + stack.length);
    const opts = () => new Float64Array(ex.memory.buffer, ex.engine_options(h), ex.engine_options_len());
    opts().set(dec(sc.options));
    const ents = () => new Float64Array(ex.memory.buffer, ex.engine_entities(h), ex.engine_entity_count(h) * E);
    const path = i => new Float64Array(ex.memory.buffer, ex.engine_path(h, i), ex.engine_path_len(h, i));
    let maxPos = 0, maxT = 0, maxEnc = 0, err = null, firstBig = null;
    for (let k = 0; k < sc.steps; k++) {
      if (sc.motor) ents()[107] += sc.rate * sc.dt;
      const status = ex.engine_step(h, sc.dt);
      if (status !== 0) { err = `step ${k}: status ${status}`; break; }
      if ((k + 1) % sc.every === 0) {
        const ref = dec(sc.native[(k + 1) / sc.every - 1] ?? []);
        if (!ref.length) break;
        const e = ents(); const n = e.length / E; let r = 0;
        for (let i = 0; i < n; i++) {
          for (let c = 0; c < 3; c++) maxPos = Math.max(maxPos, Math.abs(e[i * E + c] - ref[r++]));
          maxEnc = Math.max(maxEnc, Math.abs(e[i * E + 66] - ref[r++]));
        }
        for (let p = 0; p < paths.length; p++) { const d = path(p); const ns = d[0]; for (let s = 0; s < ns; s++) maxT = Math.max(maxT, Math.abs(d[H + (ns + 1) * L + s * J + 11] - ref[r++])); }
        if (firstBig === null && maxPos > 1e-9) firstBig = k + 1;
      }
    }
    worst = Math.max(worst, maxPos);
    console.log(`${maxPos < 1e-9 && maxT < 1e-6 && maxEnc < 1e-9 && String(err) === String(sc.native_error) ? 'PASS' : 'FAIL'} ${sc.name.padEnd(26)} max|dpos| ${maxPos.toExponential(3)} m  max|dT| ${maxT.toExponential(3)} N  max|denc| ${maxEnc.toExponential(3)} rad  wasm err ${err} native err ${sc.native_error}${firstBig ? ` first >1e-9 m at step ${firstBig}` : ''}`);
    ex.engine_destroy(h);
  }
}
