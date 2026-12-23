import { RustPhysicsEngine } from './rust_physics_engine.js';
import { NativePhysicsEngine } from './native_physics_engine.js';
export { RustPhysicsSystem } from './rust_physics_engine.js';

let defaultModule;
export function setDefaultPhysicsModule(module) { defaultModule = module; }
export function createDefaultPhysicsBackend() {
  if (globalThis.process?.versions?.node) return new NativePhysicsEngine();
  if (!defaultModule) throw new Error('Load the Rust physics module before registering simulation systems');
  return new WasmPhysicsEngine(defaultModule);
}

export class WasmPhysicsEngine extends RustPhysicsEngine {
  physicsEngine = 'rust-wasm';
  constructor(module) {
    const exports = new WebAssembly.Instance(module, {}).exports;
    if (exports.abi_version() !== 5) throw new Error('Unsupported Rust physics Wasm ABI (expected 5)');
    let handle = 0, buffer;
    super({
      create(bodies, paths, count) {
        const ptr = exports.alloc_buffer(bodies.length + paths.length);
        const memory = new Float64Array(exports.memory.buffer);
        memory.set(bodies, ptr / 8); memory.set(paths, ptr / 8 + bodies.length);
        handle = exports.engine_create(ptr, bodies.length / 160, ptr + bodies.byteLength, count);
        exports.free_buffer(ptr, bodies.length + paths.length);
        buffer = exports.memory.buffer;
      },
      entities: () => new Float64Array(exports.memory.buffer, exports.engine_entities(handle), exports.engine_entity_count(handle) * 160),
      options: () => new Float64Array(exports.memory.buffer, exports.engine_options(handle), exports.engine_options_len()),
      path: index => new Float64Array(exports.memory.buffer, exports.engine_path(handle, index), exports.engine_path_len(handle, index)),
      setCableSpoolParams(index, kr, strainedMode, initTension) {
        exports.engine_set_cable_spool_params?.(handle, index, kr, strainedMode, initTension);
      },
      setCableSeriesCompliance(index, seriesCompliance) {
        exports.engine_set_cable_series_compliance?.(handle, index, seriesCompliance);
      },
      setLineContact(halfX, halfY, top, friction) {
        exports.engine_set_line_contact?.(handle, halfX, halfY, top, friction);
      },
      lineContacts() {
        const len = exports.engine_line_contacts?.(handle, 0, 0) >>> 0;
        if (!len) return new Float64Array(0);
        const ptr = exports.alloc_buffer(len);
        exports.engine_line_contacts(handle, ptr, len);
        const copy = new Float64Array(exports.memory.buffer, ptr, len).slice();
        exports.free_buffer(ptr, len);
        return copy;
      },
      showLineContact(halfX, halfY, top, friction) {
        exports.engine_show_line_contact?.(handle, halfX, halfY, top, friction);
      },
      bedLines: () => exports.engine_bed_lines?.(handle) ?? 0,
      linesInside: (...block) => exports.engine_lines_inside?.(handle, ...block) !== 0,
      raisePrint(cells, shown = false) {
        if (!exports.engine_raise_print || !cells.length) return;
        const ptr = exports.alloc_buffer(cells.length);
        new Float64Array(exports.memory.buffer, ptr, cells.length).set(cells);
        exports.engine_raise_print(handle, ptr, cells.length, +shown);
        exports.free_buffer(ptr, cells.length);
      },
      clearPrint(shown = false) { exports.engine_clear_print?.(handle, +shown); },
      lineBends() {
        const len = exports.engine_line_bends?.(handle) >>> 0;
        return len ? new Float64Array(exports.memory.buffer, exports.engine_line_bends_data(handle), len).slice() : new Float64Array(0);
      },
      exportSpoolState(index) {
        if (!exports.engine_spool_state_len || !exports.engine_export_spool_state) return new Float64Array(0);
        const len = exports.engine_spool_state_len(handle, index) >>> 0;
        if (!len) return new Float64Array(0);
        const ptr = exports.alloc_buffer(len);
        const written = exports.engine_export_spool_state(handle, index, ptr, len) >>> 0;
        const copy = new Float64Array(exports.memory.buffer, ptr, written).slice();
        exports.free_buffer(ptr, len);
        return copy;
      },
      importSpoolState(index, data, restored = false) {
        if (!exports.engine_import_spool_state || !data?.length) return false;
        const ptr = exports.alloc_buffer(data.length);
        new Float64Array(exports.memory.buffer, ptr, data.length).set(data);
        const ok = (exports.engine_import_spool_state(handle, index, ptr, data.length, +restored) >>> 0) !== 0;
        exports.free_buffer(ptr, data.length);
        return ok;
      },
      spoolGeomStored(index, side) {
        return exports.engine_spool_geom_stored ? exports.engine_spool_geom_stored(handle, index, side) : NaN;
      },
      predictSpoolStoredAfterRotation(index, side, deltaAngle, layering) {
        return exports.engine_predict_spool_stored_after_rotation
          ? exports.engine_predict_spool_stored_after_rotation(handle, index, side, deltaAngle, layering ? 1 : 0)
          : NaN;
      },
      step(dt) {
        const status = exports.engine_step(handle, dt);
        if (status === -1) throw new RangeError('Non-finite physics step');
        if (status === -2) throw new RangeError('Cable constraints did not converge');
        if (status > 0) throw new RangeError(`Non-finite physics position at entity row ${status - 1}`);
        return exports.engine_topology_version(handle);
      },
      destroy() { if (handle) exports.engine_destroy(handle); handle = 0; },
      refresh(regions) {
        if (buffer === exports.memory.buffer) return;
        buffer = exports.memory.buffer;
        for (const region of regions) region.data = region.read();
      },
    });
    this.exports = exports;
  }
}
