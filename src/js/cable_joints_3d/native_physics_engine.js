import { RustPhysicsEngine } from './rust_physics_engine.js';

// Keep native-only paths out of Vite's browser asset discovery.
const moduleUrl = import.meta.url;
const defaultArtifact = new URL('../../wasm/cable_solver/target/native/physics.node', moduleUrl);
const modules = new Map();

// Builtins are resolved only in Node so the shared pipeline remains browser-safe.
export function loadNativePhysicsAddon(addonPath = globalThis.process?.env?.HP_SIM5_NATIVE_ENGINE ?? defaultArtifact) {
  if (!globalThis.process?.versions?.node) throw new Error('Native physics requires Node');
  const { createRequire } = process.getBuiltinModule('module');
  const { fileURLToPath } = process.getBuiltinModule('url');
  const { basename, dirname, resolve } = process.getBuiltinModule('path');
  const fs = process.getBuiltinModule('fs');
  const artifact = addonPath instanceof URL ? fileURLToPath(addonPath) : resolve(addonPath);
  if (!modules.has(artifact)) {
    if (!fs.existsSync(artifact)) throw new Error(`Native Rust physics is missing: ${artifact}. Run npm run build:native`);
    const { createHash } = process.getBuiltinModule('crypto');
    const sha = bytes => createHash('sha256').update(bytes).digest('hex');
    const published = fs.realpathSync(artifact);
    const generation = dirname(published);
    if (/^\.physics-[a-zA-Z0-9]{6}$/.test(basename(generation)) &&
        /^(native|native-portable|pgo-[a-zA-Z0-9]{6})$/.test(basename(dirname(generation)))) {
      // The collector checks the PID and starts the retirement grace period
      // after exit so running worlds can finish writing their provenance.
      try {
        fs.writeFileSync(resolve(generation, `.gc-user-${process.pid}`), '');
      } catch (error) {
        if (!['EACCES', 'EPERM', 'EROFS'].includes(error.code)) throw error;
      }
      if (fs.existsSync(resolve(generation, '.gc-sweeping'))) {
        throw new Error(`Native Rust physics generation is being retired: ${published}`);
      }
    }
    const build = fs.existsSync(`${published}.json`) ? JSON.parse(fs.readFileSync(`${published}.json`)) : null;
    const artifactSha256 = sha(fs.readFileSync(published));
    // A custom artifact is an explicit experiment choice. The default must
    // match this checkout; never silently profile stale code or fall back.
    if (artifact === fileURLToPath(defaultArtifact)) {
      const crate = new URL('../../wasm/cable_solver/', moduleUrl);
      if (!build || build.artifactSha256 !== artifactSha256 ||
          Object.entries(build.sources).some(([file, hash]) => sha(fs.readFileSync(new URL(file, crate))) !== hash) ||
          (build.pgo && build.pgo.trainerSha256 !== sha(fs.readFileSync(new URL('../../../scripts/train_native_physics.mjs', moduleUrl)))) ||
          build.buildScriptSha256 !== sha(fs.readFileSync(new URL('../../../scripts/build_native_physics.mjs', moduleUrl)))) {
        throw new Error('Native Rust physics build is stale. Run npm run build:native');
      }
    }
    const addon = createRequire(import.meta.url)(published);
    modules.set(artifact, { addon, artifact, info: { path: published, sha256: artifactSha256, build } });
  }
  return modules.get(artifact);
}

export class NativePhysicsEngine extends RustPhysicsEngine {
  physicsEngine = 'rust-native';
  constructor({ addonPath } = {}) {
    const { addon, artifact, info } = loadNativePhysicsAddon(addonPath);
    // Node rejects transfer of external ArrayBuffers. Do not mark them as
    // untransferable: newer V8 also prevents the addon's required detachment.
    let host;
    super({
      create(bodies, paths, count) { host = addon.create(bodies, paths, count); },
      entities: () => host.entities(), options: () => host.options(), path: index => host.path(index),
      setCableSpoolParams: (index, kr, strainedMode, initTension) => host.setCableSpoolParams(index, kr, strainedMode, initTension),
      setCableSeriesCompliance: (index, seriesCompliance) => host.setCableSeriesCompliance(index, seriesCompliance),
      setLineContact: (halfX, halfY, top, friction) => host.setLineContact?.(halfX, halfY, top, friction),
      lineContacts: () => host.lineContacts?.() ?? new Float64Array(0),
      showLineContact: (halfX, halfY, top, friction) => host.showLineContact?.(halfX, halfY, top, friction),
      bedLines: () => host.bedLines?.() ?? 0,
      linesInside: (...block) => host.linesInside?.(...block) ?? true,
      raisePrint: (cells, shown = false) => host.raisePrint?.(cells, shown),
      clearPrint: (shown = false) => host.clearPrint?.(shown),
      lineBends: () => host.lineBends?.() ?? new Float64Array(0),
      exportSpoolState: index => host.exportSpoolState(index),
      importSpoolState: (index, data, restored = false) => host.importSpoolState(index, data, restored),
      spoolGeomStored: (index, side) => host.spoolGeomStored(index, side),
      predictSpoolStoredAfterRotation: (index, side, deltaAngle, layering) =>
        host.predictSpoolStoredAfterRotation(index, side, deltaAngle, Boolean(layering)),
      step: dt => host.step(dt),
      stepMany: (dt, count) => (host.stepMany ? host.stepMany(dt, count) : null),
      destroy: () => { host?.dispose(); host = null; },
    });
    this.artifact = artifact;
    this.artifactInfo = info;
  }
}
