import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseArgs } from 'node:util';

import { lockPhysicsBuild } from './physics_build_lock.mjs';

lockPhysicsBuild(import.meta.url);
const root = fileURLToPath(new URL('../', import.meta.url));
const { values: args } = parseArgs({ options: {
  profile: { type: 'string' }, output: { type: 'string' },
  pgo: { type: 'boolean' }, ensure: { type: 'boolean' },
}, allowNegative: true });
if (!['linux', 'darwin'].includes(process.platform)) throw new Error('Native addon build currently supports Linux and macOS');
const crate = path.join(root, 'src/wasm/cable_solver');
const parent = path.join(crate, 'target/native');
const destination = path.resolve(args.output ?? path.join(parent, 'physics.node'));
let previous;
try {
  previous = JSON.parse(fs.readFileSync(`${fs.realpathSync(destination)}.json`, 'utf8'));
} catch (error) {
  if (error.code !== 'ENOENT' && !(error instanceof SyntaxError)) throw error;
}
args.profile ??= (args.ensure ? previous?.profile : undefined) ?? 'release';
if (!['release', 'profiling', 'dev'].includes(args.profile)) throw new Error('Expected --profile release, profiling or dev');
const headerFiles = ['node_api.h', 'node_api_types.h', 'js_native_api.h', 'js_native_api_types.h'];
// Node-API is ABI-stable. Keep its small C SDK with the bridge so a runtime-only
// Node installation can build offline, without shell setup or system headers.
const headers = path.resolve(process.env.NODE_INCLUDE_DIR || path.join(crate, 'native/node-api'));
const missingHeaders = headerFiles.filter(file => !fs.existsSync(path.join(headers, file)));
if (missingHeaders.length) throw new Error(`Node-API headers are incomplete in ${headers}: ${missingHeaders.join(', ')}`);
// Compiler probes never read stdin. Piping it can fail with EPERM in the cloud sandbox.
const capture = { encoding: 'utf8', stdio: ['ignore', 'pipe', 'inherit'] };
const rustc = execFileSync('rustc', ['--version', '--verbose'], capture).trim();
const target = rustc.match(/^host: (.+)$/m)?.[1];
if (!target) throw new Error('Cannot determine the native Rust host target');
const sha = bytes => createHash('sha256').update(bytes).digest('hex');
const rustflags = process.env.CARGO_ENCODED_RUSTFLAGS ?? process.env.RUSTFLAGS ?? process.env.CARGO_BUILD_RUSTFLAGS ?? null;
const files = ['Cargo.toml', 'Cargo.lock', 'native/node_bridge.c', ...headerFiles.map(file => `native/node-api/${file}`),
  ...fs.readdirSync(path.join(crate, 'src')).filter(f => f.endsWith('.rs')).map(f => `src/${f}`)];
const inputs = { profile: args.profile, platform: process.platform, arch: process.arch,
  nodeApi: 8,
  nodeApiHeaders: { directory: headers, sha256: Object.fromEntries(headerFiles.map(file => [file, sha(fs.readFileSync(path.join(headers, file)))])) },
  sources: Object.fromEntries(files.map(file => [file, sha(fs.readFileSync(path.join(crate, file)))])),
  rustc, target, rustflags,
  compiler: process.env.CC ?? 'cc', buildScriptSha256: sha(fs.readFileSync(fileURLToPath(import.meta.url))),
};
const trainerSha256 = sha(fs.readFileSync(path.join(root, 'scripts/train_native_physics.mjs')));
const pgo = args.pgo ?? (args.ensure ? Boolean(previous?.pgo) : args.profile !== 'dev');
if (args.ensure && pgo && previous?.pgo &&
    Object.entries(inputs).every(([key, value]) => key === 'rustflags' ||
      JSON.stringify(previous[key]) === JSON.stringify(value)) &&
    previous.pgo.trainerSha256 === trainerSha256 && previous.pgo.baseRustflags === rustflags &&
    previous.artifactSha256 === sha(fs.readFileSync(destination))) {
  console.log(`Native Rust physics is current: ${destination}`);
  process.exit(0);
}
// Publish the binary and metadata together by atomically changing the binary link.
function publish(binary, metadata) {
  fs.mkdirSync(path.dirname(destination), { recursive: true });
  const generation = fs.mkdtempSync(path.join(path.dirname(destination), '.physics-'));
  const addon = path.join(generation, path.basename(destination));
  fs.renameSync(binary, addon);
  fs.writeFileSync(`${addon}.json`, JSON.stringify({
    ...metadata, artifactSha256: sha(fs.readFileSync(addon)),
  }, null, 2) + '\n');
  const current = path.join(path.dirname(destination), `.${path.basename(destination)}.current`);
  function linkAtomically(target, link) {
    const temporaryLink = `${link}.${process.pid}.link`;
    fs.symlinkSync(path.relative(path.dirname(link), target), temporaryLink);
    fs.renameSync(temporaryLink, link);
  }
  linkAtomically(generation, current);
  for (const suffix of ['', '.json']) {
    const link = destination + suffix;
    const target = path.join(current, path.basename(link));
    if (!fs.lstatSync(link, { throwIfNoEntry: false })?.isSymbolicLink() ||
        fs.readlinkSync(link) !== path.relative(path.dirname(link), target)) {
      linkAtomically(target, link);
    }
  }
}
if (pgo) {
  if (/profile-(generate|use)/.test(rustflags ?? '')) throw new Error('Use --no-pgo with explicit profile-generate/profile-use flags');
  const libdir = execFileSync('rustc', ['--print', 'target-libdir'], capture).trim();
  const profdata = path.resolve(libdir, '../bin', process.platform === 'win32' ? 'llvm-profdata.exe' : 'llvm-profdata');
  if (!fs.existsSync(profdata)) throw new Error('PGO needs rustup component add llvm-tools-preview; use --no-pgo for an untrained build');
  fs.mkdirSync(parent, { recursive: true });
  const directory = fs.mkdtempSync(path.join(parent, 'pgo-'));
  const flags = process.env.CARGO_ENCODED_RUSTFLAGS?.split('\x1f').filter(Boolean)
    ?? rustflags?.trim().split(/\s+/).filter(Boolean) ?? [];
  if (!flags.some(flag => flag.includes('target-cpu'))) flags.push('-C', 'target-cpu=native');
  const build = (flag, output) => execFileSync(process.execPath, [fileURLToPath(import.meta.url),
    '--no-pgo', '--profile', args.profile, '--output', output], { cwd: root, stdio: 'inherit',
    env: { ...process.env, CARGO_ENCODED_RUSTFLAGS: [...flags, '-C', flag].join('\x1f') } });
  const instrumented = path.join(directory, 'instrumented.node');
  build(`profile-generate=${directory}`, instrumented);
  const training = path.join(directory, 'training.json');
  execFileSync(process.execPath, ['scripts/train_native_physics.mjs', instrumented, training], { cwd: root, stdio: 'inherit' });
  const merged = path.join(directory, 'merged.profdata');
  const profiles = fs.readdirSync(directory).filter(name => name.endsWith('.profraw')).map(name => path.join(directory, name));
  if (!profiles.length) throw new Error('Native PGO training produced no profiles');
  execFileSync(profdata, ['merge', '-o', merged, ...profiles], { cwd: root, stdio: 'inherit' });
  const final = path.join(directory, 'trained.node');
  build(`profile-use=${merged}`, final);
  const compiled = fs.realpathSync(final);
  const metadata = JSON.parse(fs.readFileSync(`${compiled}.json`));
  metadata.pgo = { profile: merged, sha256: sha(fs.readFileSync(merged)),
    training: JSON.parse(fs.readFileSync(training)), trainerSha256, baseRustflags: rustflags };
  fs.mkdirSync(path.dirname(destination), { recursive: true });
  const staging = `${destination}.${process.pid}.tmp`;
  fs.copyFileSync(compiled, staging);
  publish(staging, metadata);
  console.log(`Built PGO native Rust physics: ${destination}`);
  process.exit(0);
}
execFileSync('cargo', ['build', '--manifest-path', path.join(crate, 'Cargo.toml'), '--locked', '--profile', args.profile, '--target', target],
  { cwd: root, stdio: 'inherit', env: { ...process.env, CARGO_TARGET_DIR: path.join(crate, 'target') } });
fs.mkdirSync(path.dirname(destination), { recursive: true });
const library = path.join(crate, 'target', target, args.profile === 'dev' ? 'debug' : args.profile, 'libhp_sim5_cable_solver.a');
const metadata = { ...inputs, librarySha256: sha(fs.readFileSync(library)) };
if (previous) {
  const { artifactSha256, ...oldMetadata } = previous;
  if (JSON.stringify(oldMetadata) === JSON.stringify(metadata) && artifactSha256 === sha(fs.readFileSync(destination))) {
    console.log(`Native Rust physics is current: ${destination}`);
    process.exit(0);
  }
}
const temporary = `${destination}.${process.pid}.tmp`;
// Rust staticlib archives omit the instrumentation runtime. Force its atexit
// writer into the Node addon so profile-generate actually produces usable data.
const instrumentation = [];
if (/profile-generate/.test(rustflags ?? '')) {
  const libdir = execFileSync('rustc', ['--print', 'target-libdir'], capture).trim();
  const library = fs.readdirSync(libdir).find(name => /^libprofiler_builtins-.*\.rlib$/.test(name));
  if (!library) throw new Error('Rust profiler_builtins runtime is missing');
  instrumentation.push(`-Wl,-u,${process.platform === 'darwin' ? '_' : ''}__llvm_profile_runtime`, path.join(libdir, library));
}
execFileSync(process.env.CC ?? 'cc', ['-std=c11', '-Wall', '-Wextra', '-Werror', '-fPIC',
  ...(args.profile === 'dev' ? ['-O0', '-g'] : args.profile === 'profiling' ? ['-O3', '-g'] : ['-O3']),
  '-shared', '-I', headers, path.join(crate, 'native/node_bridge.c'), library, ...instrumentation,
  ...(process.platform === 'darwin' ? ['-undefined', 'dynamic_lookup'] : ['-ldl', '-lpthread']), '-lm', '-o', temporary],
  { cwd: root, stdio: 'inherit' });
publish(temporary, metadata);
console.log(`Built native Rust physics (${args.profile}): ${destination}`);
