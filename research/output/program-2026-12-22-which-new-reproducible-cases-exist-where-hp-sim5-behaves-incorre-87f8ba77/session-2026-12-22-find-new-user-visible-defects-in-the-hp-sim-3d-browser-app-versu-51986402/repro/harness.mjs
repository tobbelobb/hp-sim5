// Runs the production browser modules in Node: a stub DOM, a manual animation clock and the real HP4 world.
import fs from 'node:fs';
import { registerHooks } from 'node:module';
const root = new URL('../../../../../', import.meta.url);
// Vite-only imports: worker URLs and the scene glob. No simulator logic is replaced.
registerHooks({
  resolve: (id, ctx, next) => (/\?worker&url$|machineCatalog\.js$/.test(id) ? { url: `stub:${id}`, shortCircuit: true } : next(id, ctx)),
  load: (url, ctx, next) => (url.startsWith('stub:') ? { format: 'module', shortCircuit: true,
    source: 'export default ""; export const buildRepositoryFileUrl = (p) => p;' } : next(url, ctx)),
});
export const app = (path) => import(new URL(path, root).href);
export const read = (path, enc) => fs.readFileSync(new URL(path, root), enc);

export const clock = { now: 1000, frame: null, tick(ms) { this.now += ms; const f = this.frame; this.frame = null; f?.(this.now); } };
performance.now = () => clock.now;
// Node drains one busy MessagePort before serving another; browsers take turns. Deliver one message per turn.
globalThis.MessageChannel = class {
  port1 = { close() { this.closed = true; } };
  port2 = { close() {}, postMessage: (data) => setImmediate(() => { if (!this.port1.closed) this.port1.onmessage?.({ data }); }) };
};
globalThis.requestAnimationFrame = (f) => { clock.frame = f; return 1; };
globalThis.cancelAnimationFrame = () => { clock.frame = null; };

export function element(id = '') {
  const on = {};
  return { id, style: {}, dataset: {}, classList: { add() {}, remove() {}, toggle() {}, contains: () => false }, width: 800, height: 600,
    disabled: false, hidden: true, value: '0', max: '0', textContent: '', options: [],
    setAttribute() {}, removeAttribute() {}, toggleAttribute() {}, getBoundingClientRect: () => ({ left: 0, top: 0, width: 800, height: 600 }),
    addEventListener(name, f) { (on[name] ??= []).push(f); },
    fire(name, event = {}) { for (const f of on[name] ?? []) f({ target: this, preventDefault() {}, stopImmediatePropagation() {}, ...event }); },
    click() { if (!this.disabled) this.fire('click'); } };
}
const elements = new Map();
globalThis.document = Object.assign(element('document'), { hidden: false,
  getElementById(id) { if (!elements.has(id)) elements.set(id, element(id)); return elements.get(id); } });
export const byId = (id) => document.getElementById(id);

// The app's print path without WebGL: scene, job commands, runner, input and the replay panel.
export async function openPrint({ seconds, scene = 'public/usd_scenes/hp4.usda' }) {
  elements.clear();
  const { createHeadlessWorld } = await app('hp-sim-3d/app/headlessWorld.js');
  const { InputSystem } = await app('hp-sim-3d/app/hangprinter_input.js');
  const { runGame } = await app('hp-sim-3d/app/runner.js');
  const { bindPrintReview } = await app('hp-sim-3d/app/printReview.js');
  const { RrfCanPlayer } = await app('integrations/rrf/rrfCanPlayer.js');
  const rrf = await app('integrations/rrf/rrfFirmwareModel.js');
  const { machineForScene } = await app('machines/catalog.js');
  const { ExtruderComponent } = await app('hp-sim-3d/app/hangprinter_extruder.js');
  const machine = machineForScene(scene, true);
  const { world, remote } = createHeadlessWorld(read(scene, 'utf8'), { printContact: true });
  const commands = [];
  const player = new RrfCanPlayer({ sink: { command: (c) => commands.push(c), idle: (steps) => commands.push({ type: 'Idle', steps }) } });
  player.setDriverToAxis(rrf.parseRrfMotorAxisMapFromConfigText(read(machine.rrf_config, 'utf8')));
  player.setDriverDirections(rrf.parseRrfDriverDirectionsFromConfigText(read(machine.rrf_config, 'utf8')));
  player.pacer.setAsapMode(true);
  await player.run(new Blob([read(machine.compiled_commands['public/gcode/draw_squares_bigger.gcode'].rrf)]).stream(), 'rrf-can-binary');
  remote.commands = commands.slice(0, seconds * 500);
  const canvas = element('canvas');
  const renderer = { replayWorld: null, requestRender() {}, update() {}, getCameraPlaneNormal: () => ({ x: 0, y: 0, z: 1 }),
    rotateOrbitByPixels() {}, projectClientToPlane: (x, y, p) => ({ x: p.x + x / 1000, y: p.y, z: p.z }) };
  const input = new InputSystem(canvas, world, byId('pauseBtn'));
  world.systems.unshift(input);
  for (const [key, value] of Object.entries({ renderSystem: renderer, simHeight: 2, sceneGeneration: 1, pauseState: { paused: false } })) world.setResource(key, value);
  const controls = runGame(world, () => {}, { startClock: () => () => {} });
  byId('keepReplay').checked = true;
  byId('replaySpeed').value = '1';
  bindPrintReview({ document, world, view: {}, runtime: { getGameControls: () => controls, resume: () => controls.resume() } });
  world.getResource('printReview').start();
  const extruder = world.getComponent(world.query([ExtruderComponent])[0], ExtruderComponent);
  const pointer = (name, x) => document.fire(name, { target: canvas, pointerType: 'mouse', button: 0, pointerId: 1, clientX: x, clientY: 0 });
  return { world, remote, controls, input, renderer, extruder, time: () => world.getResource('researchClock').time,
    paused: () => world.getResource('pauseState').paused,
    play(duration) { for (let i = 0; i < Math.round(duration * 100); i++) clock.tick(10); },
    press: (x = 0) => { pointer('pointerdown', x); if (!input.grabSpring) throw new Error('press missed the machine'); },
    move: (x) => pointer('pointermove', x), release: (x = 0) => pointer('pointerup', x) };
}
export function report(rows) {
  let failed = false;
  for (const [label, measured, expected, tolerance] of rows) {
    const ok = Math.abs(measured - expected) <= tolerance;
    failed ||= !ok;
    console.log(`${ok ? 'PASS' : 'FAIL'}  ${label}: measured ${+(+measured).toFixed(4)}, expected ${+(+expected).toFixed(4)} ± ${tolerance}`);
  }
  process.exit(failed ? 1 : 0);
}
