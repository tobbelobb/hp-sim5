#!/usr/bin/env node
// Drive a catalogue scene (production headless world, Wasm solver) to fixed motor step totals and
// report the settled effector displacement from its authored home.
// Steps -> spool angle uses the firmware players' fixed 1/16-microstep angle (2*pi/3200), which is what
// RrfCanPlayer and KlipperMcuCommandPlayer post to RemoteSpoolSystem as {type:'Move', A:<rad>, ...}.
//   node sim_pose_from_steps.mjs <scene.usda> <layering 0|1> '<json {"A":steps,...}>'
// env: RAMP_STEPS (default 4000 = 8 s), SETTLE_STEPS (default 3000), KINEMATIC=1 to pin spools to the command.
import fs from 'node:fs';
import path from 'node:path';

globalThis.postMessage = () => {};
globalThis.self = { addEventListener() {}, onmessage: null, postMessage: globalThis.postMessage, console };

const REPO = '/home/torbjorn/repos/hp-sim5';
const { createHeadlessWorld } = await import(path.join(REPO, 'hp-sim-3d/app/headlessWorld.js'));
const { PositionComponent, RigidBodyComponent } = await import(path.join(REPO, 'src/js/cable_joints_3d/ecs.js'));
const { WasmPhysicsEngine } = await import(path.join(REPO, 'src/js/cable_joints_3d/wasm_physics_engine.js'));
const STEP_ANGLE_RAD = (2 * Math.PI) / (200 * 16);

const [sceneArg, layeringArg, stepsArg] = process.argv.slice(2);
const sceneText = fs.readFileSync(path.resolve(REPO, sceneArg), 'utf8');
const steps = JSON.parse(stepsArg);
const settle = Number(process.env.SETTLE_STEPS || 3000);
const ramp = Number(process.env.RAMP_STEPS || 4000);
const wasm = await WebAssembly.compile(fs.readFileSync(path.join(REPO, 'public/wasm/cable_solver.wasm')));
const { world, remote, dt } = createHeadlessWorld(sceneText, {
  lineLayeringEnabled: layeringArg === '1', cableSolverBackend: new WasmPhysicsEngine(wasm),
  kinematicMotors: process.env.KINEMATIC === '1' });
const body = world.query([RigidBodyComponent])[0];
const pos = () => { const p = world.getComponent(body, PositionComponent).pos; return [p.x, p.y, p.z]; };
const zero = Object.fromEntries(Object.keys(steps).map(k => [k, 0]));
for (let i = 0; i < 1000; i++) { remote.commands = [{ type: 'Move', ...zero }]; world.update(dt); }
const home = pos();
const angles = Object.fromEntries(Object.entries(steps).map(([k, v]) => [k, v * STEP_ANGLE_RAD]));
let acc = [0, 0, 0], n = 0;
for (let i = 0; i < ramp + settle; i++) {
  const f = Math.min(1, (i + 1) / ramp);
  remote.commands = [{ type: 'Move', ...Object.fromEntries(Object.entries(angles).map(([k, v]) => [k, v * f])) }];
  world.update(dt);
  if (i >= ramp + settle - 300) { const p = pos(); acc = acc.map((a, j) => a + p[j]); n++; }
}
const fin = acc.map(a => a / n);
console.log(JSON.stringify({ scene: sceneArg, layering: layeringArg === '1', kinematic: process.env.KINEMATIC === '1', steps,
  home_mm: home.map(v => +(v * 1000).toFixed(3)), final_mm: fin.map(v => +(v * 1000).toFixed(3)),
  displacement_mm: fin.map((v, j) => +((v - home[j]) * 1000).toFixed(3)) }));
process.exit(0);
