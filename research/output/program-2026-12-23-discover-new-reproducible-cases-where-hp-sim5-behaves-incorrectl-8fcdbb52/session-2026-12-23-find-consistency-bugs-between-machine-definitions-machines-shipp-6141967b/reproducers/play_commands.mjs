#!/usr/bin/env node
// Play scheduled firmware commands (scripts/headless_commands.mjs output: one Move per 2 ms step)
// into the production headless world (Wasm solver) and print the effector pose relative to home.
//   node play_commands.mjs <scene.usda> <layering 0|1> <commands.json> [settle_steps] [sample_every]
import fs from 'node:fs';
import path from 'node:path';
globalThis.postMessage = () => {};
globalThis.self = { addEventListener() {}, onmessage: null, postMessage: globalThis.postMessage, console };
const REPO = '/home/torbjorn/repos/hp-sim5';
const { createHeadlessWorld } = await import(path.join(REPO, 'hp-sim-3d/app/headlessWorld.js'));
const { PositionComponent, RigidBodyComponent } = await import(path.join(REPO, 'src/js/cable_joints_3d/ecs.js'));
const { WasmPhysicsEngine } = await import(path.join(REPO, 'src/js/cable_joints_3d/wasm_physics_engine.js'));
const [sceneArg, layeringArg, cmdArg, settleArg, everyArg] = process.argv.slice(2);
const cmds = JSON.parse(fs.readFileSync(cmdArg, 'utf8'));
const wasm = await WebAssembly.compile(fs.readFileSync(path.join(REPO, 'public/wasm/cable_solver.wasm')));
const { world, remote, dt } = createHeadlessWorld(fs.readFileSync(path.resolve(REPO, sceneArg), 'utf8'), {
  lineLayeringEnabled: layeringArg === '1', cableSolverBackend: new WasmPhysicsEngine(wasm), kinematicMotors: process.env.KINEMATIC === '1', physicsSubsteps: process.env.SUBSTEPS ? Number(process.env.SUBSTEPS) : undefined });
if (process.env.MOTOR_STRENGTH) { const { setMotorStrength } = await import(path.join(REPO, 'hp-sim-3d/app/motor-strength.js')); setMotorStrength(world, Number(process.env.MOTOR_STRENGTH)); }
const body = world.query([RigidBodyComponent])[0];
const pos = () => { const p = world.getComponent(body, PositionComponent).pos; return [p.x * 1000, p.y * 1000, p.z * 1000]; };
const axes = Object.keys(cmds.find(c => c.type === 'Move')).filter(k => k !== 'type');
const zero = Object.fromEntries(axes.map(k => [k, 0]));
for (let i = 0; i < 1000; i++) { remote.commands = [{ type: 'Move', ...zero }]; world.update(dt); }
const home = pos();
const every = Number(everyArg || 0);
const samples = [];
let last = cmds[0];
for (let i = 0; i < cmds.length; i++) {
  last = cmds[i]; remote.commands = [last]; world.update(dt);
  if (every && i % every === 0) samples.push([i, ...pos().map((v, j) => +(v - home[j]).toFixed(3))]);
}
const settle = Number(settleArg || 1500);
for (let i = 0; i < settle; i++) { remote.commands = [last]; world.update(dt); }
const fin = pos().map((v, j) => +(v - home[j]).toFixed(3));
const { StepperMotorComponent } = await import(path.join(REPO, 'hp-sim-3d/app/hangprinter_stepper_motor.js'));
const { SpoolStateComponent } = await import(path.join(REPO, 'src/js/cable_joints_3d/ecs.js')).catch(() => ({}));
const missed = {};
for (const id of world.query([StepperMotorComponent])) { const st = world.getComponent(id, StepperMotorComponent); const ax = SpoolStateComponent ? world.getComponent(id, SpoolStateComponent)?.axis : id; missed[ax ?? id] = (missed[ax ?? id] ?? 0) + (st.missedSteps ?? 0); }
console.log(JSON.stringify({ scene: sceneArg, missed_steps: missed, layering: layeringArg === '1', steps: cmds.length, home_mm: home.map(v => +v.toFixed(3)), final_rel_mm: fin, samples }));
process.exit(0);
