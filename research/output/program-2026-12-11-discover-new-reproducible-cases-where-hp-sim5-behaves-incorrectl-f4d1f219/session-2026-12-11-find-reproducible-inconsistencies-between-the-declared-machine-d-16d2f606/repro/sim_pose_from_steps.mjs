#!/usr/bin/env node
// Drive a catalogue scene to fixed motor step totals and report the settled effector pose.
// Steps are converted with the firmware players' 1/16-microstep angle (2*pi/3200), exactly what
// RrfCanPlayer and KlipperMcuCommandPlayer post to RemoteSpoolSystem as {type:'Move', A, B, ...}.
//   node sim_pose_from_steps.mjs <scene.usda> <layering 0|1> '<json {"A":steps,...}>' [settle_steps]
// Prints one JSON line. Uses this worktree's native addon via createHeadlessWorld.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

globalThis.postMessage = () => {};
globalThis.self = { addEventListener() {}, onmessage: null, postMessage: globalThis.postMessage, console };

const HERE = path.dirname(fileURLToPath(import.meta.url));
const REPO = path.resolve(HERE, '../../../../..');
const { createHeadlessWorld } = await import(path.join(REPO, 'hp-sim-3d/app/headlessWorld.js'));
const { PositionComponent, RigidBodyComponent } = await import(path.join(REPO, 'src/js/cable_joints_3d/ecs.js'));
const STEP_ANGLE_RAD = (2 * Math.PI) / (200 * 16);

const [sceneArg, layeringArg, stepsArg, settleArg] = process.argv.slice(2);
const sceneText = fs.readFileSync(path.resolve(REPO, sceneArg), 'utf8');
const steps = JSON.parse(stepsArg);
const settle = Number(settleArg || 3000);
const { world, remote, dt } = createHeadlessWorld(sceneText, { lineLayeringEnabled: layeringArg === '1' });
const bodies = world.query([RigidBodyComponent]);
const body = bodies[0];
const pos = () => { const p = world.getComponent(body, PositionComponent).pos; return [p.x, p.y, p.z]; };
// Settle at the authored home first (zero command), then apply the totals as one target.
for (let i = 0; i < 1000; i++) { remote.commands = [{ type: 'Move', ...Object.fromEntries(Object.keys(steps).map(k => [k, 0])) }]; world.update(dt); }
const home = pos();
const angles = Object.fromEntries(Object.entries(steps).map(([k, v]) => [k, v * STEP_ANGLE_RAD]));
// Ramp the target over 2 s so the stepper model can follow, then hold.
const ramp = Number(process.env.RAMP_STEPS || 1000);
let acc = [0, 0, 0], n = 0;
for (let i = 0; i < ramp + settle; i++) {
  const f = Math.min(1, (i + 1) / ramp);
  remote.commands = [{ type: 'Move', ...Object.fromEntries(Object.entries(angles).map(([k, v]) => [k, v * f])) }];
  world.update(dt);
  if (i >= ramp + settle - 300) { const p = pos(); acc = acc.map((a, j) => a + p[j]); n++; }
}
const fin = acc.map(a => a / n);
console.log(JSON.stringify({ scene: sceneArg, layering: layeringArg === '1', steps, n_bodies: bodies.length,
  home_mm: home.map(v => +(v * 1000).toFixed(3)), final_mm: fin.map(v => +(v * 1000).toFixed(3)),
  displacement_mm: fin.map((v, j) => +((v - home[j]) * 1000).toFixed(3)) }));
process.exit(0);
