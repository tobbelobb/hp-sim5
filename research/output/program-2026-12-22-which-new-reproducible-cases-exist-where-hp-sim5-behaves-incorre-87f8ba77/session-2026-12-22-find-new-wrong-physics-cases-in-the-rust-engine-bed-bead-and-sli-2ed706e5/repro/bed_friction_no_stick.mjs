// Press the HP5 nozzle on the bed, then (a) command a small sideways offset, (b) drag it at constant speed.
// Run: node <this file>     Oracle: Coulomb's law with mu = 0.2. (a) A side force below mu*N moves nothing.
// (b) Steady sliding needs a side force of mu*N, whatever the speed or timestep. Lines supply the side force.
import fs from 'node:fs';
const root = new URL('../../../../../', import.meta.url), load = p => import(new URL(p, root));
const { createHeadlessWorld } = await load('hp-sim-3d/app/headlessWorld.js');
const ecs = await load('src/js/cable_joints_3d/ecs.js');
const { CablePathComponent, CableJointComponent } = await load('src/js/cable_joints_3d/cable_joints_core.js');
const { StepperMotorComponent } = await load('hp-sim-3d/app/hangprinter_stepper_motor.js');
const xyz = v => [v.x, v.y, v.z];

function press(depth, substeps, mu = .2) {
  const { world, dt } = createHeadlessWorld(fs.readFileSync(new URL('public/usd_scenes/hp5.usda', root), 'utf8'),
    { printContact: { material: { bedFriction: mu, friction: mu } }, lineLayeringEnabled: false, physicsSubsteps: substeps });
  const get = (id, T) => world.getComponent(id, T), [tool] = world.getResource('printContact').tools.values();
  const lines = world.query([CablePathComponent]).map(id => {
    const [first, last] = get(id, CablePathComponent).jointEntities.map(j => get(j, CableJointComponent));
    return { spool: first.entityA, last, from: xyz(last.attachmentPointA_world), to: xyz(last.attachmentPointB_world) };
  });
  const span = (l, d) => Math.hypot(...l.to.map((x, k) => x + d[k] - l.from[k]));
  const go = (x, n = 1) => { for (let i = 0; i < n; i++) {
    for (const l of lines) get(l.spool, StepperMotorComponent).commandedAngle = (span(l, [x, 0, z]) - span(l, [0, 0, 0])) / get(l.spool, ecs.RadiusComponent).radius;
    world.update(dt);
  } };
  const side = () => lines.reduce((sum, { last: j }) => {
    const a = xyz(j.attachmentPointA_world), b = xyz(j.attachmentPointB_world), d = a.map((q, k) => q - b[k]);
    return sum + j.constraintForceMagnitude * d[0] / Math.hypot(...d);
  }, 0);
  const tip = () => tool.orientation.transformVector(tool.local).x + tool.position.x;
  let z = 0; for (let i = 1; i <= 250; i++) { z = -depth * i / 250; go(0); } go(0, 250);
  return { go, side, tip, load: () => tool.bedN, dt };
}
let bad = 0;
const report = (control, text, measured, expected, tolerance, unit) => {
  const pass = Math.abs(measured - expected) <= tolerance; if (!pass) bad = Math.max(bad, control ? 2 : 1);
  console.log(`${text}: ${measured.toFixed(3)} ${unit}, expected ${expected.toFixed(3)}, tolerance ${tolerance.toFixed(3)}: ${pass ? 'PASS' : 'FAIL'}`);
};
// Holding 0.05 mm of offset takes about 0.13 N (the lines are about 2500 N/m sideways), 6 % of mu*N here.
for (const substeps of [1, 4, 16]) {
  const p = press(.01, substeps), N = p.load(), x0 = p.tip();
  let peak = 0; for (let i = 1; i <= 1000; i++) { p.go(.00005 * Math.min(1, i / 25)); peak = Math.max(peak, Math.abs(p.side())); }
  report(false, `stick,  ${substeps} substeps, N ${N.toFixed(1)} N, peak side force ${(100 * peak / (.2 * N)).toFixed(0)} % of mu*N, 0.05 mm offset held 2 s, tip slid`, 1e3 * (p.tip() - x0), 0, .005, 'mm');
}
for (const [control, depth, speed, substeps] of [[true, .001, .05, 1], [true, .004, .05, 1], [false, .004, .01, 1], [false, .01, .01, 1], [false, .01, .01, 4], [false, .01, .005, 1]]) {
  const p = press(depth, substeps), n = Math.round(Math.min(.04 / speed, 4) / p.dt); let F = 0, N = 0, k = 0;
  for (let i = 1; i <= n; i++) { p.go(speed * i * p.dt); if (i > n / 2) { F += p.side(); N += p.load(); k++; } }
  report(control, `drag ${control ? 'control' : ''} ${1e3 * speed} mm/s, ${substeps} substeps, N ${(N / k).toFixed(1)} N, mean side force`, F / k, .2 * N / k, .02 * N / k, 'N');
}
process.exit(bad);
