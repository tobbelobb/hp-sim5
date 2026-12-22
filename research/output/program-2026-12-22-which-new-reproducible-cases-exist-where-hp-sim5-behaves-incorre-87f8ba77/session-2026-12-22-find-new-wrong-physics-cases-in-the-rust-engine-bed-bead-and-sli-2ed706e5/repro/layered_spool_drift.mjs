// The effector must return to the same place after every identical closed loop of motor commands.
// Run: node <this file> [circles=160]     Oracle: with line layering a drum holds S(theta) of line,
// a function of its angle only, so equal commands give equal poses. Control: same path, layering off.
import fs from 'node:fs';
const root = new URL('../../../../../', import.meta.url), load = p => import(new URL(p, root));
const { createHeadlessWorld } = await load('hp-sim-3d/app/headlessWorld.js');
const ecs = await load('src/js/cable_joints_3d/ecs.js');
const { CablePathComponent, CableJointComponent } = await load('src/js/cable_joints_3d/cable_joints_core.js');
const { StepperMotorComponent } = await load('hp-sim-3d/app/hangprinter_stepper_motor.js');
const circles = Number(process.argv[2] ?? 160), R = .3, Z = .3, speed = .6, TAU = 2 * Math.PI;

// Drum angle for a stored length. Used only to choose motor commands; the oracle does not depend on it.
function theta(s, b, h) {
  for (let n = 0, t = 0; ; n++, t += TAU) {
    const r = b + h + 2 * h * n, ramp = h ? b * (Math.PI / 30) / (r + h) : 0, flat = r * (TAU - ramp);
    if (s <= flat) return t + s / r;
    s -= flat;
    if (s <= ramp * (r + h)) return t + TAU - ramp + s / (r + h);
    s -= ramp * (r + h);
  }
}
function run(layering) {
  const { world, dt } = createHeadlessWorld(fs.readFileSync(new URL('public/usd_scenes/hp5.usda', root), 'utf8'), { lineLayeringEnabled: layering });
  const get = (id, T) => world.getComponent(id, T), body = world.query([ecs.RigidBodyComponent])[0];
  const pos = get(body, ecs.PositionComponent).pos, xyz = v => [v.x, v.y, v.z];
  const lines = world.query([CablePathComponent]).map(id => {
    const path = get(id, CablePathComponent), [first, last] = path.jointEntities.map(j => get(j, CableJointComponent));
    return { spool: first.entityA, stored: path.stored[0], h: layering ? path.cableHalfWidth : 0,
      from: xyz(last.attachmentPointA_world), to: xyz(last.attachmentPointB_world) };
  }).filter((l, i, all) => all.findIndex(o => o.spool === l.spool) === i);
  const span = (l, d) => Math.hypot(...l.to.map((x, k) => x + d[k] - l.from[k]));
  const go = d => {
    for (const l of lines) {
      const b = get(l.spool, ecs.RadiusComponent).radius;
      get(l.spool, StepperMotorComponent).commandedAngle = theta(l.stored, b, l.h) - theta(l.stored - span(l, d) + span(l, [0, 0, 0]), b, l.h);
    }
    world.update(dt);
  };
  for (let i = 1; i <= 1000; i++) go([R * i / 1000, 0, Z * i / 1000]);
  const circle = Math.round(TAU * R / speed / dt), at = () => { for (let i = 0; i < 100; i++) go([R, 0, Z]); return xyz(pos); };
  for (let i = 1; i <= circle; i++) go([R * Math.cos(TAU * i / circle), R * Math.sin(TAU * i / circle), Z]);
  const start = at(); // after one conditioning circle
  let previous = start, worst = 0, jump = 0;
  for (let c = 1; c <= circles; c++) {
    for (let i = 1; i <= circle; i++) go([R * Math.cos(TAU * i / circle), R * Math.sin(TAU * i / circle), Z]);
    const now = at(), gap = p => 1e3 * Math.hypot(...now.map((x, k) => x - p[k]));
    worst = Math.max(worst, gap(start)); jump = Math.max(jump, gap(previous)); previous = now;
    if (c === 1 || c % 20 === 0) console.log(`  layering ${layering}  circle ${c} (${(c * TAU * R).toFixed(0)} m): return error ${gap(start).toFixed(4)} mm`);
  }
  const missed = lines.reduce((n, l) => n + get(l.spool, StepperMotorComponent).missedSteps, 0);
  return { worst, jump, missed };
}
const tolerance = .05, control = run(false), layered = run(true);
for (const [name, r] of [['control, no layering', control], ['line layering', layered]])
  console.log(`${name}: worst return error ${r.worst.toFixed(4)} mm, largest change in one circle ${r.jump.toFixed(4)} mm, expected 0, tolerance ${tolerance} mm, missed steps ${r.missed}: ${r.worst <= tolerance ? 'PASS' : 'FAIL'}`);
process.exit(control.worst > tolerance ? 2 : layered.worst > tolerance ? 1 : 0);
