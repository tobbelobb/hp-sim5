// HP5 effector tipped 60 deg onto two frame corners, all lines slack, nozzle 177 mm above the bed.
// Run: node <this file>     Oracle: a frictionless bed pushes only on the corners that touch it and those do not
// move vertically, so it does no work: kinetic + potential energy is constant. Control: same state, nozzle row off.
import fs from 'node:fs';
const root = new URL('../../../../../', import.meta.url), load = p => import(new URL(p, root));
const { createHeadlessWorld } = await load('hp-sim-3d/app/headlessWorld.js');
const ecs = await load('src/js/cable_joints_3d/ecs.js');
const { CablePathComponent, CableJointComponent } = await load('src/js/cable_joints_3d/cable_joints_core.js');

function run(nozzle, substeps, spin) {
  const { world, dt } = createHeadlessWorld(fs.readFileSync(new URL('public/usd_scenes/hp5.usda', root), 'utf8'),
    { printContact: { material: { bedFriction: 0, friction: 0 } }, physicsSubsteps: substeps });
  const get = (id, T) => world.getComponent(id, T), body = world.query([ecs.RigidBodyComponent])[0];
  for (const id of world.query([CablePathComponent]))
    for (const j of get(id, CablePathComponent).jointEntities) get(j, CableJointComponent).restLength += 5;
  const contact = world.getResource('printContact'), [tool] = contact.tools.values();
  const pos = get(body, ecs.PositionComponent).pos, vel = get(body, ecs.VelocityComponent).vel;
  const omega = get(body, ecs.AngularVelocityComponent).omega, quat = get(body, ecs.OrientationComponent).quaternion;
  const m = get(body, ecs.MassComponent).mass, I = get(body, ecs.MomentOfInertiaComponent).inertiaTensor[1][1];
  const half = Math.PI / 6; // tilt about y, a principal axis
  Object.assign(quat, { x: 0, y: Math.sin(half), z: 0, w: Math.cos(half) });
  const corners = [...contact.bedProbes].map(([id, radius]) => ({ radius, arm: quat.transformVector(get(id, ecs.RigidBodyMemberComponent).localPosition) }));
  const low = corners.reduce((a, b) => a.arm.z - a.radius < b.arm.z - b.radius ? a : b);
  Object.assign(pos, { x: 0, y: 0, z: low.radius - low.arm.z });
  Object.assign(omega, { x: 0, y: spin, z: 0 }); Object.assign(vel, { x: 0, y: 0, z: spin * low.arm.x }); // corner at rest vertically
  if (!nozzle) contact.tools.clear();
  const height = () => pos.z + quat.transformVector(tool.local).z, g = 9.82;
  const energy = () => .5 * m * (vel.x ** 2 + vel.y ** 2 + vel.z ** 2) + .5 * I * omega.y ** 2 + m * g * pos.z;
  const before = energy(), kinetic = before - m * g * pos.z, h = height();
  world.update(dt);
  return { lost: (before - energy()) / kinetic, omega: omega.y, h, end: height() };
}
const tolerance = .02; let bad = 0;
for (const nozzle of [false, true]) for (const substeps of [1, 2, 4]) for (const spin of [2, 4]) {
  const r = run(nozzle, substeps, spin), pass = Math.abs(r.lost) <= tolerance;
  if (!pass) bad = Math.max(bad, nozzle ? 1 : 2);
  console.log(`${nozzle ? 'nozzle in air  ' : 'control, no row'} substeps ${substeps} spin ${spin}->${r.omega.toFixed(3)} rad/s, nozzle height ${(1e3 * r.h).toFixed(0)} mm: kinetic energy lost in 2 ms ${(100 * r.lost).toFixed(1)} %, expected 0, tolerance ${100 * tolerance} %: ${pass ? 'PASS' : 'FAIL'}`);
}
process.exit(bad);
