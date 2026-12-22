// Torque-free tumbling of a rigid body with the shipped HP5 effector's mass and inertia, no lines, no gravity.
// Run: node <this file>     Oracle: with no external torque the world angular momentum L = R I R^T w and the
// kinetic energy are constant (Euler's equations). Controls: spin about a principal axis, and an isotropic body.
import fs from 'node:fs';
const root = new URL('../../../../../', import.meta.url), load = p => import(new URL(p, root));
const { createHeadlessWorld } = await load('hp-sim-3d/app/headlessWorld.js');
const ecs = await load('src/js/cable_joints_3d/ecs.js');
const { CablePathComponent, CableJointComponent } = await load('src/js/cable_joints_3d/cable_joints_core.js');

function run(spin, substeps, isotropic) {
  const { world, dt } = createHeadlessWorld(fs.readFileSync(new URL('public/usd_scenes/hp5.usda', root), 'utf8'), { physicsSubsteps: substeps });
  const get = (id, T) => world.getComponent(id, T), body = world.query([ecs.RigidBodyComponent])[0];
  world.setResource('gravity', { x: 0, y: 0, z: 0 });
  for (const id of world.query([CablePathComponent]))
    for (const j of get(id, CablePathComponent).jointEntities) get(j, CableJointComponent).restLength += 50; // slack
  const { inertiaTensor: I, invInertiaTensor: inverse } = get(body, ecs.MomentOfInertiaComponent);
  if (isotropic) { I[2][2] = I[0][0]; inverse[2][2] = inverse[0][0]; }
  const w = get(body, ecs.AngularVelocityComponent).omega, q = get(body, ecs.OrientationComponent).quaternion;
  Object.assign(w, { x: spin[0], y: spin[1], z: spin[2] });
  const momentum = () => {
    const local = q.clone().conjugate().transformVector(w.clone());
    local.x *= I[0][0]; local.y *= I[1][1]; local.z *= I[2][2];
    return q.transformVector(local);
  };
  const energy = () => { const L = momentum(); return .5 * (w.x * L.x + w.y * L.y + w.z * L.z); };
  const L0 = momentum().clone(), E0 = energy(); let dL = 0, dE = 0;
  for (let i = 0; i < 1 / dt; i++) {
    world.update(dt);
    const L = momentum();
    dL = Math.max(dL, Math.hypot(L.x - L0.x, L.y - L0.y, L.z - L0.z) / L0.length());
    dE = Math.max(dE, Math.abs(energy() / E0 - 1));
  }
  return { dL, dE };
}
const tolerance = .02; let bad = 0;
for (const [name, spin, substeps, isotropic] of [['control, principal axis', [0, 0, 5], 1, false], ['control, isotropic body', [5, 0, 5], 1, true],
  ['tumbling', [5, 0, 5], 1, false], ['tumbling', [5, 0, 5], 16, false], ['tumbling', [1, 0, 1], 1, false]]) {
  const { dL, dE } = run(spin, substeps, isotropic), pass = dL <= tolerance && dE <= tolerance;
  if (!pass) bad = Math.max(bad, name.startsWith('control') ? 2 : 1);
  console.log(`${name}, spin [${spin}] rad/s, ${substeps} substeps: in 1 s angular momentum changes ${(100 * dL).toFixed(2)} %, energy ${(100 * dE).toFixed(2)} %, expected 0, tolerance ${100 * tolerance} %: ${pass ? 'PASS' : 'FAIL'}`);
}
process.exit(bad);
