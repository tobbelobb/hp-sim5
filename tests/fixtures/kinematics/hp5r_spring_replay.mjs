// Test-only force and geometry readings. These never enter an Autocal dataset.
import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { WasmPhysicsEngine } from '../../../src/js/cable_joints_3d/wasm_physics_engine.js';
import {
  CableJointComponent, CableLinkComponent, CablePathComponent,
} from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { SceneEntityInfoComponent } from '../../../src/js/cable_joints_3d/ecs.js';
import { computeWorldAttachment, getEntityWorldPosition } from '../../../src/js/cable_joints_3d/rigid_bodies.js';

// Isolate the elastic term under gravity. Keep the actual HP5r routing, masses,
// free mover and drum geometry. The wheels have no tension drop in this case.
const source = fs.readFileSync(new URL('../../../public/usd_scenes/hp5_pulley_reduced.usda', import.meta.url), 'utf8')
  .replaceAll('custom double cablePath:dampingPerUnitLength = 5',
    'custom double cablePath:dampingPerUnitLength = 0\n            custom double cablePath:initialTension = 3');
const backend = new WasmPhysicsEngine(new WebAssembly.Module(
  fs.readFileSync(new URL('../../../public/wasm/cable_solver.wasm', import.meta.url))));

function measure(world, dt) {
  const name = id => world.getComponent(id, SceneEntityInfoComponent).name;
  const corners = world.query([SceneEntityInfoComponent]).filter(id => /^Corner[NS][EW]$/.test(name(id)));
  assert.equal(corners.length, 4);
  const center = () => ['x', 'y', 'z'].map(axis =>
    1000 * corners.reduce((sum, id) => sum + getEntityWorldPosition(world, id)[axis], 0) / corners.length);
  const origin = center();
  const paths = world.query([CablePathComponent]).map(id => {
    const path = world.getComponent(id, CablePathComponent);
    assert.equal(path.dampingPerUnitLength, 0);
    const joints = path.jointEntities.map(j => world.getComponent(j, CableJointComponent));
    const spans = joints.map(j => 1000 * j.attachmentPointA_world.distanceTo(j.attachmentPointB_world));
    return { name: name(id), ea: path.stiffnessPerUnitLength, joints, spans };
  });
  assert.equal(paths.length, 12);

  // The attachment cache records the geometry before projection. Transform
  // its points with the solved bodies to measure stretch at the time of the
  // reported tension. Pinhole and endpoint attachments here are at the centre.
  function solvedPoint(id, point) {
    const link = world.getComponent(id, CableLinkComponent);
    if (!link) {
      assert.match(name(id), /^(Anchor|Pinhole|AttachI)/);
      return getEntityWorldPosition(world, id);
    }
    const offset = point.clone().subtract(link.prevCableAttachmentTimePos);
    const local = link.prevCableAttachmentTimeOrientation.clone().conjugate().transformVector(offset);
    return computeWorldAttachment(world, id, local);
  }

  const frames = [];
  for (let step = 0; step < 32; ++step) {
    world.update(dt);
    const xyz = center().map((value, i) => value - origin[i]);
    const samples = paths.map(({ joints }) => {
      const tension = joints[0].constraintForceMagnitude;
      assert.ok(tension > 0);
      let stretch = 0;
      for (const joint of joints) {
        assert.ok(Math.abs(joint.constraintForceMagnitude - tension) < 1e-8);
        const a = solvedPoint(joint.entityA, joint.attachmentPointA_world);
        const b = solvedPoint(joint.entityB, joint.attachmentPointB_world);
        stretch += 1000 * (a.distanceTo(b) - joint.restLength);
      }
      return { tension, stretch };
    });
    frames.push({ xyz, samples });
  }
  return { paths: paths.map(({ name, ea, spans }) => ({ name, ea, spans })), frames };
}

try {
  const { world, dt } = createHeadlessWorld(source, {
    cableSolverBackend: backend, lineLayeringEnabled: false, kinematicMotors: true,
  });
  process.stdout.write(JSON.stringify(measure(world, dt)));
} finally {
  backend.dispose();
}
