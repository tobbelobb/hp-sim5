import fs from 'node:fs';
import { BoxGeometry, Group } from 'three';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { WorkshopMounts } from '../../../src/js/cable_joints_3d/workshop_mounts.js';
import { OrientationComponent, PositionComponent, SceneEntityInfoComponent } from '../../../src/js/cable_joints_3d/ecs.js';

test.each(['hp4', 'hp5_pulley_reduced'])('%s keeps both sides of the bearing holder fixed to the frame', machine => {
  const { world } = createHeadlessWorld(fs.readFileSync(`public/usd_scenes/${machine}.usda`, 'utf8'));
  const mounts = new WorkshopMounts(new Group(), new BoxGeometry());
  mounts.update(world, -.5);
  const [[body, mesh]] = mounts.holders;
  const geometry = mesh.geometry;
  expect(geometry.attributes.position.array.every(Number.isFinite)).toBe(true);
  const id = world.query([SceneEntityInfoComponent]).find(id =>
    world.getComponent(id, SceneEntityInfoComponent).tags.includes('Wheel'));
  // An infinitesimal tilt across the plane used to swap the bracket side.
  for (const sign of [-1, 1]) {
    const wheel = world.getComponent(id, OrientationComponent).quaternion;
    wheel.y += sign * 1e-10;
    const frame = world.getComponent(body, OrientationComponent).quaternion;
    frame.x = sign * .1;
    frame.normalize();
    world.getComponent(body, PositionComponent).pos.z = sign * .02;
    mounts.update(world, -.5);
    expect(mounts.holders.get(body).geometry).toBe(geometry);
    expect(mesh.quaternion.x).toBe(frame.x);
    expect(mesh.position.z).toBe(sign * .02);
  }
  mounts.dispose();
  expect(mesh.parent).toBeNull();
});
