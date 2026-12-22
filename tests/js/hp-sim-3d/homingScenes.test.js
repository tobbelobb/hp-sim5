import fs from 'node:fs';
import path from 'node:path';
import { FOLDER, homingScenes } from '../../../scripts/generate_homing_scenes.mjs';
import { displacedScene, spoolSettings } from '../../../hp-sim-3d/app/scene/moverStart.mjs';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';

const hp3 = fs.readFileSync('public/usd_scenes/hp3.usda', 'utf8');

// Per line: how slack it is, and all the rope it has, in mm
function lines(scene, lineLayeringEnabled) {
  const { world } = createHeadlessWorld(scene, { lineLayeringEnabled, baked: true });
  return world.query([CablePathComponent]).map(id => {
    const { jointEntities, stored } = world.getComponent(id, CablePathComponent);
    const joints = jointEntities.map(joint => world.getComponent(joint, CableJointComponent));
    const slack = joints.reduce((sum, joint) => sum + joint.restLength
      - joint.attachmentPointA_world.distanceTo(joint.attachmentPointB_world), 0);
    const rope = joints.reduce((sum, joint) => sum + joint.restLength, 0) + stored.reduce((sum, value) => sum + value, 0);
    return { slack: slack * 1000, rope: rope * 1000 };
  });
}

test('the committed homing scenes are up to date (scripts/generate_homing_scenes.mjs)', () => {
  for (const [name, scene] of Object.entries(homingScenes())) {
    expect(fs.readFileSync(path.join(FOLDER, name), 'utf8') === scene).toBe(true);
  }
});

test.each([true, false])('lines of one spool start equally slack and keep their rope, layered %s', layered => {
  const before = lines(displacedScene(hp3, { layered }), layered);
  const after = lines(displacedScene(hp3, { shiftMm: [150, -100, 0], slackMm: [30, 12, 20, 8], layered }), layered);
  const slackPerLine = [30, 30, 12, 12, 20, 20, 8, 8, 8];
  expect(after).toHaveLength(slackPerLine.length);
  after.forEach((line, i) => {
    expect(line.slack - before[i].slack).toBeCloseTo(slackPerLine[i], 2);
    expect(line.rope).toBeCloseTo(before[i].rope, 0); // the line leaves a thinner spool elsewhere
  });
});

test('moverMassKg scales the whole mover', () => {
  const mass = scene => [...scene.matchAll(/physics:mass = ([\d.eE+-]+)/g)].reduce((sum, [, value]) => sum + Math.max(0, Number(value)), 0);
  const added = mass(displacedScene(hp3, { moverMassKg: 1.081 })) - mass(displacedScene(hp3));
  expect(added).toBeCloseTo(1, 1);
});

test('spool settings follow from the rope on the spool', () => {
  const { radiusMm, buildup } = spoolSettings(hp3).get('SpoolA');
  expect(radiusMm).toBeCloseTo(Math.sqrt(30 ** 2 + buildup * 1000), 6); // 1 m of rope on a 30 mm core
  expect(spoolSettings(hp3, { layered: false }).get('SpoolA')).toEqual({ radiusMm: 30, buildup: 0 });
});
