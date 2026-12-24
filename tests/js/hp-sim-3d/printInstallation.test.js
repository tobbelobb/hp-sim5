import fs from 'node:fs';
import { SCENES } from '../../../machines/catalog.js';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { printInstallation, RESTING_NOZZLE_GAP } from '../../../hp-sim-3d/app/printInstallation.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { AngularVelocityComponent, PositionComponent, RigidBodyComponent } from '../../../src/js/cable_joints_3d/ecs.js';

function home(source, lineLayeringEnabled) {
  const { world } = createHeadlessWorld(source, { lineLayeringEnabled, printContact: true });
  const components = Type => world.query([Type]).map(id => world.getComponent(id, Type));
  const [tool] = components(ExtruderComponent);
  return {
    tool,
    lengths: components(CablePathComponent).map(path => path.totalRestLength),
    joints: components(CableJointComponent).map(j => [j.attachmentPointA_world, j.attachmentPointB_world]),
  };
}

// Bound the downward slope over the workshop bed for any level pose
// within ±600 mm. Move the high end away from the guide along both axes.
function bedClearance([a, b]) {
  const [guide, high] = a.z < b.z ? [a, b] : [b, a];
  // A spool-to-guide span can lie entirely outside the bed.
  let fraction = 1;
  for (const axis of ['x', 'y']) {
    const far = Math.abs(guide[axis]);
    if (far <= .8) continue;
    const start = Math.sign(guide[axis]) * high[axis] - .6;
    if (start > .8) return Infinity;
    fraction = Math.min(fraction, (.8 - start) / (far - start));
  }
  return high.z + fraction * (guide.z - high.z);
}

test.each(Object.keys(SCENES))('%s clears the bed while retaining cable geometry and tip home', path => {
  const source = fs.readFileSync(path, 'utf8');
  const raised = printInstallation(path.split('/').pop(), source);
  for (const layered of [false, true]) {
    const before = home(source, layered);
    const after = home(raised, layered);
    const lift = after.tool.coldEndPos.z - before.tool.coldEndPos.z;
    expect(after.tool.tipPos.z).toBeCloseTo(path.includes('slideprinter') ? RESTING_NOZZLE_GAP : 0, 10);
    expect(after.lengths.length).toBeGreaterThan(0);
    expect(after.lengths).toHaveLength(before.lengths.length);
    after.lengths.forEach((value, i) => expect(value).toBeCloseTo(before.lengths[i], 10));
    expect(after.joints).toHaveLength(before.joints.length);
    after.joints.forEach((ends, i) => ends.forEach((point, j) => {
      const original = before.joints[i][j];
      expect(point.x).toBeCloseTo(original.x, 10);
      expect(point.y).toBeCloseTo(original.y, 10);
      expect(point.z).toBeCloseTo(original.z + lift, 10);
    }));
    const clearance = Math.min(...after.joints.map(bedClearance));
    expect(Number.isFinite(clearance)).toBe(true);
    // Level Slideprinter lines clear the bed by the height of their carriage supports.
    expect(clearance).toBeGreaterThan(.01 - 1e-9);
  }
});

const SLIDEPRINTERS = Object.keys(SCENES).filter(path => path.includes('slideprinter'));

test.each(SLIDEPRINTERS)('%s rests on its corners with the nozzle at the bed', path => {
  const scene = printInstallation(path.split('/').pop(), fs.readFileSync(path, 'utf8'));
  const { world, dt } = createHeadlessWorld(scene, { printContact: true });
  try {
    const contact = world.getResource('printContact');
    const [, tool] = [...contact.tools.entries()][0];
    const pose = () => {
      const tip = tool.orientation.transformVector(tool.local).add(tool.position);
      const tilt = 2 * Math.asin(Math.min(1, Math.hypot(tool.orientation.x, tool.orientation.y)));
      const lowest = Math.min(...[...contact.bedProbes].map(([id, radius]) => world.getComponent(id, PositionComponent).pos.z - radius));
      return { tip: tip.z, tilt, lowest };
    };
    expect(contact.bedProbes.size).toBeGreaterThanOrEqual(3);
    const members = new Set(world.getComponent(tool.body, RigidBodyComponent).members);
    expect([...contact.bedProbes.keys()].every(id => members.has(id))).toBe(true);
    for (let i = 0; i < 100; i++) world.update(dt);
    // A nudge that once rocked the carriage on its nozzle by several degrees.
    world.getComponent(tool.body, AngularVelocityComponent).omega.x += 3;
    for (let i = 0; i < 400; i++) world.update(dt);
    const { tip, tilt, lowest } = pose();
    // Attached members sag a few hundredths of a millimetre within the frame under load.
    expect(Math.abs(lowest)).toBeLessThan(1e-4);
    expect(tip).toBeCloseTo(RESTING_NOZZLE_GAP, 5);
    expect(tilt).toBeLessThan(1e-3);
  } finally {
    world.getResource('cableSolverBackend').dispose();
  }
});
