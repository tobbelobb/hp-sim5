import fs from 'node:fs';
import { SCENES } from '../../../machines/catalog.js';
import { createHeadlessWorld } from '../../../hp-sim-3d/app/headlessWorld.js';
import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { CableJointComponent, CablePathComponent } from '../../../src/js/cable_joints_3d/cable_joints_core.js';
import { AngularVelocityComponent, PositionComponent, RigidBodyComponent } from '../../../src/js/cable_joints_3d/ecs.js';

// Slideprinters rest on their spools or attachments with the nozzle 0.05 mm above the bed.
const RESTING_NOZZLE_GAP = .00005;

function home(source, lineLayeringEnabled) {
  const { world } = createHeadlessWorld(source, { lineLayeringEnabled, printContact: true });
  try {
    const components = Type => world.query([Type]).map(id => world.getComponent(id, Type));
    const [tool] = components(ExtruderComponent);
    return {
      tipZ: tool.tipPos.z,
      lengths: components(CablePathComponent).map(path => path.totalRestLength),
      joints: components(CableJointComponent).map(j => [
        j.attachmentPointA_world.clone(),
        j.attachmentPointB_world.clone(),
      ]),
    };
  } finally {
    world.getResource('cableSolverBackend').dispose();
  }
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

test.each(Object.keys(SCENES))('%s clears the bed while homing the nozzle', path => {
  const source = fs.readFileSync(path, 'utf8');
  for (const layered of [false, true]) {
    const { tipZ, lengths, joints } = home(source, layered);
    expect(tipZ).toBeCloseTo(path.includes('slideprinter') ? RESTING_NOZZLE_GAP : 0, 10);
    expect(lengths.length).toBeGreaterThan(0);
    expect(joints.length).toBeGreaterThan(0);
    const clearance = Math.min(...joints.map(bedClearance));
    expect(Number.isFinite(clearance)).toBe(true);
    // Level Slideprinter lines clear the bed by the height of their carriage supports.
    expect(clearance).toBeGreaterThan(.01 - 1e-9);
  }
});

const SLIDEPRINTERS = Object.keys(SCENES).filter(path => path.includes('slideprinter'));

test.each(SLIDEPRINTERS)('%s rests on its corners with the nozzle at the bed', path => {
  const scene = fs.readFileSync(path, 'utf8');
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
