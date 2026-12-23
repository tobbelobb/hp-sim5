jest.mock('three/addons/geometries/RoundedBoxGeometry.js', () => ({ RoundedBoxGeometry: class {} }));
jest.mock('three/addons/utils/BufferGeometryUtils.js', () => ({ mergeGeometries: () => null }));

import { MAX_DRAPE_POINTS } from '../../../src/js/cable_joints_3d/cable_drape.js';
import { LineSurfaces } from '../../../src/js/cable_joints_3d/line_surfaces.js';
import { MovingLines } from '../../../src/js/cable_joints_3d/loose_line.js';
import { Workshop3D } from '../../../src/js/cable_joints_3d/workshop_3d.js';
import { v } from './lineSurfaces.js';

const surfaces = new LineSurfaces(), xyz = new Float64Array(MAX_DRAPE_POINTS * 3);
surfaces.update(-.3);

// Only what drawing a line's span needs: no scene.
function workshop(moving) {
  const shop = Object.create(Workshop3D.prototype);
  Object.assign(shop, {
    render: { _stageMovingMembers: moving, surfaces },
    spanLengths: new Float64Array(MAX_DRAPE_POINTS),
    moving: new MovingLines(), copies: new WeakMap(), fresh: null,
  });
  return shop;
}

function highest(shop, joint) {
  const count = shop.writeSpan(joint, undefined, xyz);
  let top = -Infinity;
  for (let i = 0; i < count; ++i) top = Math.max(top, xyz[i * 3 + 2]);
  return top;
}

// Splitting and merging lines in the solver gives a joint other entities.
test('a span between guides below the bed goes over it once one end moves', () => {
  const fixed = 1, carriage = 2, shop = workshop(new Set([carriage]));
  const joint = { attachmentPointA_world: v(-2, 0, -.05), attachmentPointB_world: v(2, 0, -.05), restLength: 4.01, entityA: 0, entityB: fixed };
  expect(highest(shop, joint)).toBeCloseTo(-.05, 6);
  joint.entityB = carriage;
  expect(highest(shop, joint)).toBeCloseTo(surfaces.rest.bed.z, 3);
  joint.entityB = fixed;
  expect(highest(shop, joint)).toBeCloseTo(-.05, 6);
});

test('a line that the solver bends is drawn over the bed at the height it is drawn at', () => {
  const carriage = 2, shop = workshop(new Set([carriage])), seen = new LineSurfaces(), lift = .003;
  shop.render.surfaces = seen;
  seen.update(-.3, null, lift);
  // The solver's bend, on the edge of the bed as lines touch it.
  const { bed } = seen.touch, bend = [bed.halfX, .1, bed.z];
  const joint = { attachmentPointA_world: v(2, .1, -.2), attachmentPointB_world: v(0, .1, .3), entityA: 0, entityB: carriage };
  joint.restLength = Math.hypot(2 - bend[0], .2 + bend[2]) + Math.hypot(bend[0], .3 - bend[2]);
  for (const slack of [0, .002]) {
    joint.restLength += slack;
    const count = shop.writeSpan(joint, bend, xyz);
    let nearest = Infinity;
    for (let i = 0; i < count; ++i) {
      nearest = Math.min(nearest, Math.hypot(xyz[i*3] - seen.rest.bed.halfX, xyz[i*3+1] - .1, xyz[i*3+2] - lift));
    }
    expect(nearest).toBeLessThan(1e-6);
  }
});
