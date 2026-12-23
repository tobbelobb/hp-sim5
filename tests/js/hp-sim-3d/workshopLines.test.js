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
