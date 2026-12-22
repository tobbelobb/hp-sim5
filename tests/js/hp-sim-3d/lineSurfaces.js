// A bed on a floor, for tests of how lines are drawn.
export const bed = { z: 0, halfX: .8, halfY: .8 };
export const surfaces = { floorZ: -.12, bed };
export const v = (x, y, z) => ({ x, y, z });
export const distance = (p, q) => Math.hypot(p.x - q.x, p.y - q.y, p.z - q.z);

// How far the deepest part of a drawn line is inside the bed or the floor. A
// line below the bed top may touch the side of the slab but not enter it.
export function depth(points) {
  let deepest = 0;
  for (let i = 1; i < points.length; ++i) {
    for (let k = 0; k <= 20; ++k) {
      const [x, y, z] = ['x', 'y', 'z'].map(c => points[i-1][c] + (points[i][c] - points[i-1][c]) * k / 20);
      const inward = Math.min(bed.halfX - Math.abs(x), bed.halfY - Math.abs(y));
      deepest = Math.max(deepest, surfaces.floorZ - z, Math.min(inward, bed.z - z));
    }
  }
  return deepest;
}
