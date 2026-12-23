import { bedSize, LINE_RADIUS } from './print_bed.js';

const EDGE = 1e-6;

// What the free spans of lines rest on as they are drawn. Heights are those of
// the centre of a line lying there.
export class LineSurfaces {
  constructor() {
    // `below` is for lines that run beneath the bed.
    const surfaces = () => ({ floorZ: 0, bed: { z: 0, halfX: 0, halfY: 0 }, print: null, below: { floorZ: 0, bed: null } });
    // Where a line lies: as drawn, and as it moves whatever the camera does.
    this.rest = surfaces();
    this.touch = surfaces();
  }

  // `bounds` are those of the loaded part. Lines are drawn at least a pixel or
  // so wide. `lift` lays them that much higher too, or the surface hides half
  // of a line seen from afar. `heights` are those of the print, if lines touch it.
  update(floorZ, bounds, lift = LINE_RADIUS, heights = null) {
    const { x, y } = bedSize(bounds);
    for (const [surfaces, up] of [[this.rest, lift], [this.touch, LINE_RADIUS]]) {
      surfaces.floorZ = surfaces.below.floorZ = floorZ + up;
      surfaces.print = heights?.top ? { heights, up } : null;
      Object.assign(surfaces.bed, { z: up, halfX: x / 2 + up, halfY: y / 2 + up });
    }
  }

  // The surfaces that one span meets. `bends` are the points where the solver
  // bends it over an edge, as flat xyz from end A to end B, if it does.
  around(joint, moving, surfaces, bends) {
    const { floorZ, bed, print } = surfaces;
    // Lines between fixed guides below the surface run around or under the bed.
    const above = joint.attachmentPointA_world.z > 0 || joint.attachmentPointB_world.z > 0
      || moving.has(joint.entityA) || moving.has(joint.entityB);
    if (!above) return surfaces.below;
    // Lines drawn in the plane of the bed, as on a Slideprinter, are really higher.
    const flat = p => p.z < bed.z && Math.abs(p.x) < bed.halfX && Math.abs(p.y) < bed.halfY;
    if (!bends && !(print && (flat(joint.attachmentPointA_world) || flat(joint.attachmentPointB_world)))) return surfaces;
    return { floorZ, bed, print: bends ? print : null, bends: bends && this._raise(bends, surfaces) };
  }

  // The solver bends lines over things as they are touched.
  _raise(bends, { bed }) {
    const { bed: from } = this.touch, up = bed.z - from.z;
    if (!up) return bends;
    return bends.map((value, i) => {
      if (i % 3 === 2) return value + up;
      const half = i % 3 ? from.halfY : from.halfX;
      return Math.abs(value) > half - EDGE ? Math.sign(value) * (i % 3 ? bed.halfY : bed.halfX) : value;
    });
  }
}
