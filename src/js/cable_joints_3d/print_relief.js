import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { LINE_RADIUS } from './print_bed.js';

// What has been printed, as lines meet it: the highest material on each cell of
// a grid, taken as solid from there down to the bed. The engine has the same
// grid (print_relief.rs), and finds the lines that bend round it.

export const CELL = .001; // m
const SIDE = 32, TILE = SIDE * CELL, LEAST = 2e-5, WIDTH = .0008;
// Beads farther out (m) or wider than this are mistakes.
const FAR = 16, WIDEST = .05;
const key = (x, y) => (x + 32768) * 65536 + y + 32768;

// The heights at one moment.
export class Heights {
  constructor() {
    this.tiles = new Map();
    this.top = 0;
    this.count = 0; // cells raised so far
    this.minX = this.minY = Infinity;
    this.maxX = this.maxY = -Infinity;
  }

  // Tells whether the cell got higher. What the tool's trembling adds is not
  // worth a new raise.
  raise(i, j, top) {
    const x = Math.floor(i / SIDE), y = Math.floor(j / SIDE), at = key(x, y);
    let tile = this.tiles.get(at);
    if (!tile) {
      this.tiles.set(at, tile = new Float32Array(SIDE * SIDE));
      this.minX = Math.min(this.minX, x * TILE); this.maxX = Math.max(this.maxX, (x + 1) * TILE);
      this.minY = Math.min(this.minY, y * TILE); this.maxY = Math.max(this.maxY, (y + 1) * TILE);
      this.last = null;
    }
    const cell = (j - y * SIDE) * SIDE + i - x * SIDE;
    if (top <= tile[cell] + LEAST) return false;
    tile[cell] = top;
    this.top = Math.max(this.top, tile[cell]);
    this.count += 1;
    return true;
  }

  // Height of the print at a point, 0 where there is none.
  at(x, y) {
    if (!(x > this.minX && x < this.maxX && y > this.minY && y < this.maxY)) return 0;
    const i = Math.floor(x / CELL), j = Math.floor(y / CELL);
    const tx = Math.floor(i / SIDE), ty = Math.floor(j / SIDE), at = key(tx, ty);
    // Points come in along a line, so most are on the same tile as the last one.
    if (at !== this.lastKey || !this.last) {
      this.lastKey = at;
      this.last = this.tiles.get(at) ?? null;
      if (!this.last) return 0;
    }
    return this.last[(j - ty * SIDE) * SIDE + i - tx * SIDE];
  }
}

export class PrintRelief {
  constructor(beads) {
    this.beads = beads; // the extruder's list, which only gets longer
    this.used = 0; // beads taken in so far
    this.now = new Heights();
    // Every raise in order: column, row, height and the bead behind it. From
    // them come the engine's grid and the heights at any time in a replay.
    this.raises = new Float32Array(4 * 1024);
    this.then = null;
  }

  // Counts the raises, so it tells the time in the life of the print.
  get count() { return this.now.count; }

  // Takes in the beads that came since the last call.
  follow() {
    for (; this.used < this.beads.length; ++this.used) {
      const { pos, landedPos, beadHeight, beadWidth = WIDTH } = this.beads[this.used];
      if (landedPos) this._add(landedPos[0], landedPos[1], beadWidth, landedPos[2] + beadHeight / 2);
      else if (Array.isArray(pos)) this._add(pos[0], pos[1], beadWidth, pos[2]);
    }
    return this;
  }

  _add(x, y, width, top) {
    if (!(top > 0 && top < 1e3 && Math.abs(x) < FAR && Math.abs(y) < FAR && width >= 0 && width <= WIDEST)) return;
    // A line is just its centre on this grid, so the bead is wider by its radius.
    const r = width / 2 + LINE_RADIUS, from = Math.floor((y - r) / CELL), to = Math.floor((y + r) / CELL);
    for (let j = from; j <= to; ++j) {
      const dy = Math.max(0, j * CELL - y, y - (j + 1) * CELL), dx = Math.sqrt(Math.max(0, r * r - dy * dy));
      for (let i = Math.floor((x - dx) / CELL), end = Math.floor((x + dx) / CELL); i <= end; ++i) {
        if (this.now.raise(i, j, top)) this._note(i, j, top);
      }
    }
  }

  _note(i, j, top) {
    const at = 4 * (this.count - 1);
    if (at === this.raises.length) {
      const more = new Float32Array(2 * at);
      more.set(this.raises);
      this.raises = more;
    }
    this.raises[at] = i; this.raises[at+1] = j; this.raises[at+2] = top; this.raises[at+3] = this.used;
  }

  // The raises from number `from` on, as column, row and height.
  since(from) {
    const { raises, count } = this, out = new Float64Array(3 * (count - from));
    for (let n = 0, at = 4 * from; n < out.length; n += 3, at += 4) {
      out[n] = raises[at]; out[n+1] = raises[at+1]; out[n+2] = raises[at+2];
    }
    return out;
  }

  // The heights when only the first `beads` were there. Good until the next call.
  after(beads) {
    if (beads >= this.used) return this.now;
    const { raises, count } = this;
    if (!this.then || this.then.beads > beads) Object.assign(this.then = new Heights(), { read: 0 });
    const { then } = this;
    for (; then.read < 4 * count && raises[then.read + 3] < beads; then.read += 4) {
      then.raise(raises[then.read], raises[then.read + 1], raises[then.read + 2]);
    }
    then.beads = beads;
    return then;
  }
}

// Steps on the print that a line slides over. Higher ones stop it. In m
export const CLIMB = .002;

// Whether a point of a line is in the print, by more than a small step.
// `print` is { heights, up }, with how far above the print the line lies.
export function inPrint({ heights, up }, x, y, z) {
  const top = heights.at(x, y);
  return top > 0 && top + up > z + CLIMB;
}

// The same for any part of a polyline of xyz triples.
export function cutsPrint(print, points, count) {
  const { minX, maxX, minY, maxY, top } = print.heights;
  for (let i = 1, k = 0; i < count; ++i, k += 3) {
    const x = points[k], y = points[k+1], z = points[k+2], dx = points[k+3] - x, dy = points[k+4] - y, dz = points[k+5] - z;
    if (Math.min(z, z + dz) > top || Math.max(x, x + dx) < minX || Math.min(x, x + dx) > maxX || Math.max(y, y + dy) < minY || Math.min(y, y + dy) > maxY) continue;
    const n = Math.ceil(Math.hypot(dx, dy) / (2 * CELL)) || 1;
    for (let j = 0; j <= n; ++j) if (inPrint(print, x + dx * j / n, y + dy * j / n, z + dz * j / n)) return true;
  }
  return false;
}

const reliefs = new WeakMap(), nothing = new PrintRelief([]);

// The print in a scene, up to now.
export function printRelief(world) {
  const [id] = world.query([ExtruderComponent]), beads = world.getComponent(id, ExtruderComponent)?.extrusions;
  if (!beads) return nothing;
  if (!(reliefs.get(beads)?.used <= beads.length)) reliefs.set(beads, new PrintRelief(beads));
  return reliefs.get(beads).follow();
}
