import { ExtruderComponent } from '../../../hp-sim-3d/app/hangprinter_extruder.js';
import { LINE_RADIUS } from './print_bed.js';

// What has been printed, as lines meet it: the highest material on each cell of
// a grid, taken as solid from there down to the bed. The engine has the same
// grid (print_relief.rs), and finds the lines that bend round it.

export const CELL = .001; // m
const SIDE = 32, TILE = SIDE * CELL, LEAST = 2e-5, WIDTH = .0008;
// Beads farther out (m), higher or wider than this are mistakes.
const FAR = 16, TALLEST = 1e3, WIDEST = .05;
const key = (x, y) => (x + 32768) * 65536 + y + 32768;

const topOf = ({ pos, landedPos, beadHeight }) => (landedPos ? landedPos[2] + beadHeight / 2 : pos[2]);
const sound = (x, y, top) => top > 0 && top < TALLEST && Math.abs(x) < FAR && Math.abs(y) < FAR;

// The heights at one moment.
export class Heights {
  constructor() {
    this.tiles = new Map();
    this.last = undefined; // the tile at lastX, lastY
    this.lastX = this.lastY = NaN;
    this.top = 0;
    this.count = 0; // cells raised so far
    this.minX = this.minY = Infinity;
    this.maxX = this.maxY = -Infinity;
  }

  // Tells whether the cell got higher. What the tool's trembling adds is not
  // worth a new raise.
  raise(i, j, top, least = LEAST) {
    const x = Math.floor(i / SIDE), y = Math.floor(j / SIDE);
    let tile = this._tile(x, y);
    if (!tile) {
      this.tiles.set(key(x, y), this.last = tile = new Float32Array(SIDE * SIDE));
      this.minX = Math.min(this.minX, x * TILE); this.maxX = Math.max(this.maxX, (x + 1) * TILE);
      this.minY = Math.min(this.minY, y * TILE); this.maxY = Math.max(this.maxY, (y + 1) * TILE);
    }
    const cell = (j - y * SIDE) * SIDE + i - x * SIDE;
    if (top <= tile[cell] + least) return false;
    this.was = tile[cell];
    tile[cell] = top;
    this.top = Math.max(this.top, tile[cell]);
    this.count += 1;
    return true;
  }

  // Takes a raise back, given the heights before it, there and of it all.
  lower(i, j, was, top) {
    const x = Math.floor(i / SIDE), y = Math.floor(j / SIDE);
    this._tile(x, y)[(j - y * SIDE) * SIDE + i - x * SIDE] = was;
    this.top = top;
    this.count -= 1;
  }

  // Height of the print at a point, 0 where there is none.
  at(x, y) {
    if (!(x > this.minX && x < this.maxX && y > this.minY && y < this.maxY)) return 0;
    const i = Math.floor(x / CELL), j = Math.floor(y / CELL);
    const tx = Math.floor(i / SIDE), ty = Math.floor(j / SIDE), tile = this._tile(tx, ty);
    return tile ? tile[(j - ty * SIDE) * SIDE + i - tx * SIDE] : 0;
  }

  // Beads and points come in along lines, so most are on the last one's tile.
  _tile(x, y) {
    if (x !== this.lastX || y !== this.lastY) {
      this.lastX = x;
      this.lastY = y;
      this.last = this.tiles.get(key(x, y));
    }
    return this.last;
  }
}

export class PrintRelief {
  constructor(beads) {
    this.beads = beads; // the extruder's list
    this.used = 0; // how many of them have been taken in
    this.seen = 0; // and how many `glance` has seen
    // Where their centres are: from x and y, to x and y, and the highest top
    this.bounds = new Float64Array([Infinity, Infinity, -Infinity, -Infinity, 0]);
    this.now = new Heights();
    // Every raise in order: column, row, height and the bead behind it. From
    // them come the engine's grid and the heights at any time in a replay.
    this.raises = new Float32Array(4 * 1024);
    this.then = null;
  }

  // Counts the raises, so it tells the time in the life of the print.
  get count() { return this.now.count; }

  // Whether the extruder has started on a new print.
  get replaced() { return Boolean(this.extruder) && this.extruder.extrusions !== this.beads; }

  // Takes in the beads that came since the last call. A long run may empty the
  // list now and then to save memory, after a call. The print stays.
  follow() {
    this.glance();
    const { beads } = this;
    if (beads[this.used - 1] !== this.lastUsed) {
      this.used = 0;
      this.emptied = true;
    }
    for (; this.used < beads.length; ++this.used) {
      const bead = beads[this.used], at = bead.landedPos ?? bead.pos;
      this._add(at[0], at[1], bead.beadWidth ?? WIDTH, topOf(bead));
    }
    this.lastUsed = beads[this.used - 1];
    return this;
  }

  // Only tells where the beads are, which is far faster.
  glance() {
    const { beads, bounds } = this;
    if (beads[this.seen - 1] !== this.lastSeen) this.seen = 0;
    for (; this.seen < beads.length; ++this.seen) {
      const bead = beads[this.seen], at = bead.landedPos ?? bead.pos, x = at[0], y = at[1], top = topOf(bead);
      if (!sound(x, y, top)) continue;
      if (x < bounds[0]) bounds[0] = x;
      if (y < bounds[1]) bounds[1] = y;
      if (x > bounds[2]) bounds[2] = x;
      if (y > bounds[3]) bounds[3] = y;
      if (top > bounds[4]) bounds[4] = top;
    }
    this.lastSeen = beads[this.seen - 1];
    return bounds;
  }

  _add(x, y, width, top) {
    if (!(sound(x, y, top) && width >= 0 && width <= WIDEST)) return;
    // A line is just its centre on this grid, so the bead is wider by its radius.
    const r = width / 2 + LINE_RADIUS, from = Math.floor((y - r) / CELL), to = Math.floor((y + r) / CELL);
    for (let j = from; j <= to; ++j) {
      const dy = Math.max(0, j * CELL - y, y - (j + 1) * CELL), dx = Math.sqrt(Math.max(0, r * r - dy * dy));
      for (let i = Math.floor((x - dx) / CELL), end = Math.floor((x + dx) / CELL); i <= end; ++i) {
        if (this.now.raise(i, j, top)) this._note(i, j, top);
      }
    }
  }

  // Takes in the raises of another print, however small.
  _take(cells) {
    for (let i = 0; i < cells.length; i += 3) if (this.now.raise(cells[i], cells[i+1], cells[i+2], 0)) this._note(cells[i], cells[i+1], cells[i+2]);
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

  // The raises from number `from` up to `to`, as column, row and height.
  since(from, to = this.count) {
    const { raises } = this, out = new Float64Array(3 * (to - from));
    for (let n = 0, at = 4 * from; n < out.length; n += 3, at += 4) {
      out[n] = raises[at]; out[n+1] = raises[at+1]; out[n+2] = raises[at+2];
    }
    return out;
  }

  // The heights when only the first `beads` were there. Good until the next call.
  after(beads) {
    if (beads >= this.used) return this.now;
    const { raises, count } = this;
    // What each raise replaced, so that a replay can go back step by step.
    const then = this.then ??= Object.assign(new Heights(), { before: new Float32Array(0) });
    if (then.before.length < 2 * count) {
      const more = new Float32Array(raises.length / 2);
      more.set(then.before);
      then.before = more;
    }
    const { before } = then;
    for (let n = then.count - 1; n >= 0 && raises[4*n+3] >= beads; --n) then.lower(raises[4*n], raises[4*n+1], before[2*n], before[2*n+1]);
    for (let n = then.count; n < count && raises[4*n+3] < beads; ++n) {
      before[2*n+1] = then.top;
      then.raise(raises[4*n], raises[4*n+1], raises[4*n+2], -1);
      before[2*n] = then.was;
    }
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

// The highest of these raises for each cell, as column, row and height.
export function highest(raises) {
  const cells = new Map();
  for (let i = 0; i < raises.length; i += 3) cells.set(key(raises[i], raises[i+1]), [raises[i], raises[i+1], raises[i+2]]);
  return [...cells.values()].flat();
}

// What a checkpoint holds of a print: the cells the solver had, the rest of them,
// how many raises these come from, and `bounds`.
export function savePrint(relief, count) {
  return { sent: highest(relief.since(0, count)), rest: highest(relief.since(count)), counts: [count, relief.count], bounds: relief.bounds[4] > 0 ? [...relief.bounds] : null };
}
export function isPrint({ sent, rest, counts, bounds }) {
  const finite = list => Array.isArray(list) && list.every(Number.isFinite), high = top => top > 0 && top < TALLEST;
  const cells = list => finite(list) && list.length % 3 === 0
    && list.every((value, i) => (i % 3 === 2 ? high(value) : Number.isInteger(value) && Math.abs(value) < 16384)); // as in the engine
  if (!cells(sent) || !cells(rest) || !finite(counts) || counts.length !== 2 || !counts.every(Number.isInteger) || counts[0] < 0 || counts[1] < counts[0]) return false;
  if (bounds === null) return sent.length + rest.length === 0;
  return finite(bounds) && bounds.length === 5 && bounds[0] <= bounds[2] && bounds[1] <= bounds[3] && high(bounds[4]);
}
// Gives a scene the print of a checkpoint, under the beads that it has itself.
// `count` tells how many of its raises the solver had.
export function restorePrint(world, { sent, rest, counts: [count, total], bounds }) {
  const own = printRelief(world), { beads, extruder } = own;
  if (!extruder) return { relief: own, count: 0 };
  // The scene that it was saved from also knows which bead raised what. What it
  // printed later is still there if the beads are.
  const same = (list, from, to) => String(highest(own.since(from, to))) === String(list);
  if (!own.restored && (own.emptied ? own.count === total : own.count >= total) && same(sent, 0, count) && same(rest, count, total)) return { relief: own, count };
  const relief = Object.assign(new PrintRelief(beads), { extruder, restored: true });
  relief._take(sent);
  const had = relief.count;
  relief._take(rest);
  if (bounds) relief.bounds.set(bounds);
  reliefs.set(beads, relief);
  return { relief, count: had };
}

// The print in a scene, up to now.
export const printRelief = world => printOn(world).follow();
// The same, still without the beads that came since the last look.
export function printOn(world) {
  const [id] = world.query([ExtruderComponent]), extruder = world.getComponent(id, ExtruderComponent), beads = extruder?.extrusions;
  if (!beads) return nothing;
  if (!reliefs.has(beads)) reliefs.set(beads, Object.assign(new PrintRelief(beads), { extruder }));
  return reliefs.get(beads);
}
