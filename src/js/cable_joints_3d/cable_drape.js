import { CELL } from './print_relief.js';

// Rendered shape of a tight or nearly tight line that may rest on the print, the
// bed and the floor. Pure math on the current state. A line with length to spare
// also depends on where it lay before: see loose_line.js. Where the solver bends
// a line over an edge it is drawn through that point. Else this only shows where
// the length that the solver reports would lie.
//
// In the vertical plane through both ends, a hanging line is a catenary with
// one parameter a = horizontal tension / weight per length. Without friction, a
// is the same all along the line. Lying on a surface and bending over the bed's
// edge leave it unchanged. So the shape is a hull of catenaries over the
// obstacles, and its length falls steadily as a grows. Search for a.

export const MAX_DRAPE_POINTS = 640;

// Tauter than this looks straight: 0.1 mm of sag over 3 m.
const TAUT = 1e4;
// Friction and stiffness keep a real line from dropping straight down.
const LIMP = .06;
const BISECTIONS = 40;
const CLOSE = 1e-4, NEAR = 1e-7; // share of the spare length, and m
// m. Less slack than this is rounding: 1 µm of sag over 3 m. A search cannot find it.
const ROUNDING = 1e-12;
const RADIANS_PER_SEGMENT = .04;
const MISS = 3e-4; // m between the curve and what is drawn. More, and sag comes and goes in jumps.
const MAX_ARC_SEGMENTS = 24;
const EPSILON = 1e-9, GRAZE = 1e-7;
// Steps on the print lower than this are taken as level.
const LEVEL = 3e-4;

// A line that the solver bends has one leg on each side of every bend, each in
// its own vertical plane. They share a, as they hang at the same tension. The
// first legCount are in use.
const legs = [];
let legCount = 0, leg = null;
// The current layout, from start to end. An arc has its lowest point at
// (centre, low). A run lies flat on the bed or the floor.
const pieces = [];
let used = 0, total = 0, resting = 0;

function addPiece(run, s0, s1, centre, low, a) {
  const p = pieces[used] ??= {};
  ++used;
  p.leg = leg; p.run = run; p.s0 = s0; p.s1 = s1; p.centre = centre; p.low = low; p.a = a;
  if (run) {
    resting += 1;
    total += s1 - s0;
  } else {
    total += arcLength(s0, s1, centre, a);
  }
}

// The length of the catenary with its lowest point at `centre` between s0 and
// s1, without the cancellation of a sinh(u1) - a sinh(u0) on steep arcs.
function arcLength(s0, s1, centre, a) {
  return 2 * a * Math.cosh((s0 + s1 - 2 * centre) / (2 * a)) * Math.sinh((s1 - s0) / (2 * a));
}

// Between two points, over the corners `first` to `last` of the ground.
function layOut(s0, z0, s1, z1, a, corners, first, last) {
  const width = Math.max(s1 - s0, EPSILON);
  const rise = z1 - z0;
  const centre = (s0 + s1) / 2 - a * Math.asinh(rise / (2 * a * Math.sinh(width / (2 * a))));
  const low = z0 - a * (Math.cosh((s0 - centre) / a) - 1);

  let split = -1, deepest = EPSILON, under = first;
  for (let i = first; i < last; ++i) {
    const { s, z } = corners[i];
    if (s < centre) under = i + 1;
    if (z < low || s <= s0 + EPSILON || s >= s1 - EPSILON) continue;
    const depth = z - low - a * (Math.cosh((s - centre) / a) - 1);
    if (depth > deepest) { deepest = depth; split = i; }
  }
  if (split >= 0) {
    const { s, z } = corners[split];
    layOut(s0, z0, s, z, a, corners, first, split);
    layOut(s, z, s1, z1, a, corners, split + 1, last);
    return;
  }

  const surface = corners[under].before;
  if (centre >= s0 && centre <= s1 && low < surface) {
    const land = s0 + a * Math.acosh(1 + Math.max(0, z0 - surface) / a);
    const lift = Math.max(land, s1 - a * Math.acosh(1 + Math.max(0, z1 - surface) / a));
    addPiece(false, s0, land, land, surface, a);
    addPiece(true, land, lift, 0, surface, a);
    addPiece(false, lift, s1, lift, surface, a);
  } else {
    addPiece(false, s0, s1, centre, low, a);
  }
}

function tryLayout(a) {
  used = total = resting = 0;
  for (let i = 0; i < legCount; ++i) {
    leg = legs[i];
    layOut(0, leg.z0, leg.width, leg.z1, a, leg.corners, 0, leg.cornerCount - 1);
  }
  return total;
}

// Where the last plane that crossed a box did so
let enter = 0, leave = 0;
function clip(from, along, min, max) {
  if (Math.abs(along) < EPSILON) {
    if (from <= min || from >= max) enter = Infinity;
    return;
  }
  const p = (min - from) / along, q = (max - from) / along;
  enter = Math.max(enter, Math.min(p, q));
  leave = Math.min(leave, Math.max(p, q));
}

// Whether the vertical plane from (x, y) along (ux, uy) crosses a box that stands
// between two corners.
function cross(x, y, ux, uy, width, minX, minY, maxX, maxY) {
  enter = -Infinity; leave = Infinity;
  clip(x, ux, minX, maxX);
  clip(y, uy, minY, maxY);
  // A bend sits on the face of the bed, give or take a rounding error.
  return enter < leave && leave > GRAZE && enter < width - GRAZE;
}

const NONE = [];
// What is printed below the line, as level steps. They are never higher than the
// straight line: the solver keeps that out of the print, and knows on which side
// it goes round. The line sags at most `sag`.
function crossPrint({ x, y }, ux, uy, width, z0, z1, { heights, up }, sag) {
  if (!cross(x, y, ux, uy, width, heights.minX, heights.minY, heights.maxX, heights.maxY)) return NONE;
  const from = Math.max(0, enter), to = Math.min(width, leave), chord = s => z0 + (z1 - z0) * s / width;
  if (Math.min(chord(from), chord(to)) > heights.top + up + sag) return NONE;
  const steps = [];
  let step = null;
  const close = () => {
    if (step) step.z = Math.min(step.z, chord(Math.max(0, step.enter)), chord(Math.min(width, step.leave)));
    step = null;
  };
  const n = Math.ceil((to - from) / (2 * CELL)), size = (to - from) / n;
  for (let i = 0; i < n; ++i) {
    const s = from + (i + .5) * size, top = heights.at(x + ux * s, y + uy * s);
    if (!top) { close(); continue; }
    if (!step || Math.abs(top + up - step.z) > LEVEL) {
      close();
      steps.push(step = { enter: s - size / 2, leave: 0, z: top + up });
    }
    step.z = Math.max(step.z, top + up);
    step.leave = s + size / 2;
  }
  close();
  return steps;
}

// The ground turns to another height at s. Corners are in order along the leg.
function turn(leg, s, to) {
  if (to === leg.height) return;
  const corner = leg.corners[leg.cornerCount++] ??= { s: 0, z: 0, before: 0 };
  corner.s = s; corner.z = Math.max(leg.height, to); corner.before = leg.height;
  leg.height = to;
}

const base = (leg, s) => (s >= leg.enter && s < leg.leave ? leg.bedZ : leg.floorZ);
function passBed(leg, from, to) {
  if (leg.enter > from && leg.enter < to) turn(leg, leg.enter, base(leg, leg.enter));
  if (leg.leave > from && leg.leave < to) turn(leg, leg.leave, base(leg, leg.leave));
}

// The corners of the ground along a leg. Each has the height of the ground just
// before it. The last one is only there to tell that of the end.
function outline(leg, steps) {
  leg.cornerCount = 0;
  leg.height = leg.floorZ;
  let from = -Infinity;
  for (const { enter, leave, z } of steps) {
    if (enter > from + EPSILON) {
      if (from > -Infinity) turn(leg, from, base(leg, from));
      passBed(leg, from, enter);
    }
    turn(leg, enter, Math.max(z, base(leg, enter)));
    from = leave;
  }
  if (from > -Infinity) turn(leg, from, base(leg, from));
  passBed(leg, from, Infinity);
  turn(leg, Infinity, -Infinity);
}

// Adds the leg between two points, in the vertical plane through both. An end
// inside the bed or the floor starts from the surface above it. Returns the
// length that takes. `spare` is the length beyond straight legs.
function addLeg(start, end, { floorZ, bed, print }, spare) {
  const dx = end.x - start.x, dy = end.y - start.y;
  const flat = Math.hypot(dx, dy);
  const ux = flat > EPSILON ? dx / flat : 1, uy = flat > EPSILON ? dy / flat : 0;
  const width = Math.max(flat, 1e-6);
  const next = legs[legCount++] ??= {
    start: null, end: null, ux: 1, uy: 0, width: 0, z0: 0, z1: 0,
    floorZ: 0, bedZ: 0, enter: 0, leave: 0, corners: [], cornerCount: 0, height: 0,
  };
  const onBed = bed && cross(start.x, start.y, ux, uy, width, -bed.halfX, -bed.halfY, bed.halfX, bed.halfY);
  next.floorZ = floorZ; next.bedZ = bed?.z ?? floorZ;
  next.enter = onBed ? enter : Infinity; next.leave = onBed ? leave : -Infinity;
  next.start = start; next.end = end; next.ux = ux; next.uy = uy; next.width = width;
  const z0 = next.z0 = Math.max(start.z, next.enter <= 0 ? next.bedZ : floorZ);
  const z1 = next.z1 = Math.max(end.z, next.leave >= width ? next.bedZ : floorZ);
  let steps = NONE;
  if (print) {
    // The line stays inside an ellipse with its ends as the foci. This is how far
    // that reaches straight down.
    const chord = Math.hypot(width, z1 - z0), long = (chord + spare) / 2, short = Math.sqrt(spare * (2 * chord + spare)) / 2;
    const sag = CELL + (short && 1 / Math.hypot((z1 - z0) / (chord * long), width / (chord * short)));
    steps = crossPrint(start, ux, uy, width, z0, z1, print, sag);
  }
  outline(next, steps);
  return z0 - start.z + z1 - end.z;
}

// Splits a line into legs. Returns the same for all of them.
function addLegs(start, end, surfaces, length = 0) {
  legCount = 0;
  const { bends } = surfaces, spare = Math.max(0, length - Math.hypot(end.x - start.x, end.y - start.y, end.z - start.z));
  let from = start, below = 0;
  for (let i = 0; bends && i < bends.length; i += 3) {
    const to = { x: bends[i], y: bends[i+1], z: bends[i+2] };
    below += addLeg(from, to, surfaces, spare);
    from = to;
  }
  return below + addLeg(from, end, surfaces, spare);
}

// The catenary parameter of a line of this length that hangs free between
// (0, z0) and (width, z1): 2 a sinh(width / 2a) = sqrt(length^2 - rise^2).
// Zero if it is too slack for this.
function freeHanging(z0, width, z1, length) {
  const rise = z1 - z0, chord2 = width * width + rise * rise;
  if (!(length * length > chord2)) return 0;
  const level = Math.sqrt(length * length - rise * rise);
  const r1 = (length * length - chord2) / (level + width) / width; // level / width - 1, without cancellation
  if (r1 > 1) return 0;
  // sinh(x) / x = 1 + r1 with x = width / 2a. The guess lies above the root,
  // and Newton falls monotonically towards it.
  let x = Math.sqrt(6 * r1);
  for (let i = 0; i < 12; ++i) {
    const x2 = x * x;
    const series = x < .1;
    const excess = series ? x2 / 6 * (1 + x2 / 20 * (1 + x2 / 42 * (1 + x2 / 72))) : Math.sinh(x) / x - 1;
    const slope = series ? x / 3 * (1 + x2 / 10 * (1 + x2 / 28 * (1 + x2 / 54))) : (x * Math.cosh(x) - Math.sinh(x)) / x2;
    const step = (excess - r1) / slope;
    x -= step;
    if (!(Math.abs(step) > 1e-12 * x)) break;
  }
  return x > 0 ? width / (2 * x) : 0;
}

// The shortest line between two points that stays out of the bed and the floor.
export function tautLength(start, end, surfaces) {
  return addLegs(start, end, surfaces) + tryLayout(TAUT);
}

// Sag takes less length on a line that is held on the way: at one tension it
// goes as the cube of the free span. The share of what a free one takes.
export function sagShare(start, end, bends) {
  if (!bends) return 1;
  let from = start, sum = 0, cubes = 0;
  for (let i = 0; i <= bends.length; i += 3) {
    const to = i < bends.length ? { x: bends[i], y: bends[i+1], z: bends[i+2] } : end;
    const size = Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z);
    sum += size;
    cubes += size ** 3;
    from = to;
  }
  return cubes / (sum ** 3 || 1);
}

// Writes xyz triples to `points` and the length of line up to each of them to
// `lengths`. Returns the number of points, at most MAX_DRAPE_POINTS.
//   surfaces  { floorZ, bed } with bed { z, halfX, halfY } centred on the origin,
//             or null for a line that passes beneath it, and optional bends,
//             the points where the solver bends the line, as flat xyz. Heights
//             are those of the centre of a line lying there. `print`, if any, is
//             { heights, up }: see print_relief.js, and how far above the print
//             the line lies.
export function writeDrapedCable(points, lengths, start, end, length, surfaces) {
  addLegs(start, end, surfaces, length);

  let a = TAUT, spare = 0;
  // Most lines hang clear of everything: then the length gives a at once.
  const { width, z0, z1 } = legs[0], free = legCount === 1 ? freeHanging(z0, width, z1, length) : 0;
  if (free >= width / 1000 && free < TAUT) {
    tryLayout(free);
    const rise = z1 - z0, sinh = 2 * TAUT * Math.sinh(width / (2 * TAUT));
    if (used === 1 && !pieces[0].run && Math.abs(total - length) < CLOSE * (length - Math.sqrt(rise * rise + sinh * sinh)) + ROUNDING) a = free;
  }
  if (a === TAUT) spare = length - tryLayout(TAUT);
  if (spare > ROUNDING) {
    // Limper than LIMP is only for narrow loops that hang free.
    const limpEnough = value => tryLayout(value) >= length || (value <= LIMP && resting > 0);
    if (limpEnough(LIMP) && total <= length) {
      a = LIMP;
    } else {
      const hangs = total > length;
      let widest = 0;
      for (let i = 0; i < legCount; ++i) widest = Math.max(widest, legs[i].width);
      let low = hangs ? LIMP : widest / 1000, high = hangs ? TAUT : LIMP;
      // What is too much at `low`, and too little at `high`
      let over = hangs ? total - length : Infinity, lack = hangs ? spare : length - total, side = 0;
      for (let i = 0; i < BISECTIONS; ++i) {
        // The spare length of a line that hangs free goes as 1 / a^2, so look
        // for zero on a straight line there. Halve what stays put (Illinois).
        const u = 1 / (low * low), v = 1 / (high * high), share = lack / (lack + over);
        const middle = i % 5 < 4 && share > 0 ? 1 / Math.sqrt(v + (u - v) * share) : Math.sqrt(low * high);
        const enough = limpEnough(middle), off = Math.abs(total - length);
        a = middle;
        if (off < Math.max(CLOSE * spare, NEAR)) break;
        if (enough) {
          low = middle; over = off;
          if (side > 0) lack /= 2;
          side = 1;
        } else {
          high = middle; lack = off;
          if (side < 0) over /= 2;
          side = -1;
        }
        a = low;
      }
    }
    tryLayout(a);
  }

  let count = 0, along = 0, height = 0, on = legs[0];
  const put = (s, z, l) => {
    if (count === MAX_DRAPE_POINTS) --count;
    points[count * 3] = on.start.x + on.ux * s; points[count * 3 + 1] = on.start.y + on.uy * s; points[count * 3 + 2] = z;
    lengths[count++] = l;
  };
  put(0, start.z, 0);
  const rise = () => { height = on.z0; if (on.z0 > on.start.z) put(0, on.z0, along += on.z0 - on.start.z); };
  const fall = () => { if (on.z1 > on.end.z) put(on.width, on.end.z, along += on.z1 - on.end.z); };
  rise();
  for (let i = 0; i < used; ++i) {
    const { run, s0, s1, centre, low } = pieces[i];
    if (pieces[i].leg !== on) {
      fall();
      on = pieces[i].leg;
      rise();
    }
    if (s1 - s0 < EPSILON) {
      // Too short to draw, but a steep arc may still rise.
      height = run ? low : height + 2 * a * Math.sinh((s1 - s0) / (2 * a)) * Math.sinh((s0 + s1 - 2 * centre) / (2 * a));
      continue;
    }
    if (run) {
      put(s1, height = low, along += s1 - s0);
      continue;
    }
    // Equal steps in slope put the points where the line curves. Height and
    // length are taken from s0 on: the slopes of a near-vertical arc are too
    // steep to subtract.
    const from = Math.atan(Math.sinh((s0 - centre) / a)), to = Math.atan(Math.sinh((s1 - centre) / a));
    const turn = to - from, size = arcLength(s0, s1, centre, a);
    const n = Math.min(MAX_ARC_SEGMENTS, Math.ceil(Math.max(turn / RADIANS_PER_SEGMENT, Math.sqrt(size * turn / (8 * MISS)))) || 1);
    const u0 = (s0 - centre) / a;
    let z = height, l = along;
    for (let k = 1; k <= n; ++k) {
      const s = k === n ? s1 : Math.min(s1, Math.max(s0, centre + a * Math.asinh(Math.tan(from + turn * k / n))));
      const half = (s - s0) / (2 * a), mid = u0 + half, rise = 2 * a * Math.sinh(half);
      z = height + rise * Math.sinh(mid);
      l = along + rise * Math.cosh(mid);
      put(s, z, l);
    }
    height = z;
    along = l;
  }
  fall();
  // Meet the end exactly, also when the ends are straight above each other.
  points[count * 3 - 3] = end.x; points[count * 3 - 2] = end.y; points[count * 3 - 1] = end.z;
  return count;
}
