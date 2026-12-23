// Rendered shape of a tight or nearly tight line that may rest on the print bed
// and the floor. Pure math on the current state. A line with length to spare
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
const CLOSE = 1e-4; // share of the spare length
// m. Less slack than this is rounding: 1 µm of sag over 3 m. A search cannot find it.
const ROUNDING = 1e-12;
const RADIANS_PER_SEGMENT = .04;
const MISS = 3e-4; // m between the curve and what is drawn. More, and sag comes and goes in jumps.
const MAX_ARC_SEGMENTS = 24;
const EPSILON = 1e-9, GRAZE = 1e-7;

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

function layOut(s0, z0, s1, z1, a, ground) {
  const { bedZ, floorZ, enter, leave } = ground;
  const width = Math.max(s1 - s0, EPSILON);
  const rise = z1 - z0;
  const centre = (s0 + s1) / 2 - a * Math.asinh(rise / (2 * a * Math.sinh(width / (2 * a))));
  const low = z0 - a * (Math.cosh((s0 - centre) / a) - 1);

  let corner = null, deepest = EPSILON;
  if (enter > s0 + EPSILON && enter < s1 - EPSILON) {
    const depth = bedZ - low - a * (Math.cosh((enter - centre) / a) - 1);
    if (depth > deepest) { deepest = depth; corner = enter; }
  }
  if (leave > s0 + EPSILON && leave < s1 - EPSILON) {
    const depth = bedZ - low - a * (Math.cosh((leave - centre) / a) - 1);
    if (depth > deepest) { deepest = depth; corner = leave; }
  }
  if (corner !== null) {
    layOut(s0, z0, corner, bedZ, a, ground);
    layOut(corner, bedZ, s1, z1, a, ground);
    return;
  }

  const onBed = centre >= enter && centre <= leave;
  const surface = onBed ? bedZ : floorZ;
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
    layOut(0, leg.z0, leg.width, leg.z1, a, leg.ground);
  }
  return total;
}

// Where the vertical plane from (x, y) along (ux, uy) crosses the bed.
function crossBed(ground, x, y, ux, uy, width, { halfX, halfY }) {
  let enter = -Infinity, leave = Infinity;
  if (Math.abs(ux) < EPSILON) {
    if (Math.abs(x) >= halfX) enter = Infinity;
  } else {
    const p = (-halfX - x) / ux, q = (halfX - x) / ux;
    enter = Math.max(enter, Math.min(p, q));
    leave = Math.min(leave, Math.max(p, q));
  }
  if (Math.abs(uy) < EPSILON) {
    if (Math.abs(y) >= halfY) enter = Infinity;
  } else {
    const p = (-halfY - y) / uy, q = (halfY - y) / uy;
    enter = Math.max(enter, Math.min(p, q));
    leave = Math.min(leave, Math.max(p, q));
  }
  // A bend sits on the face of the bed, give or take a rounding error.
  const crosses = enter < leave && leave > GRAZE && enter < width - GRAZE;
  ground.enter = crosses ? enter : Infinity;
  ground.leave = crosses ? leave : -Infinity;
}

// Adds the leg between two points, in the vertical plane through both. An end
// inside the bed or the floor starts from the surface above it. Returns the
// length that takes.
function addLeg(start, end, { floorZ, bed }) {
  const dx = end.x - start.x, dy = end.y - start.y;
  const flat = Math.hypot(dx, dy);
  const ux = flat > EPSILON ? dx / flat : 1, uy = flat > EPSILON ? dy / flat : 0;
  const width = Math.max(flat, 1e-6);
  const next = legs[legCount++] ??= { ground: { floorZ: 0, bedZ: 0, enter: Infinity, leave: -Infinity }, start: null, end: null, ux: 1, uy: 0, width: 0, z0: 0, z1: 0 };
  const { ground } = next;
  ground.floorZ = floorZ; ground.bedZ = bed?.z ?? floorZ; ground.enter = Infinity; ground.leave = -Infinity;
  if (bed) crossBed(ground, start.x, start.y, ux, uy, width, bed);
  next.start = start; next.end = end; next.ux = ux; next.uy = uy; next.width = width;
  next.z0 = Math.max(start.z, ground.enter <= 0 ? ground.bedZ : floorZ);
  next.z1 = Math.max(end.z, ground.leave >= width ? ground.bedZ : floorZ);
  return next.z0 - start.z + next.z1 - end.z;
}

// Splits a line into legs. Returns the same for all of them.
function addLegs(start, end, surfaces) {
  legCount = 0;
  const { bends } = surfaces;
  let from = start, below = 0;
  for (let i = 0; bends && i < bends.length; i += 3) {
    const to = { x: bends[i], y: bends[i+1], z: bends[i+2] };
    below += addLeg(from, to, surfaces);
    from = to;
  }
  return below + addLeg(from, end, surfaces);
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
//             are those of the centre of a line lying there.
export function writeDrapedCable(points, lengths, start, end, length, surfaces) {
  addLegs(start, end, surfaces);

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
      let widest = 0;
      for (let i = 0; i < legCount; ++i) widest = Math.max(widest, legs[i].width);
      let low = total > length ? LIMP : widest / 1000, high = total > length ? TAUT : LIMP;
      let guess = 0;
      for (let i = 0; i < BISECTIONS; ++i) {
        const middle = i % 3 < 2 && guess > low && guess < high ? guess : Math.sqrt(low * high);
        if (limpEnough(middle)) low = middle; else high = middle;
        a = middle;
        if (Math.abs(total - length) < CLOSE * spare + ROUNDING / 100) break;
        // The spare length of a line that hangs free goes as 1 / a^2.
        guess = middle * Math.sqrt(Math.max(0, total - length + spare) / spare);
        a = low;
      }
    }
    tryLayout(a);
  }

  let count = 0, along = 0, height = 0, on = legs[0];
  const put = (s, z, l) => {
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
