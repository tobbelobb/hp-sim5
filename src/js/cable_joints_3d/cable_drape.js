// Rendered shape of a line that may rest on the print bed and the floor. Pure
// math on the current state, so replay, pause and seeking draw the same line.
// The solver has no contact between lines and surfaces: this only shows where
// the length it reports would lie.
//
// In the vertical plane through both ends, a hanging line is a catenary with
// one parameter a = horizontal tension / weight per length. Without friction, a
// is the same all along the line. Lying on a surface and bending over the bed's
// edge leave it unchanged. So the shape is a hull of catenaries over the
// obstacles, and its length falls steadily as a grows. Bisect for a.

export const MAX_DRAPE_POINTS = 256;

// Tauter than this looks straight: 0.1 mm of sag over 3 m.
const TAUT = 1e4;
// Friction and stiffness keep a real line from dropping straight down and
// folding sharply. Length beyond this lies in loose folds where it landed.
const LIMP = .06;
const BISECTIONS = 40;
const RADIANS_PER_SEGMENT = .04;
const MAX_ARC_SEGMENTS = 24;
const FOLD_LENGTH = .8;
const SEGMENTS_PER_FOLD = 18;
const MAX_FOLD_SEGMENTS = 96;
const MAX_FOLD_ANGLE = 4;
const EPSILON = 1e-9;

// The current layout, from start to end. An arc has its lowest point at
// (centre, low). A run lies flat on the bed or the floor.
const pieces = [];
let used = 0, total = 0, resting = 0, restingLength = 0;

function addPiece(run, s0, s1, centre, low, a, onBed) {
  const p = pieces[used] ??= {};
  ++used;
  p.run = run; p.s0 = s0; p.s1 = s1; p.centre = centre; p.low = low; p.a = a; p.onBed = onBed;
  if (run) {
    resting += 1;
    restingLength += s1 - s0;
    total += s1 - s0;
  } else {
    total += a * (Math.sinh((s1 - centre) / a) - Math.sinh((s0 - centre) / a));
  }
}

function layOut(s0, z0, s1, z1, a, ground) {
  const { bedZ, floorZ, enter, leave } = ground;
  const width = Math.max(s1 - s0, EPSILON);
  const rise = z1 - z0;
  const centre = (s0 + s1) / 2 - a * Math.asinh(rise / (2 * a * Math.sinh(width / (2 * a))));
  const low = z0 - a * (Math.cosh((s0 - centre) / a) - 1);

  let corner = null, deepest = EPSILON;
  for (const edge of [enter, leave]) {
    if (!(edge > s0 + EPSILON && edge < s1 - EPSILON)) continue;
    const depth = bedZ - low - a * (Math.cosh((edge - centre) / a) - 1);
    if (depth > deepest) { deepest = depth; corner = edge; }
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
    addPiece(false, s0, land, land, surface, a, onBed);
    addPiece(true, land, lift, 0, surface, a, onBed);
    addPiece(false, lift, s1, lift, surface, a, onBed);
  } else {
    addPiece(false, s0, s1, centre, low, a, onBed);
  }
}

function tryLayout(z0, width, z1, a, ground) {
  used = total = resting = restingLength = 0;
  layOut(0, z0, width, z1, a, ground);
  return total;
}

// Where the vertical plane from (x, y) along (ux, uy) crosses the bed.
function crossBed(ground, x, y, ux, uy, width, { halfX, halfY }) {
  let enter = -Infinity, leave = Infinity;
  for (const [from, along, half] of [[x, ux, halfX], [y, uy, halfY]]) {
    if (Math.abs(along) < EPSILON) {
      if (Math.abs(from) >= half) enter = Infinity;
      continue;
    }
    const p = (-half - from) / along, q = (half - from) / along;
    enter = Math.max(enter, Math.min(p, q));
    leave = Math.min(leave, Math.max(p, q));
  }
  const crosses = enter < leave && leave > 0 && enter < width;
  ground.enter = crosses ? enter : Infinity;
  ground.leave = crosses ? leave : -Infinity;
}

const bend = new Float64Array(MAX_FOLD_SEGMENTS);
const foldX = new Float64Array(MAX_FOLD_SEGMENTS + 1);
const foldY = new Float64Array(MAX_FOLD_SEGMENTS + 1);

// Loose folds that take up `length` between two points `width` apart. The
// heading swings like a wave, which is how a springy line settles on a plane.
// Three waves that never line up keep the folds uneven.
function fold(width, length, seed, maxSegments) {
  const wave = Math.max(Math.min(FOLD_LENGTH, length / 1.2), length * SEGMENTS_PER_FOLD / maxSegments);
  const n = Math.min(maxSegments, Math.max(12, Math.ceil(length / wave * SEGMENTS_PER_FOLD)));
  const phase = k => 2 * Math.PI * (Math.abs(Math.sin(seed * 12.9898 + k * 78.233) * 43758.5453) % 1);
  const p = phase(1), q = phase(2), r = phase(3);
  const ends = i => 1 - Math.abs(2 * (i + .5) / n - 1) ** 6;
  let sum = 0, weight = 0;
  for (let i = 0; i < n; ++i) {
    const turn = 2 * Math.PI * (i + .5) / n * length / wave;
    bend[i] = ends(i) * (Math.sin(turn + p) + .8 * Math.sin(turn / 1.7 + q) + .5 * Math.sin(turn * 1.6 + r)) / 2.3;
    sum += bend[i];
    weight += ends(i);
  }
  for (let i = 0; i < n; ++i) bend[i] -= ends(i) * sum / weight;

  const step = length / n;
  let low = 0, high = MAX_FOLD_ANGLE;
  for (let k = 0; k < 16; ++k) {
    const angle = (low + high) / 2;
    let reach = 0;
    for (let i = 0; i < n; ++i) reach += Math.cos(angle * bend[i]);
    if (reach * step > width) low = angle; else high = angle;
  }
  for (let i = 0; i < n; ++i) {
    foldX[i + 1] = foldX[i] + step * Math.cos(low * bend[i]);
    foldY[i + 1] = foldY[i] + step * Math.sin(low * bend[i]);
  }
  // Spread what is left of the mismatch along the fold.
  const dx = (width - foldX[n]) / n, dy = -foldY[n] / n;
  for (let i = 1; i <= n; ++i) { foldX[i] += i * dx; foldY[i] += i * dy; }
  return n;
}

// Fold back what would stick out over the side of the bed. Keeps the length.
function foldInside(value, half) {
  const over = Math.abs(value) - half;
  return over > 0 ? Math.sign(value) * Math.max(0, half - over) : value;
}

// Writes xyz triples to `points` and the length of line up to each of them to
// `lengths`. Returns the number of points, at most MAX_DRAPE_POINTS.
//   surfaces  { floorZ, bed } with bed { z, halfX, halfY } centred on the origin,
//             or null for a line that passes beneath it. Heights are those of
//             the centre of a line lying there.
//   seed      any number that stays with the line, so its folds do too
export function writeDrapedCable(points, lengths, start, end, length, { floorZ, bed }, seed = 0) {
  const dx = end.x - start.x, dy = end.y - start.y;
  const flat = Math.hypot(dx, dy);
  const ux = flat > EPSILON ? dx / flat : 1, uy = flat > EPSILON ? dy / flat : 0;
  const width = Math.max(flat, 1e-6);
  const ground = { floorZ, bedZ: bed?.z ?? floorZ, enter: Infinity, leave: -Infinity };
  if (bed) crossBed(ground, start.x, start.y, ux, uy, width, bed);
  const z0 = Math.max(start.z, ground.enter <= 0 ? ground.bedZ : floorZ);
  const z1 = Math.max(end.z, ground.leave >= width ? ground.bedZ : floorZ);

  let a = TAUT;
  if (tryLayout(z0, width, z1, TAUT, ground) < length) {
    // Limper than LIMP is only for narrow loops that hang free.
    const limpEnough = value => tryLayout(z0, width, z1, value, ground) >= length || (value <= LIMP && resting > 0);
    if (limpEnough(LIMP) && total <= length) {
      a = LIMP;
    } else {
      let low = total > length ? LIMP : width / 1000, high = total > length ? TAUT : LIMP;
      for (let i = 0; i < BISECTIONS; ++i) {
        const middle = Math.sqrt(low * high);
        if (limpEnough(middle)) low = middle; else high = middle;
      }
      a = low;
    }
    tryLayout(z0, width, z1, a, ground);
  }

  const spare = Math.max(0, length - total);
  const runs = resting, runLength = restingLength;
  let count = 0, along = 0;
  const put = (s, side, z, l, onBed) => {
    let x = start.x + ux * s - uy * side, y = start.y + uy * s + ux * side;
    if (onBed) {
      x = foldInside(x, bed.halfX);
      y = foldInside(y, bed.halfY);
    }
    points[count * 3] = x; points[count * 3 + 1] = y; points[count * 3 + 2] = z;
    lengths[count++] = l;
  };
  put(0, 0, start.z, 0, false);
  if (z0 > start.z) put(0, 0, z0, along = z0 - start.z, false);
  for (let i = 0; i < used; ++i) {
    const { run, s0, s1, centre, low, onBed } = pieces[i];
    if (run) {
      const extra = spare * (runLength > EPSILON ? (s1 - s0) / runLength : 1 / runs);
      const size = s1 - s0 + extra;
      if (size < EPSILON) continue;
      if (extra < 1e-6) {
        put(s1, 0, low, along + size, false);
      } else {
        const n = fold(s1 - s0, size, seed, Math.floor(MAX_FOLD_SEGMENTS / runs));
        for (let k = 1; k <= n; ++k) put(s0 + foldX[k], foldY[k], low, along + size * k / n, onBed);
      }
      along += size;
      continue;
    }
    // Equal steps in slope put the points where the line curves.
    const from = Math.atan(Math.sinh((s0 - centre) / a)), to = Math.atan(Math.sinh((s1 - centre) / a));
    if (s1 - s0 < EPSILON) continue;
    const n = Math.min(MAX_ARC_SEGMENTS, Math.max(1, Math.ceil((to - from) / RADIANS_PER_SEGMENT)));
    const first = Math.tan(from);
    for (let k = 1; k <= n; ++k) {
      const slope = Math.tan(from + (to - from) * k / n);
      put(centre + a * Math.asinh(slope), 0, low + a * (Math.hypot(1, slope) - 1), along + a * (slope - first), false);
    }
    along += a * (Math.tan(to) - first);
  }
  if (z1 > end.z) put(width, 0, end.z, along + z1 - end.z, false);
  // Meet the end exactly, also when the ends are straight above each other.
  points[count * 3 - 3] = end.x; points[count * 3 - 2] = end.y; points[count * 3 - 1] = end.z;
  return count;
}
