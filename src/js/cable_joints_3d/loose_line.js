import { MAX_DRAPE_POINTS, tautLength, writeDrapedCable } from './cable_drape.js';
import { LineSway, follow } from './line_sway.js';
import { CELL, CLIMB, inPrint } from './print_relief.js';

// A loose line that moves like one: a chain of points with weight, a little
// stiffness, and friction against the print, the bed and the floor. What lies on a surface
// stays there until the line is lifted, dragged or wound in. Drawing only: it
// follows the ends and the length that the solver reports and never feeds back.
//
// Points stay with the material. Line that comes through a guide enters at that
// end of the chain, and line that leaves takes its points along.

const GRAVITY = 9.81;
// About how far a line sticks out sideways before it droops.
const BENDING_LENGTH = .06;
const STIFFNESS = GRAVITY * BENDING_LENGTH ** 3; // divided by mass per length
const FRICTION = .45;
const DRAG = 5; // 1/s. Air stops a thin line quickly.
const MAX_SPEED = 4;
// A line that has been on a spool is never quite straight.
const CURL = 2.5; // 1/m

// With less slack than this a line only sags: see line_sway.js. During a print
// the short lines at the winches flicker between 0 and 5 mm. They stay there.
const SLACK_ON = .006, SLACK_OFF = .002;
const SHORTEST = .06;
// The least slack to keep in a loose line.
const SPARE = .003;
// A line that comes loose starts with less than this.
const NEW_SLACK = .02;
const FINEST = .0125, MAX_LINKS = 128;
// A step may be a quarter longer than SUBSTEP: at 60 Hz a picture that comes a
// little late then takes two steps, not three.
const SUBSTEP = 1 / 120, LONGEST_STEP = 1.25 * SUBSTEP, MAX_SUBSTEPS = 8, PASSES = 4;
// The solver can move slack to another span and back within a moment. Here it
// comes and goes softly.
const PAYOUT = 1.2, GENTLE_PAYOUT = .5;
const REST_SPEED = .004, REST_STEPS = 30, SAME = 2e-5;
const LAYING_TIME = 1, SETTLING_TIME = 1, LAYING_STEP = 1 / 100;
const RADIANS_PER_PART = .1;
const SOFT = 1e-4;
// A line that lies on the bed does not cut through it, whatever the rounding.
const GRAZE = 1e-6;
const EPSILON = 1e-9;

// Nodes: both ends, and up to one link more at each end than MAX_LINKS.
const CAPACITY = MAX_LINKS + 8;
const vectors = () => new Float64Array(3 * CAPACITY);
const scalars = () => new Float64Array(CAPACITY);
// Scratch for one step, shared by all lines.
const old = vectors(), unit = vectors(), bend = vectors(), rub = vectors(), curl = vectors();
const rest = scalars(), pull = scalars(), carry = scalars(), scale = scalars(), load = scalars();
const shape = new Float64Array(3 * MAX_DRAPE_POINTS), shapeLengths = new Float64Array(MAX_DRAPE_POINTS);
const hit = { t: 0, x: 0, y: 0, z: 0, nx: 0, ny: 0, nz: 0, depth: 0, far: 0 };

const AROUND = Array.from({ length: 8 }, (_, i) => [Math.cos(i * Math.PI / 4), Math.sin(i * Math.PI / 4)]);
// How far it is out of the print from a point in it, but at most `most`.
function reach({ heights, up }, x, y, z, dx, dy, most) {
  let r = CELL / 4;
  while (r < most && heights.at(x + r * dx, y + r * dy) + up > Math.max(z, up)) r += CELL / 4;
  return Math.min(r, most);
}

const clamp = (value, low, high) => Math.max(low, Math.min(high, value));
const random = (seed, k) => Math.abs(Math.sin(seed * 12.9898 + k * 78.233) * 43758.5453) % 1;

// Where the link from p[i] to p[j] cuts through the bed, if it does: the middle
// of the cut, and the way out over the nearest edge.
function cutsBed(p, i, j, bed) {
  if (!bed || (p[i+2] >= bed.z && p[j+2] >= bed.z)) return false;
  if (Math.abs(p[i]) >= bed.halfX && p[i] * p[j] > 0 && Math.abs(p[j]) >= bed.halfX) return false;
  if (Math.abs(p[i+1]) >= bed.halfY && p[i+1] * p[j+1] > 0 && Math.abs(p[j+1]) >= bed.halfY) return false;
  let t0 = 0, t1 = 1;
  for (let k = 0; k < 3; ++k) {
    const from = p[i+k], along = p[j+k] - from;
    const high = k === 0 ? bed.halfX : k === 1 ? bed.halfY : bed.z, low = k === 2 ? -Infinity : -high;
    if (Math.abs(along) < EPSILON) {
      if (from <= low || from >= high) return false;
      continue;
    }
    const s0 = (low - from) / along, s1 = (high - from) / along;
    t0 = Math.max(t0, Math.min(s0, s1));
    t1 = Math.min(t1, Math.max(s0, s1));
  }
  if (!(t1 - t0 > EPSILON)) return false;
  const t = hit.t = (t0 + t1) / 2;
  hit.x = p[i] + (p[j] - p[i]) * t;
  hit.y = p[i+1] + (p[j+1] - p[i+1]) * t;
  hit.z = p[i+2] + (p[j+2] - p[i+2]) * t;
  // Leave out the face that is farthest away. The other two meet in an edge.
  const inX = bed.halfX - Math.abs(hit.x), inY = bed.halfY - Math.abs(hit.y), inZ = bed.z - hit.z;
  const far = hit.far = inX >= inY && inX >= inZ ? 0 : inY >= inZ ? 1 : 2;
  const d = far === 0 ? inY : inX, e = far === 2 ? inY : inZ, size = Math.hypot(d, e);
  if (Math.min(d, e) < GRAZE) return false;
  hit.depth = 2 * d * e / size;
  hit.nx = far === 0 ? 0 : Math.sign(hit.x) * e / size;
  hit.ny = far === 1 ? 0 : Math.sign(hit.y) * (far === 0 ? e : d) / size;
  hit.nz = far === 2 ? 0 : d / size;
  return true;
}

export class LooseLine {
  // `start` and `end` are positions along the material, in metres. `sway` is
  // the tight line that this one was until now, if any.
  constructor(seed, a, b, start, end, time, surfaces, sway) {
    this.phase = [2 * Math.PI * random(seed, 1), 2 * Math.PI * random(seed, 2)];
    this.x = vectors();
    this.v = vectors();
    this.turns = scalars();
    this.turnsFor = this.turnsLink = NaN;
    this.time = time;
    this.still = 0;
    this.ground = [NaN]; // The surfaces at the last step
    if (sway) {
      // Go on from the shape on screen. The rest of the slack follows.
      const count = sway.write(shape, shapeLengths, surfaces);
      this._lay(a, b, start, start + Math.min(end - start, shapeLengths[count-1]), surfaces, count);
      this._throw(sway);
      return;
    }
    const slack = end - start - tautLength(a, b, surfaces);
    if (slack < NEW_SLACK) return this._lay(a, b, start, end, surfaces);
    // Seen for the first time with slack in it. Give it a past: someone pushed
    // the upper end here from where the line was tight, and a winch paid out.
    const flip = a.z < b.z, [far, near] = flip ? [b, a] : [a, b];
    const angle = (random(seed, 3) - .5) * 2, reach = .6 * slack / (Math.hypot(far.x - near.x, far.y - near.y) || 1);
    const dx = (far.x - near.x) * reach, dy = (far.y - near.y) * reach;
    const from = { x: far.x + dx * Math.cos(angle) - dy * Math.sin(angle), y: far.y + dx * Math.sin(angle) + dy * Math.cos(angle), z: far.z };
    const ends = p => flip ? [near, p] : [p, near];
    const length = Math.min(end - start, tautLength(...ends(from), surfaces) + SPARE);
    this._lay(...ends(from), flip ? start + (end - start - length) : start, flip ? end : start + length, surfaces);
    const payout = Math.max(GENTLE_PAYOUT, 1.5 * (end - start - length) / LAYING_TIME);
    for (let t = 0; t < LAYING_TIME + SETTLING_TIME && this.still < REST_STEPS; t += LAYING_STEP) {
      const u = Math.min(1, t / LAYING_TIME), ease = u * u * (3 - 2 * u);
      const p = { x: from.x + (far.x - from.x) * ease, y: from.y + (far.y - from.y) * ease, z: far.z };
      this._feed(start, end, ...ends(p), surfaces, LAYING_STEP, payout, Infinity);
      this._step(LAYING_STEP, surfaces);
    }
  }

  // Start out as a nearly tight line.
  _lay(a, b, start, end, surfaces, count = writeDrapedCable(shape, shapeLengths, a, b, end - start, surfaces)) {
    this.start = start;
    this.end = end;
    this.link = FINEST;
    while ((end - start) / this.link > MAX_LINKS * .75) this.link *= 2;
    this.first = Math.floor(start / this.link) + 1;
    this.count = Math.max(1, Math.ceil(end / this.link) - this.first);
    this._place(a, b);
    for (let i = 1, k = 1; i <= this.count; ++i) {
      const at = (this.first + i - 1) * this.link - start;
      while (k < count - 1 && shapeLengths[k] < at) ++k;
      const t = clamp((at - shapeLengths[k-1]) / (shapeLengths[k] - shapeLengths[k-1] || 1), 0, 1);
      for (let c = 0; c < 3; ++c) this.x[3*i+c] = shape[3*k-3+c] + (shape[3*k+c] - shape[3*k-3+c]) * t;
    }
  }

  _throw({ sagSpeed, swingSpeed, endSpeeds }) {
    for (let i = 1; i <= this.count; ++i) {
      const t = i / (this.count + 1), share = Math.sin(Math.PI * t);
      for (let c = 0; c < 3; ++c) {
        this.v[3*i+c] = share * (sagSpeed[c] + swingSpeed[c]) + (endSpeeds ? endSpeeds[c] * (1 - t) + endSpeeds[c+3] * t : 0);
      }
    }
  }

  // How far the line is from a straight one, at equal steps from end to end.
  bulge(steps) {
    const { x, count } = this, end = 3 * (count + 1), out = new Float32Array(3 * (steps + 1));
    for (let i = 0; i <= steps; ++i) {
      const t = i / steps, k = 3 * Math.round(t * (count + 1)), u = k / end;
      for (let c = 0; c < 3; ++c) out[3*i+c] = x[k+c] - x[c] * (1 - u) - x[end+c] * u;
    }
    return out;
  }

  _place(a, b) {
    const x = this.x, k = 3 * (this.count + 1);
    x[0] = a.x; x[1] = a.y; x[2] = a.z;
    x[k] = b.x; x[k+1] = b.y; x[k+2] = b.z;
  }

  advance(a, b, start, end, time, surfaces, force) {
    const x = this.x, k = 3 * (this.count + 1);
    const moved = Math.max(Math.hypot(a.x - x[0], a.y - x[1], a.z - x[2]), Math.hypot(b.x - x[k], b.y - x[k+1], b.z - x[k+2])) > SAME;
    // Follow the ends also if they are moved while the clock stands still.
    const elapsed = Math.abs(time - this.time) || (moved ? SUBSTEP : 0);
    // Back in time: the length of that moment, at once
    const [payout, rate] = time < this.time ? [Infinity, Infinity] : [PAYOUT, follow(force)];
    this.time = time;
    if (!elapsed) return;
    const { floorZ, bed, print } = surfaces, ground = this.ground;
    const lifted = floorZ !== ground[0] || bed?.z !== ground[1] || bed?.halfX !== ground[2] || bed?.halfY !== ground[3];
    const changed = moved || lifted || (print && this._buried(print)) || Math.abs(start - this.start) > SAME || Math.abs(end - this.end) > SAME;
    ground[0] = floorZ; ground[1] = bed?.z; ground[2] = bed?.halfX; ground[3] = bed?.halfY;
    if (this.still >= REST_STEPS && !changed) return;
    const steps = clamp(Math.ceil(elapsed / LONGEST_STEP - 1e-6), 1, MAX_SUBSTEPS), dt = Math.min(elapsed / steps, LONGEST_STEP);
    const from = { x: x[0], y: x[1], z: x[2] }, to = { x: x[k], y: x[k+1], z: x[k+2] };
    const between = (p, q, t) => ({ x: p.x + (q.x - p.x) * t, y: p.y + (q.y - p.y) * t, z: p.z + (q.z - p.z) * t });
    const start0 = this.start, end0 = this.end;
    for (let i = 1; i <= steps; ++i) {
      const t = i / steps;
      this._feed(start0 + (start - start0) * t, end0 + (end - end0) * t, between(from, a, t), between(to, b, t), surfaces, elapsed / steps, payout, rate);
      this._step(dt, surfaces);
    }
  }

  // Move the ends in space and along the material.
  _feed(start, end, a, b, surfaces, dt, payout, rate) {
    const x = this.x, v = this.v, share = 1 - Math.exp(-rate * dt);
    this.start += Math.max((start - this.start) * share, -payout * dt);
    this.end += Math.min((end - this.end) * share, payout * dt);
    // Never keep back what the line needs to reach.
    const lack = Math.min(end - start, tautLength(a, b, surfaces) + SPARE) - (this.end - this.start);
    if (lack > 0) {
      const more = clamp(lack, 0, Math.max(0, this.start - start));
      this.start -= more;
      this.end += lack - more;
    }
    while (this.end - this.start > this.link * MAX_LINKS * .95) this._coarsen();
    const h = this.link;
    while (this.first * h - this.start > 1.1 * h && this.count < CAPACITY - 2) {
      x.copyWithin(6, 3, 3 * (this.count + 2));
      v.copyWithin(6, 3, 3 * (this.count + 2));
      const t = 1 - h / (this.first * h - this.start);
      for (let c = 0; c < 3; ++c) { x[3+c] = x[c] + (x[6+c] - x[c]) * t; v[3+c] = v[6+c]; }
      this.first -= 1;
      this.count += 1;
    }
    while (this.count > 1 && this.first * h - this.start < .1 * h) {
      x.copyWithin(3, 6, 3 * (this.count + 2));
      v.copyWithin(3, 6, 3 * (this.count + 2));
      this.first += 1;
      this.count -= 1;
    }
    const last = () => (this.first + this.count - 1) * h;
    while (this.end - last() > 1.1 * h && this.count < CAPACITY - 2) {
      const k = 3 * (this.count + 1), t = h / (this.end - last());
      for (let c = 0; c < 3; ++c) {
        const pin = x[k+c];
        x[k+c] = x[k-3+c] + (pin - x[k-3+c]) * t;
        x[k+3+c] = pin;
        v[k+c] = v[k-3+c];
      }
      this.count += 1;
    }
    while (this.count > 1 && this.end - last() < .1 * h) this.count -= 1;
    this._place(a, b);
  }

  // Keep every other point.
  _coarsen() {
    const skip = this.first % 2 ? 2 : 1;
    let kept = 0;
    for (let i = skip; i <= this.count; i += 2) {
      kept += 1;
      for (let c = 0; c < 3; ++c) { this.x[3*kept+c] = this.x[3*i+c]; this.v[3*kept+c] = this.v[3*i+c]; }
    }
    this.x.copyWithin(3 * (kept + 1), 3 * (this.count + 1), 3 * (this.count + 2));
    this.first = (this.first + skip - 1) / 2;
    this.count = kept;
    this.link *= 2;
  }

  _step(dt, surfaces) {
    const { x, v, count: n, link: h } = this, end = 3 * (n + 1);
    const keep = Math.exp(-DRAG * dt), [p, q] = this.phase;
    rest.fill(h, 0, n + 1);
    rest[0] = Math.max(EPSILON, this.first * h - this.start);
    rest[n] = Math.max(EPSILON, this.end - (this.first + n - 1) * h);
    old.set(x.subarray(0, end + 3));
    // The curl belongs to the material: it changes only when line comes or goes.
    const turns = this.turns;
    if (this.turnsFor !== this.first * CAPACITY + n || this.turnsLink !== h) {
      for (let i = 1; i <= n; ++i) {
        const s = (this.first + i - 1) * h;
        turns[i] = CURL * (Math.sin(s * 11 + p) + .7 * Math.sin(s * 23 + q));
      }
      this.turnsFor = this.first * CAPACITY + n;
      this.turnsLink = h;
    }
    for (let k = 3; k < end; k += 3) {
      v[k+2] -= GRAVITY * dt;
      for (let c = k; c < k + 3; ++c) { v[c] *= keep; x[c] += v[c] * dt; }
      const turn = turns[k / 3];
      const dx = old[k+3] - old[k-3], dy = old[k+4] - old[k-2], dz = old[k+5] - old[k-1];
      const across = turn / (Math.sqrt(dx * dx + dy * dy + dz * dz) || 1);
      curl[k] = -dy * across; curl[k+1] = dx * across; curl[k+2] = 0;
    }
    bend.fill(0, 0, end);
    rub.fill(0, 0, end);
    load.fill(0, 0, n + 1);
    for (let pass = 0; pass < PASSES; ++pass) {
      this._bend(dt);
      this._keepLength();
      this._touch(surfaces);
    }
    let fastest = 0;
    for (let k = 3; k < end; k += 3) {
      let speed = 0;
      for (let c = k; c < k + 3; ++c) { v[c] = (x[c] - old[c]) / dt; speed += v[c] * v[c]; }
      speed = Math.sqrt(speed);
      fastest = Math.max(fastest, speed);
      if (speed > MAX_SPEED) for (let c = k; c < k + 3; ++c) v[c] *= MAX_SPEED / speed;
    }
    this.still = fastest < REST_SPEED ? this.still + 1 : 0;
  }

  // Resist changes of direction, as an implicit spring (XPBD).
  _bend(dt) {
    const { x, count: n, link: h } = this, perLink = 1 / h, soft = 1 / (STIFFNESS * dt * dt);
    for (let i = 1; i <= n; ++i) {
      const k = 3 * i, before = 1 / rest[i-1], after = 1 / rest[i], both = before + after, span = (rest[i-1] + rest[i]) / 2;
      const w0 = i > 1 ? before : 0, w1 = i < n ? after : 0;
      const give = span * soft;
      const share = 1 / ((w0 * before + both * both + w1 * after) * perLink + give);
      const moveBefore = w0 * perLink, moveHere = both * perLink, moveAfter = w1 * perLink;
      for (let c = k; c < k + 3; ++c) {
        const error = x[c-3] * before - x[c] * both + x[c+3] * after - curl[c] * span;
        const step = -(error + give * bend[c]) * share;
        bend[c] += step;
        x[c-3] += moveBefore * step;
        x[c] -= moveHere * step;
        x[c+3] += moveAfter * step;
      }
    }
  }

  // All links at once, as a tridiagonal system, so a long line does not stretch.
  _keepLength() {
    const { x, count: n, link } = this;
    let before = 0; // Cosine between this link and the one before it, negated
    for (let i = 0, k = 0; i <= n; ++i, k += 3) {
      const dx = x[k+3] - x[k], dy = x[k+4] - x[k+1], dz = x[k+5] - x[k+2], size = Math.sqrt(dx*dx + dy*dy + dz*dz) || EPSILON;
      const per = 1 / size;
      unit[k] = dx * per; unit[k+1] = dy * per; unit[k+2] = dz * per;
      const error = Math.max(-link, Math.min(link, size - rest[i]));
      let own = (i > 0 ? 1 : 0) + (i < n ? 1 : 0) + SOFT, side = 0;
      if (i > 0) {
        before = -(unit[k] * unit[k-3] + unit[k+1] * unit[k-2] + unit[k+2] * unit[k-1]);
        carry[i-1] = before * scale[i-1];
        own -= before * carry[i-1];
        side = before * pull[i-1];
      }
      scale[i] = 1 / own;
      pull[i] = (error - side) * scale[i];
    }
    for (let i = n - 1; i >= 0; --i) pull[i] -= carry[i] * pull[i+1];
    for (let i = 1, k = 3; i <= n; ++i, k += 3) {
      x[k] += unit[k] * pull[i] - unit[k-3] * pull[i-1];
      x[k+1] += unit[k+1] * pull[i] - unit[k-2] * pull[i-1];
      x[k+2] += unit[k+2] * pull[i] - unit[k-1] * pull[i-1];
    }
  }

  // Whether the print has grown into the line since it came to rest.
  _buried({ heights, up }) {
    if (heights.count === this.printed) return false;
    this.printed = heights.count;
    for (let i = 1, k = 3; i <= this.count; ++i, k += 3) {
      const top = heights.at(this.x[k], this.x[k+1]);
      if (top && top + up > this.x[k+2] + 1e-4) return true;
    }
    return false;
  }

  _touch({ floorZ, bed, print }) {
    const { x, count: n } = this;
    for (let i = 1, k = 3; i <= n; ++i, k += 3) {
      let ground = floorZ;
      if (bed) {
        const inX = bed.halfX - Math.abs(x[k]), inY = bed.halfY - Math.abs(x[k+1]);
        if (inX > 0 && inY > 0) {
          if (bed.z - x[k+2] <= Math.min(inX, inY)) ground = bed.z;
          else if (inX < inY) x[k] += x[k] < 0 ? -inX : inX;
          else x[k+1] += x[k+1] < 0 ? -inY : inY;
        }
      }
      if (print) ground = Math.max(ground, this._meet(print, k));
      // The surface only pushes, and friction holds up to its share of that push.
      const push = Math.max(0, load[i] + ground - x[k+2]);
      x[k+2] += push - load[i];
      load[i] = push;
      let fx = rub[k] - (x[k] - old[k]), fy = rub[k+1] - (x[k+1] - old[k+1]);
      const size = Math.sqrt(fx * fx + fy * fy), most = FRICTION * push;
      if (size > most) { fx *= most / size; fy *= most / size; }
      x[k] += fx - rub[k]; x[k+1] += fy - rub[k+1];
      rub[k] = fx; rub[k+1] = fy;
    }
    if (print) this._clear(print);
    if (!bed) return;
    for (let i = 0, k = 0; i <= n; ++i, k += 3) {
      if (!cutsBed(x, k, k + 3, bed)) continue;
      const { t, nx, ny, nz, depth } = hit, w0 = i > 0 ? 1 - t : 0, w1 = i < n ? t : 0;
      const by = depth / Math.max(.25, w0 * (1 - t) + w1 * t), d0 = w0 * by, d1 = w1 * by;
      x[k] += nx * d0; x[k+1] += ny * d0; x[k+2] += nz * d0;
      x[k+3] += nx * d1; x[k+4] += ny * d1; x[k+5] += nz * d1;
    }
  }

  // The height of the print under a point, if it holds the point up. One that
  // comes in from the side goes back to where it was instead.
  _meet(print, k) {
    const { x } = this, { heights, up } = print, top = heights.at(x[k], x[k+1]) + up;
    if (top === up || x[k+2] >= top) return -Infinity;
    if (Math.max(x[k+2], old[k+2]) >= top - CLIMB) return top;
    if (inPrint(print, old[k], old[k+1], old[k+2])) {
      let least = top - x[k+2], way = null;
      for (const [dx, dy] of AROUND) {
        const r = reach(print, x[k], x[k+1], x[k+2], dx, dy, least);
        if (r < least) { least = r; way = [r * dx, r * dy]; }
      }
      if (!way) return top;
      x[k] += way[0]; x[k+1] += way[1];
    } else {
      x[k] = old[k]; x[k+1] = old[k+1];
    }
    return -Infinity;
  }

  // The same for the links between the points.
  _clear(print) {
    const { x, count: n } = this, { heights, up } = print, highest = heights.top + up;
    for (let i = 0, k = 0; i <= n; ++i, k += 3) {
      if (x[k+2] >= highest && x[k+5] >= highest) continue;
      const parts = Math.ceil(rest[i] / (2 * CELL));
      let deepest = SOFT, at = 0;
      for (let j = 1; j < parts; ++j) {
        const t = j / parts, px = x[k] + (x[k+3] - x[k]) * t, py = x[k+1] + (x[k+4] - x[k+1]) * t;
        const top = heights.at(px, py), depth = top + up - x[k+2] - (x[k+5] - x[k+2]) * t;
        if (top && depth > deepest) { deepest = depth; at = t; }
      }
      if (!at) continue;
      const was = c => old[k+c] + (old[k+c+3] - old[k+c]) * at, is = c => x[k+c] + (x[k+c+3] - x[k+c]) * at;
      const above = Math.max(is(2), was(2)) >= is(2) + deepest - CLIMB;
      let move = [was(0) - is(0), was(1) - is(1), 0];
      if (above) {
        move = [0, 0, deepest];
      } else if (inPrint(print, was(0), was(1), was(2))) {
        // Out to one side, all of it, or up.
        const dx = x[k+3] - x[k], dy = x[k+4] - x[k+1], size = Math.hypot(dx, dy) || 1;
        let least = deepest;
        move = [0, 0, deepest];
        for (const side of [1, -1]) {
          const nx = side * dy / size, ny = -side * dx / size;
          let far = 0, there = at;
          for (let j = 1; j < parts && far < least; ++j) {
            const t = j / parts, [px, py, pz] = [0, 1, 2].map(c => x[k+c] + (x[k+c+3] - x[k+c]) * t);
            if (!inPrint(print, px, py, pz)) continue;
            const r = reach(print, px, py, pz, nx, ny, least);
            if (r > far) { far = r; there = t; }
          }
          if (far > 0 && far < least) { least = far; at = there; move = [far * nx, far * ny, 0]; }
        }
      }
      const w0 = i > 0 ? 1 - at : 0, w1 = i < n ? at : 0, share = 1 / Math.max(.25, w0 * (1 - at) + w1 * at);
      for (const c of [0, 1, 2]) { x[k+c] += w0 * share * move[c]; x[k+c+3] += w1 * share * move[c]; }
    }
  }

  // Like writeDrapedCable: a smooth curve through the points. `surfaces` can be
  // drawn a bit higher than the ones the line moves on.
  write(points, lengths, surfaces) {
    const { x, count: n } = this, { floorZ, bed, print } = surfaces;
    for (let i = 0; i <= n; ++i) rest[i] = this._link(i);
    for (let i = 0; i <= n + 1; ++i) {
      const from = Math.max(0, i - 1), to = Math.min(n + 1, i + 1), span = (from < i ? rest[from] : 0) + (to > i ? rest[i] : 0);
      for (let c = 0; c < 3; ++c) unit[3*i+c] = (x[3*to+c] - x[3*from+c]) / span;
    }
    const most = Math.max(1, Math.floor((MAX_DRAPE_POINTS / 2 - 1) / (n + 1)));
    let used = 0, along = 0;
    const put = (px, py, pz, s) => {
      points[3*used] = px; points[3*used+1] = py; points[3*used+2] = pz;
      lengths[used++] = s;
    };
    put(x[0], x[1], x[2], 0);
    for (let i = 0, k = 0; i <= n; ++i, k += 3) {
      const size = rest[i], turn = Math.hypot(unit[k+3] - unit[k], unit[k+4] - unit[k+1], unit[k+5] - unit[k+2]);
      const parts = Math.min(most, Math.max(1, Math.ceil(turn / RADIANS_PER_PART)));
      for (let j = 1; j <= parts; ++j) {
        // Hermite
        const t = j / parts, u = 1 - t, p0 = (1 + 2*t) * u*u, p1 = t*t * (3 - 2*t), m0 = size * t*u*u, m1 = -size * t*t*u;
        let px = p0 * x[k] + p1 * x[k+3] + m0 * unit[k] + m1 * unit[k+3];
        let py = p0 * x[k+1] + p1 * x[k+4] + m0 * unit[k+1] + m1 * unit[k+4];
        let pz = p0 * x[k+2] + p1 * x[k+5] + m0 * unit[k+2] + m1 * unit[k+5];
        if (i < n || j < parts) {
          const inX = bed ? bed.halfX - Math.abs(px) : 0, inY = bed ? bed.halfY - Math.abs(py) : 0;
          if (inX > 0 && inY > 0 && pz < bed.z) {
            if (bed.z - pz <= Math.min(inX, inY)) pz = bed.z;
            else if (inX < inY) px += px < 0 ? -inX : inX;
            else py += py < 0 ? -inY : inY;
          }
          const top = print ? print.heights.at(px, py) : 0;
          if (top && pz > top + print.up - CLIMB) pz = Math.max(pz, top + print.up);
          pz = Math.max(pz, floorZ);
        }
        const s = along + size * t;
        put(px, py, pz, s);
        if (cutsBed(points, 3*used - 6, 3*used - 3, bed)) { // Bend over the edge itself.
          --used;
          put(hit.far === 0 ? hit.x : Math.sign(hit.x) * bed.halfX, hit.far === 1 ? hit.y : Math.sign(hit.y) * bed.halfY,
            hit.far === 2 ? hit.z : bed.z, lengths[used-1] + (s - lengths[used-1]) * hit.t);
          put(px, py, pz, s);
        }
      }
      along += size;
    }
    return used;
  }

  _link(i) {
    return i === 0 ? Math.max(EPSILON, this.first * this.link - this.start)
      : i === this.count ? Math.max(EPSILON, this.end - (this.first + this.count - 1) * this.link) : this.link;
  }
}

// The lines of a scene as they move, by the joint they are drawn for. A new
// scene or a replay has joints of its own, so its lines start afresh.
export class MovingLines {
  constructor() { this.lines = new WeakMap(); }

  // Call once per picture. `start` is where on the material the span begins,
  // `stiffness` the line's EA and `force` its tension according to the solver.
  advance(joint, start, time, surfaces, stiffness, force) {
    const a = joint.attachmentPointA_world, b = joint.attachmentPointB_world, length = joint.restLength;
    if (length < SHORTEST) return this.lines.delete(joint);
    let line = this.lines.get(joint);
    const taut = tautLength(a, b, surfaces), slack = length - taut;
    if (line instanceof LooseLine) {
      const back = time < line.time;
      line.advance(a, b, start, start + length, time, surfaces, force);
      if (Math.max(slack, line.end - line.start - taut) >= SLACK_OFF) return;
      if (back) line = undefined;
    } else if (slack >= SLACK_ON) {
      this.lines.set(joint, new LooseLine(joint.entityA * 31 + joint.entityB, a, b, start, start + length, time, surfaces, line));
      return;
    }
    if (!(line instanceof LineSway)) this.lines.set(joint, line = new LineSway(joint, line));
    line.advance(slack, stiffness, force, time, Boolean(surfaces.bends));
  }

  // Undefined for very short lines, and for those not seen yet
  get(joint) { return this.lines.get(joint); }
}
