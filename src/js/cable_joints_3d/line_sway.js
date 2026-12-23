import { MAX_DRAPE_POINTS, sagShare, tautLength, writeDrapedCable } from './cable_drape.js';
import { cutsPrint } from './print_relief.js';

// How a tight or nearly tight line moves. The solver's lines have no mass, so
// their slack and tension can change from one step to the next, and a hair of
// slack is a lot of sag. Here the sag follows softly. On top of it, the line
// swings a little at its own pitch when its ends jerk. Drawing only.

const GRAVITY = 9.81;
const DENSITY = .00062; // kg/m, estimate for a thin braided line (scripts/video/hp5r/sag.py)
// How quickly the sag follows: faster when a line is pulled hard. In 1/s
export const follow = force => force > 3 ? 22 : 9;
const PITCH_TIME = .08; // s
const DAMPING = .06; // of critical
const MOST_SWING = .002; // share of the line's length
// Swings per picture where vibration starts to flicker, and where it is left out
const SMOOTH = .2, FLICKER = .35;
const PARTS = 16;
const UNSEEN = 3e-4; // m

// Scratch for one line at a time
const d = [0, 0, 0], kick = [0, 0, 0], speeds = new Float64Array(6), shape = new Float32Array(3 * MAX_DRAPE_POINTS), along = new Float32Array(MAX_DRAPE_POINTS);

// Tension of a line with its own weight, from the tension it would have without:
// T^3 - bare T^2 - EA weight^2 / 24 = 0. A bit of slack is a negative tension.
export function hangingTension(bare, stiffness, weight) {
  const load = Math.max(1e-9, stiffness * weight * weight / 24), root = Math.cbrt(load);
  // Start above the answer, from where Newton falls towards it.
  let tension = bare > 0 ? bare + root : Math.min(root, Math.sqrt(load / Math.max(-bare, 1e-9)));
  for (let i = 0; i < 6; ++i) tension -= (tension * tension * (tension - bare) - load) / (tension * (3 * tension - 2 * bare));
  return tension;
}

export class LineSway {
  // `rope` is the loose line that this one was until now, if any.
  constructor(joint, rope) {
    this.joint = joint;
    this.time = null;
    this.pitch = this.shown = 0;
    this.free = 1; // to swing, unless something holds the line on the way
    this.sag = [0, 0, 0]; // of the middle of the line, across it
    this.sagSpeed = [0, 0, 0];
    this.swing = [0, 0, 0];
    this.swingSpeed = [0, 0, 0];
    this._ends = new Float64Array(6); // at the last picture
    this._endSpeeds = new Float64Array(6);
    this.hasEnds = this.hasSpeeds = false;
    this.down = [0, 0, 0];
    // The rope's last shape gives way to this one.
    this.before = rope?.bulge(PARTS);
    this.left = 0; // share of that shape
    this.age = 0;
  }

  // `slack` is the length beyond the shortest way, `force` the solver's tension.
  // `held` tells whether the line bends over something on the way.
  advance(slack, stiffness, force, time, held = false) {
    const { sag, sagSpeed, swing, swingSpeed } = this, { attachmentPointA_world: a, attachmentPointB_world: b } = this.joint;
    d[0] = b.x - a.x; d[1] = b.y - a.y; d[2] = b.z - a.z;
    const chord = Math.hypot(d[0], d[1], d[2]) || 1e-9;
    for (let c = 0; c < 3; ++c) d[c] /= chord;
    // Gravity across the line. Straight up, any small value will do.
    const level = Math.max(1e-3, Math.hypot(d[0], d[1])), weight = DENSITY * GRAVITY * level * chord;
    const down = this.down;
    down[0] = d[2] * d[0] / level; down[1] = d[2] * d[1] / level; down[2] = (d[2] * d[2] - 1) / level;
    const tension = hangingTension(force > 0 ? force : -stiffness * Math.max(0, slack) / chord, stiffness, weight);
    const goal = weight * chord / (8 * tension), pitch = Math.PI / chord * Math.sqrt(tension / DENSITY);

    const dt = time - this.time, ends = this._ends, endSpeeds = this._endSpeeds;
    if (this.time === null || dt < 0) { // Seen for the first time, or back in time: at rest
      for (let c = 0; c < 3; ++c) { sag[c] = goal * down[c]; sagSpeed[c] = swing[c] = swingSpeed[c] = 0; }
      this.pitch = pitch;
      this.free = held ? 0 : 1;
      this.hasEnds = this.hasSpeeds = false;
      if (dt < 0 && this.time !== null) this.before = null;
      this.left = this.before ? 1 : 0;
    } else if (dt > 0) {
      this.pitch += (pitch - this.pitch) * (1 - Math.exp(-dt / PITCH_TIME));
      const k = follow(force), fade = Math.exp(-k * dt);
      const w = this.pitch, most = MOST_SWING * chord;
      this.free += ((held ? 0 : 1) - this.free) * (1 - fade);
      if (this.before) {
        this.age += k * dt;
        this.left = (1 + this.age) * Math.exp(-this.age);
        if (this.left < .001) { this.before = null; this.left = 0; }
      }
      // The line lags behind when its ends jerk.
      if (this.hasEnds) {
        speeds[0] = (a.x - ends[0]) / dt; speeds[1] = (a.y - ends[1]) / dt; speeds[2] = (a.z - ends[2]) / dt;
        speeds[3] = (b.x - ends[3]) / dt; speeds[4] = (b.y - ends[4]) / dt; speeds[5] = (b.z - ends[5]) / dt;
      }
      for (let c = 0; c < 3; ++c) {
        kick[c] = this.hasEnds && this.hasSpeeds ? -2 / Math.PI * (speeds[c] + speeds[c+3] - endSpeeds[c] - endSpeeds[c+3]) : 0;
      }
      const lengthwise = kick[0] * d[0] + kick[1] * d[1] + kick[2] * d[2];
      let size2 = 0, speed2 = 0;
      for (let c = 0; c < 3; ++c) {
        swingSpeed[c] += kick[c] - lengthwise * d[c];
        size2 += swing[c] ** 2;
        speed2 += swingSpeed[c] ** 2;
      }
      const limit = Math.min(1, w * Math.sqrt(Math.max(0, most * most - size2) / (speed2 || 1)));
      const cos = Math.cos(w * dt), sin = Math.sin(w * dt), loss = Math.exp(-DAMPING * w * dt);
      for (let c = 0; c < 3; ++c) {
        // Exact steps, so any time between pictures will do: critically damped
        // for the sag, lightly damped for the swing.
        const off = sag[c] - goal * down[c], push = (sagSpeed[c] + k * off) * dt;
        sag[c] = goal * down[c] + (off + push) * fade;
        sagSpeed[c] = (sagSpeed[c] - k * push) * fade;
        const x = swing[c], v = limit * swingSpeed[c] / w;
        swing[c] = loss * (x * (cos + DAMPING * sin) + v * sin);
        swingSpeed[c] = loss * w * (v * (cos - DAMPING * sin) - x * sin);
      }
      this.shown = Math.min(1, Math.max(0, (FLICKER - w * dt / (2 * Math.PI)) / (FLICKER - SMOOTH)));
      if (this.hasEnds) { endSpeeds.set(speeds); this.hasSpeeds = true; } else this.hasSpeeds = false;
    }
    if (dt || !this.hasEnds) {
      ends[0] = a.x; ends[1] = a.y; ends[2] = a.z; ends[3] = b.x; ends[4] = b.y; ends[5] = b.z;
      this.hasEnds = true;
    }
    this.time = time;
  }

  // The speeds of both ends at the last picture, or null
  get endSpeeds() { return this.hasSpeeds ? this._endSpeeds : null; }

  // Like writeDrapedCable
  write(points, lengths, surfaces) {
    const { sag, swing, down, left } = this, { attachmentPointA_world: a, attachmentPointB_world: b } = this.joint;
    const taut = tautLength(a, b, surfaces), depth = Math.max(0, sag[0] * down[0] + sag[1] * down[1] + sag[2] * down[2]);
    const count = writeDrapedCable(points, lengths, a, b, taut + sagShare(a, b, surfaces.bends) * 8 / 3 * depth * depth / taut, surfaces);
    // What is not sag: added as half a wave, or as the shape from before
    const sx = this.free * (sag[0] - depth * down[0] + this.shown * swing[0]);
    const sy = this.free * (sag[1] - depth * down[1] + this.shown * swing[1]);
    const sz = this.free * (sag[2] - depth * down[2] + this.shown * swing[2]);
    if (Math.hypot(sx, sy, sz) < UNSEEN && !left) return count;

    shape.set(points.subarray(0, 3 * count));
    along.set(lengths.subarray(0, count));
    // A wall beside the line leaves less room for it.
    for (let share = 1; ; share = share > .2 ? share / 2 : 0) {
      const used = this._move(points, lengths, count, surfaces, share * sx, share * sy, share * sz, share * left);
      if (!share || !surfaces.print || !cutsPrint(surfaces.print, points, used)) return used;
    }
  }

  // Writes the `count` points in `shape`, moved sideways and towards the shape
  // from before by the share `left`.
  _move(points, lengths, count, { floorZ, bed, print }, sx, sy, sz, left) {
    const { before } = this, { attachmentPointA_world: a, attachmentPointB_world: b } = this.joint, total = along[count - 1] || 1;
    let used = 1;
    for (let i = 1, k = 3; i < count; ++i, k += 3) {
      const from = along[i-1], parts = Math.ceil(PARTS * (along[i] - from) / total) || 1;
      for (let j = 1; j <= parts && used < MAX_DRAPE_POINTS; ++j, ++used) {
        const u = j / parts, s = from + (along[i] - from) * u, t = Math.min(1, s / total), half = Math.sin(Math.PI * t);
        const z = shape[k-1] + (shape[k+2] - shape[k-1]) * u;
        let px = shape[k-3] + (shape[k] - shape[k-3]) * u + half * sx;
        let py = shape[k-2] + (shape[k+1] - shape[k-2]) * u + half * sy;
        let pz = z + half * sz;
        if (left) {
          const n = 3 * Math.min(PARTS - 1, Math.floor(t * PARTS)), r = t * PARTS - n / 3;
          px += (a.x + (b.x - a.x) * t + before[n] * (1 - r) + before[n+3] * r - px) * left;
          py += (a.y + (b.y - a.y) * t + before[n+1] * (1 - r) + before[n+4] * r - py) * left;
          pz += (a.z + (b.z - a.z) * t + before[n+2] * (1 - r) + before[n+5] * r - pz) * left;
        }
        let ground = bed && z >= bed.z - 1e-4 && Math.abs(px) < bed.halfX && Math.abs(py) < bed.halfY ? bed.z : floorZ;
        const top = print ? print.heights.at(px, py) : 0;
        // Beside the print, a line does not jump onto it.
        if (top && z >= top + print.up - 1e-3) ground = Math.max(ground, top + print.up);
        points[3*used] = px; points[3*used+1] = py; points[3*used+2] = Math.max(pz, Math.min(z, ground));
        lengths[used] = s;
      }
    }
    points[3*used-3] = b.x; points[3*used-2] = b.y; points[3*used-1] = b.z;
    return used;
  }
}
