// Stepper motor voices from shaft speed and load. No microphone
// recording is involved. Started from the films, see voice() in
// scripts/video/hp5r/drives.py, but softer and without its noise, which
// tires the ear when it never stops. Runs in an AudioWorklet and in tests.

export const FIELDS = 2; // Per motor and step: speed (rev/s), load (0-1).

const TAU = 2 * Math.PI;
// Harmonics of the electrical cycle and their levels.
const LOW = [[1, .39], [2, .48], [4, .56], [6, .096]];
const HIGH = [[8, .262], [12, .159], [16, .103], [20, .071], [24, .05], [32, .038], [40, .022], [48, .018]];
const TABLE = 2048;
const LEVELS = 6;
// Sound trails the motion by this much, to ride out uneven frames.
const LAG_S = .04;
const STARVED_S = .12;
const FADE_S = .03;
const VOLUME = .22;

export const ease = x => {
  const t = Math.min(1, Math.max(0, x));
  return t * t * (3 - 2 * t);
};

// Second-order section, transposed direct form II.
class Biquad {
  constructor(b0, b1, b2, a0, a1, a2) {
    this.b0 = b0 / a0; this.b1 = b1 / a0; this.b2 = b2 / a0;
    this.a1 = a1 / a0; this.a2 = a2 / a0;
    this.s1 = this.s2 = 0;
  }

  static band(rate, low, high) {
    const centre = Math.sqrt(low * high), w = TAU * centre / rate, alpha = Math.sin(w) * (high - low) / (2 * centre);
    return new Biquad(alpha, 0, -alpha, 1 + alpha, -2 * Math.cos(w), 1 - alpha);
  }

  static pass(rate, frequency, type) {
    const w = TAU * frequency / rate, c = Math.cos(w), alpha = Math.sin(w) / Math.SQRT2;
    const b = type === 'low' ? 1 - c : 1 + c;
    return new Biquad(b / 2, type === 'low' ? b : -b, b / 2, 1 + alpha, -2 * c, 1 - alpha);
  }

  run(x) {
    const y = this.b0 * x + this.s1;
    this.s1 = this.b1 * x - this.a1 * y + this.s2;
    this.s2 = this.b2 * x - this.a2 * y;
    return y;
  }
}

// One electrical cycle, with fewer harmonics at each higher speed level.
function buildTables(rate) {
  const from = .23 * rate / 48, to = .36 * rate; // Below `from`, every harmonic is far from the limit.
  const levels = [];
  for (let level = 0; level < LEVELS; ++level) {
    const base = from * (to / from) ** (level / (LEVELS - 1));
    levels.push([LOW, HIGH].map(harmonics => {
      const table = new Float32Array(TABLE + 1);
      for (const [k, amplitude] of harmonics) {
        const scale = amplitude * ease((.36 * rate - base * k) / (.13 * rate));
        if (!scale) continue;
        const offset = .28 * Math.sin(.509 * k);
        for (let i = 0; i < TABLE; ++i) {
          const a = TAU * i / TABLE;
          table[i] += scale * Math.sin(k * a + offset + .14 * Math.sin(a));
        }
      }
      table[TABLE] = table[0];
      return table;
    }));
  }
  return { levels, from, span: Math.log(to / from) };
}

function read(table, j, f) {
  return table[j] + (table[j + 1] - table[j]) * f;
}

class Voice {
  constructor(rate, index, polePairs, random) {
    this.rate = rate;
    this.index = index;
    this.polePairs = polePairs;
    this.speed = this.load = 0;
    this.turn = random();
    this.offset = random();
    this.left = this.right = 0;
    this.targetLeft = this.targetRight = Math.SQRT1_2;
    const centre = 494 + 49 * (index % 8);
    this.high = Biquad.pass(rate, 49, 'high');
    this.low = Biquad.pass(rate, 3100, 'low');
    this.mount = Biquad.band(rate, .913 * centre, 1.076 * centre);
    this.shell = Biquad.band(rate, 1100, 1920);
  }

  // Adds one block. `speed` and `load` are the values at its end.
  render(left, right, tables, speed, load) {
    const { rate, index, polePairs } = this, n = left.length;
    const speedStep = (speed - this.speed) / n;
    const settle = 1 - Math.exp(-1 / (.03 * rate));
    // Speed and load change little within a block, so shape the tone once.
    const mid = Math.abs(this.speed + speedStep * n / 2), torque = (this.load + Math.min(1, load)) / 2;
    const at = Math.min(LEVELS - 1.001, Math.max(0, Math.log(Math.max(1e-9, mid * polePairs) / tables.from) / tables.span * (LEVELS - 1)));
    const level = Math.floor(at), blend = at - level;
    const [lowA, highA] = tables.levels[level], [lowB, highB] = tables.levels[level + 1];
    // Ease the upper partials back as the full-step tone rises.
    const lowGain = .9 + .42 * torque, highGain = (.54 + .74 * torque) / (1 + .45 * mid);
    let lag = .62 * Math.asin(this.load);
    const lagStep = (.62 * Math.asin(Math.min(1, load)) - lag) / n;
    const audible = Math.abs(this.speed) > 1e-4 || Math.abs(speed) > 1e-4;
    for (let i = 0; i < n; ++i) {
      this.speed += speedStep;
      this.left += (this.targetLeft - this.left) * settle;
      this.right += (this.targetRight - this.right) * settle;
      let y = 0;
      if (audible) {
        lag += lagStep;
        this.turn += this.speed / rate;
        this.turn -= Math.floor(this.turn);
        const shaft = TAU * this.turn;
        const angle = polePairs * shaft + lag + .13 * Math.sin(2 * shaft + .23 * index) + .075 * Math.sin(shaft + index);
        let cycle = angle / TAU + this.offset;
        cycle -= Math.floor(cycle);
        const p = cycle * TABLE, j = Math.floor(p), f = p - j;
        const tone = lowGain * (read(lowA, j, f) * (1 - blend) + read(lowB, j, f) * blend) + highGain * (read(highA, j, f) * (1 - blend) + read(highB, j, f) * blend);
        y = this.low.run(this.high.run(tone));
        y += .39 * this.mount.run(y) + .18 * this.shell.run(y);
        const pace = Math.abs(this.speed);
        y *= ease(pace / .162) * (.405 + .595 * Math.sqrt(Math.min(1, pace / 2.09)));
      }
      left[i] += this.left * y;
      right[i] += this.right * y;
    }
    this.speed = speed;
    this.load = Math.min(1, load);
  }
}

export class MotorMixer {
  constructor(rate, random = Math.random) {
    this.rate = rate;
    this.random = random;
    this.tables = buildTables(rate);
    this.voices = [];
    this.next = null;
    this.gate = 0;
    this.starved = Infinity;
    this.patience = STARVED_S;
    this.clear();
    // Early reflections, crossed between the ears.
    this.room = [[.0191, .08], [.0315, .049], [.0506, .027]].map(([delay, gain]) => ({ delay: Math.round(delay * rate), gain }));
    this.past = [new Float32Array(4096 * Math.ceil(rate / 48000)), new Float32Array(4096 * Math.ceil(rate / 48000))];
    this.write = 0;
  }

  clear() {
    this.steps = [];
    this.position = 0; // Of the play head, in steps from the first one kept.
  }

  // One entry per motor: its number of pole pairs. Waits for silence, to avoid a click.
  configure(polePairs) {
    this.next = polePairs;
  }

  // Flat Float32Array of whole steps, each with FIELDS values per motor.
  push(batch) {
    const size = (this.next ?? this.voices).length * FIELDS;
    if (!size || batch.length % size) return;
    if (this.next) (this.waiting ??= []).push(batch);
    else this._append(batch);
  }

  _append(batch) {
    const size = this.voices.length * FIELDS;
    for (let i = 0; i < batch.length; i += size) this.steps.push(batch.subarray(i, i + size));
    // Slow replays arrive in larger steps. Wait for the next one.
    this.patience = Math.min(1, Math.max(STARVED_S, 2.5 * this.starved));
    this.starved = 0;
  }

  // Loudness and stereo direction (-1 to 1) per motor.
  place(places) {
    this.voices.forEach((voice, i) => {
      const gain = places[2 * i], pan = places[2 * i + 1];
      voice.targetLeft = gain * Math.sqrt((1 - pan) / 2);
      voice.targetRight = gain * Math.sqrt((1 + pan) / 2);
    });
  }

  render(left, right) {
    const n = left.length;
    left.fill(0);
    right.fill(0);
    if (this.next && this.gate < 1e-3) {
      this.voices = this.next.map((pairs, i) => new Voice(this.rate, i, pairs, this.random));
      this.next = null;
      this.clear();
      for (const batch of this.waiting ?? []) this._append(batch);
      this.waiting = null;
    }
    this.starved += n / this.rate;
    const open = !this.next && this.starved < this.patience ? 1 : 0;
    if (!open && this.gate < 1e-3) {
      this.gate = 0;
      if (this.steps.length) this.clear();
      return false;
    }
    // Play what has arrived at the pace it arrives. Pitch comes from the
    // shaft speeds, so catching up or slowing down never changes it.
    const last = this.steps.length - 1;
    const from = this.position;
    if (last >= 0) this.position += (last - from) * (1 - Math.exp(-n / this.rate / LAG_S));
    const index = Math.min(Math.floor(this.position), Math.max(0, last)), share = this.position - index;
    const a = this.steps[index], b = this.steps[Math.min(index + 1, last)];
    this.voices.forEach((voice, v) => {
      const o = v * FIELDS;
      const speed = a ? a[o] + (b[o] - a[o]) * share : 0;
      const load = a ? a[o + 1] + (b[o + 1] - a[o + 1]) * share : 0;
      voice.render(left, right, this.tables, speed, load);
    });
    if (index > 64) {
      this.steps.splice(0, index);
      this.position -= index;
    }
    const volume = VOLUME * Math.min(1, Math.sqrt(5 / this.voices.length));
    const fade = 1 - Math.exp(-1 / (FADE_S / 3 * this.rate));
    const [pastL, pastR] = this.past, length = pastL.length;
    for (let i = 0; i < n; ++i) {
      this.gate += (open - this.gate) * fade;
      const l = left[i] * volume * this.gate, r = right[i] * volume * this.gate;
      pastL[this.write] = l;
      pastR[this.write] = r;
      let echoL = 0, echoR = 0;
      for (const { delay, gain } of this.room) {
        const at = (this.write - delay + length) % length;
        echoL += gain * pastR[at];
        echoR += gain * pastL[at];
      }
      this.write = (this.write + 1) % length;
      left[i] = Math.tanh(l + echoL);
      right[i] = Math.tanh(r + echoR);
    }
    return true;
  }
}
