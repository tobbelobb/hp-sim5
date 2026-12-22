const WINDOW = 40;
// Below about 48 frames per second motion starts to look uneven.
const SLOW_MS = 21;
const STEP = .8;

// Trades sharpness for steady motion on displays with more pixels than the GPU
// can fill. It only watches the time between frames, so it can't tell a slow
// GPU from a slow anything else. If fewer pixels don't help, it puts them back.
export class ResolutionGovernor {
  constructor(full, least = Math.min(1, full)) {
    this.full = full;
    this.least = least;
    this.reset();
  }

  reset() {
    this.ratio = this.full;
    this.settled = false;
    this.trial = null;
    this.pause();
  }

  pause() {
    this.last = null;
    this.times = [];
  }

  // Call once per frame of continuous motion. Returns the pixel ratio to use.
  frame(now) {
    const time = this.last == null ? null : now - this.last;
    this.last = now;
    if (this.settled || time == null) return this.ratio;
    // A hidden tab or a stalled page says nothing about the GPU.
    if (time > 250) { this.times.length = 0; return this.ratio; }
    this.times.push(time);
    if (this.times.length < WINDOW) return this.ratio;
    const typical = this.times.sort((a, b) => a - b)[WINDOW / 2];
    this.times.length = 0;
    if (this.trial && typical > this.trial.time * .93) {
      this.ratio = this.trial.ratio;
      this.settled = true;
    } else if (typical > SLOW_MS && this.ratio > this.least) {
      this.trial = { ratio: this.ratio, time: typical };
      this.ratio = Math.max(this.least, this.ratio * STEP);
    } else {
      this.trial = null;
    }
    return this.ratio;
  }
}
