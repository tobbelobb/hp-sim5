// Pacing and output shared by every firmware file player (RRF CAN, Klipper MCU,
// G-code). A player hands the pacer one scheduled entry per physics step (see
// scheduledCommands.js); the pacer coalesces idle steps, honours pause, and paces
// real-time, fast or ASAP playback. A pause, yield or idle-flush change made here
// applies to every player.
//
// Output goes to a sink, { command(entry), idle(steps) }: worker messages in the
// browser (firmwarePlayerWorker.js), an array or a physics world elsewhere.
export const ASAP_YIELD_INTERVAL = 512;
export const FAST_YIELD_INTERVAL = 64;
const IDLE_FLUSH_BATCH_SIZE = 64;
const SLEEP_THRESHOLD_MS = 10;
const MAX_YIELD_GAP_MS = 50;

const nextTask = (ms = 0) => new Promise((resolve) => setTimeout(resolve, ms));

export class PlaybackPacer {
  constructor(sink) {
    this.sink = sink;
    this.dt = 1 / 500;
    this.speedScale = 1.0;
    this.fastMode = false;
    this.asapMode = false;
    this.isPaused = false;
    this._resolveResume = null;
    this.reset();
  }

  // Per-run state; mode and speed settings persist across runs.
  reset() {
    this.pendingIdleSteps = 0;
    this._accumulatedWaitMs = 0;
    this._stepsSinceYield = 0;
    this._controlsSinceYield = 0;
    this._lastYieldTime = 0;
    this._stepStart = 0;
  }

  setDt(dt) {
    if (Number.isFinite(dt) && dt > 0) {
      this.dt = dt;
    }
  }

  setSpeedScale(scale) {
    this.speedScale = Number.isFinite(scale) && scale > 0 ? scale : 1.0;
    this._accumulatedWaitMs = 0;
  }

  setAsapMode(enable) {
    const next = Boolean(enable);
    if (this.asapMode === next) {
      return;
    }
    this.asapMode = next;
    this._stepsSinceYield = 0;
    this._accumulatedWaitMs = 0;
    this._lastYieldTime = performance.now();
  }

  setFastMode(enable) {
    this.fastMode = Boolean(enable);
    if (!this.fastMode) {
      this._accumulatedWaitMs = 0;
    }
  }

  pause() {
    this.isPaused = true;
  }

  resume() {
    this.isPaused = false;
    this._resolveResume?.();
    this._resolveResume = null;
  }

  // True while a step waits out a pause.
  get waiting() {
    return this._resolveResume !== null;
  }

  async waitWhilePaused() {
    if (this.isPaused) {
      await new Promise((resolve) => { this._resolveResume = resolve; });
    }
  }

  // Starts a physics step: waits out a pause and times the work that builds it.
  async beginStep() {
    await this.waitWhilePaused();
    this._stepStart = performance.now();
  }

  // Ends a physics step with its entry, or null when the targets hold.
  async endStep(entry) {
    if (entry) {
      await this.flushIdle();
      await this.sink.command(entry);
    } else {
      this.pendingIdleSteps += 1;
      if (this.pendingIdleSteps >= IDLE_FLUSH_BATCH_SIZE) {
        await this.flushIdle();
      }
    }
    await this._pace();
  }

  async flushIdle() {
    if (this.pendingIdleSteps <= 0) {
      return;
    }
    const steps = this.pendingIdleSteps;
    this.pendingIdleSteps = 0;
    await this.sink.idle(steps);
  }

  // Input rows that occupy no physics step still yield now and then, so a long run
  // of them cannot starve pause and cancel messages.
  async yieldForControls() {
    this._controlsSinceYield += 1;
    if (this._controlsSinceYield >= FAST_YIELD_INTERVAL) {
      this._controlsSinceYield = 0;
      await nextTask();
      this._lastYieldTime = performance.now();
      await this.waitWhilePaused();
    }
  }

  // A forced yield keeps the real-time wait accumulated so far; a sleep spends it.
  async _yield(sleepMs = 0, { keepWait = false } = {}) {
    await this.flushIdle();
    await nextTask(sleepMs);
    this._lastYieldTime = performance.now();
    if (!keepWait) this._accumulatedWaitMs = 0;
    this._stepsSinceYield = 0;
  }

  async _pace() {
    this._stepsSinceYield += 1;
    if (this.asapMode || this.fastMode) {
      if (this._stepsSinceYield >= (this.asapMode ? ASAP_YIELD_INTERVAL : FAST_YIELD_INTERVAL)) {
        await this._yield();
      }
      return;
    }
    const now = performance.now();
    const waitMs = (this.dt / this.speedScale) * 1000 - (now - this._stepStart);
    if (waitMs > 0) {
      this._accumulatedWaitMs += waitMs;
    }
    if (this._accumulatedWaitMs > SLEEP_THRESHOLD_MS) {
      await this._yield(this._accumulatedWaitMs);
    } else if (this._stepsSinceYield >= FAST_YIELD_INTERVAL || !this._lastYieldTime || now - this._lastYieldTime > MAX_YIELD_GAP_MS) {
      // Bound burst size and keep the worker responsive to pause and cancel messages.
      await this._yield(0, { keepWait: true });
    }
  }
}
