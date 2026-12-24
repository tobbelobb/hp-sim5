// How closely closed-loop motors track their targets. Their servo drive
// (USD `servo:*`, defaults from Hangprinter v4's ODrives) is sped up by a
// factor s: its position and velocity gains and current-loop bandwidth by s
// (the velocity integrator gain by s², keeping its zero at the same fraction
// of the loop's bandwidth), and its current, voltage and velocity limits by s.
// Every flaw shrinks as s grows, so tracking only improves. s = 1 is the
// drive as configured; Infinity, the default, is perfect tracking: the rotor
// follows its target exactly, and a torque command is met exactly.
export const SERVO_SPEEDUP_RESOURCE = 'closedLoopServoSpeedup';
const STORAGE_KEY = 'hp-sim-3d.servoTracking';

// The Settings slider runs over log10(s) from 0 (the drive) to 3 (1000×),
// and its last stop is perfect.
export const SERVO_TRACKING_SLIDER = Object.freeze({ min: 0, max: 3.5, step: 0.25 });

export function servoSpeedupFromSlider(position) {
  const p = Number(position);
  if (!Number.isFinite(p)) throw new RangeError('servo tracking position must be a number');
  return p >= SERVO_TRACKING_SLIDER.max ? Infinity : 10 ** Math.max(SERVO_TRACKING_SLIDER.min, p);
}

export function sliderFromServoSpeedup(speedup) {
  return speedup === Infinity ? SERVO_TRACKING_SLIDER.max
    : Math.min(SERVO_TRACKING_SLIDER.max - SERVO_TRACKING_SLIDER.step, Math.log10(speedup));
}

// Accepts a number s ≥ 1 (or its decimal string), `odrive` (s = 1) or `perfect`.
export function normalizeServoSpeedup(speedup) {
  if (speedup === 'perfect' || speedup === null || speedup === Infinity) return Infinity;
  if (speedup === 'odrive') return 1;
  const s = typeof speedup === 'string' && speedup.trim() !== '' ? Number(speedup) : speedup;
  if (typeof s !== 'number' || !Number.isFinite(s) || s < 1) {
    throw new RangeError('closedLoopServoSpeedup must be at least 1, odrive or perfect');
  }
  return s;
}

// Every collection world runs the scenes' ODrive drives as configured: Autocal's
// headless simulator (scripts/autocal_headless.mjs), the native collector's
// physics worker (scripts/research_physics.mjs) and browser collections
// (collect_sweep_data.mjs sends it in its simulation settings). Each takes an
// explicit override: `--servo-speedup` on autocal.py and collect_sweep_data.mjs,
// `servo_speedup` in the research runtime's configure_session and start_autocal.
// The app's own Settings default stays perfect.
export const COLLECTION_SERVO_SPEEDUP = 1;

export function collectionServoSpeedup(requested = undefined) {
  return requested === undefined || requested === null ? COLLECTION_SERVO_SPEEDUP : normalizeServoSpeedup(requested);
}

export function setClosedLoopServoSpeedup(world, speedup) {
  const s = normalizeServoSpeedup(speedup);
  world.setResource(SERVO_SPEEDUP_RESOURCE, s);
  return s;
}

export function closedLoopServoSpeedupOf(world) {
  const s = world.getResource(SERVO_SPEEDUP_RESOURCE);
  return typeof s === 'number' && s >= 1 ? s : Infinity;
}

export function servoTrackingLabel(speedup) {
  if (speedup === Infinity) return 'Perfect';
  if (speedup === 1) return 'ODrive';
  return `${Number(speedup.toPrecision(2))}× ODrive`;
}

// JSON has no Infinity: settings reports say 'perfect'.
export function reportedServoSpeedup(speedup) {
  return speedup === Infinity ? 'perfect' : speedup;
}

export function readStoredServoSpeedup() {
  try {
    const stored = globalThis.localStorage?.getItem(STORAGE_KEY);
    return stored === null || stored === undefined ? null : normalizeServoSpeedup(stored === 'perfect' ? stored : Number(stored));
  } catch {
    return null;
  }
}

export function storeServoSpeedup(speedup) {
  try {
    globalThis.localStorage?.setItem(STORAGE_KEY, String(reportedServoSpeedup(speedup)));
  } catch {
    // Private windows may refuse storage; the setting still applies.
  }
}
