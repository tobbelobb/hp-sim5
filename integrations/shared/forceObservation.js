// Project the contributions of a complete set of distal carrying legs onto
// the supplied world-space pull direction. Unknown geometry stays unknown.
export function totalDirectionForceN(distalLegs, direction) {
  const unit = vector => Array.isArray(vector) && vector.length === 3
    && vector.every(Number.isFinite) && Math.abs(Math.hypot(...vector) - 1) <= 1e-8;
  if (!unit(direction) || !distalLegs?.length) return null;
  const seen = new Map();
  let total = 0;
  for (const leg of distalLegs) {
    const { path, segment, distal, tension_n, pull_unit_xyz } = leg;
    if (!Number.isInteger(path) || !Number.isInteger(segment)) return null;
    if (!distal || !Number.isFinite(tension_n) || tension_n < 0 || !unit(pull_unit_xyz)) return null;
    const key = `${path}:${segment}`;
    const previous = seen.get(key);
    if (previous) {
      if (previous.tension_n !== tension_n || previous.pull_unit_xyz.some((v, i) => v !== pull_unit_xyz[i])) return null;
      continue;
    }
    seen.set(key, leg);
    total += tension_n * direction.reduce((dot, x, i) => dot + x * pull_unit_xyz[i], 0);
  }
  return total;
}

// The clock sample an encoder reply was answered at, kept with its snapshot so a
// collector can time the read by the reply itself rather than by a later poll.
export function replyClockSample(clock) {
  if (!clock || typeof clock.source !== 'string' || !clock.source || !Number.isFinite(clock.time_ms)) return undefined;
  return { source: clock.source, time_ms: clock.time_ms,
    ...(Number.isInteger(clock.generation) && { generation: clock.generation }) };
}
