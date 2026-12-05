// Project the contributions of a complete set of distal carrying legs onto
// the supplied world-space pull direction. Unknown geometry stays unknown.
export function totalDirectionForceN(distalLegs, direction) {
  const unit = vector => Array.isArray(vector) && vector.length === 3
    && vector.every(Number.isFinite) && Math.abs(Math.hypot(...vector) - 1) <= 1e-8;
  if (!unit(direction) || !distalLegs?.length) return null;
  let total = 0;
  for (const { distal, tension_n, pull_unit_xyz } of distalLegs) {
    if (!distal || !Number.isFinite(tension_n) || tension_n < 0 || !unit(pull_unit_xyz)) return null;
    total += tension_n * direction.reduce((dot, x, i) => dot + x * pull_unit_xyz[i], 0);
  }
  return total;
}
