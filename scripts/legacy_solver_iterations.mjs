// Benchmark-only compatibility for physics artifacts built before PR #196.
// Those binaries read cable path record slot 5 as their solver iteration
// count. The current solver ignores that slot (it is reserved) and chooses its
// own limit. Production code never writes it; only tools that time or record an
// explicitly selected older artifact use this.
export function parseLegacySolverIterations(value) {
  if (value === undefined) return undefined;
  const count = Number(value);
  if (!Number.isInteger(count) || count < 1) throw new Error('--legacy-solver-iterations must be a positive integer');
  return count;
}

export function applyLegacySolverIterations(backend, count) {
  if (count === undefined) return backend;
  const step = backend.transport.step;
  backend.transport.step = dt => {
    backend.refreshMemory();
    for (let p = 0; p < backend.pathIds.length; p++) backend.transport.path(p)[5] = count;
    return step(dt);
  };
  return backend;
}
