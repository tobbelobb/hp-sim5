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

// Old hosts packed the count into each path record once, when the paths were
// created, and the engine read it from its own copy from then on. Doing the
// same here keeps the timed step loop identical for old and new artifacts:
// the count is set while packing, never per step.
export function applyLegacySolverIterations(backend, count) {
  if (count === undefined) return backend;
  const create = backend.transport.create;
  backend.transport.create = (bodies, paths, pathCount) => {
    // Packed layout: [record length, ...record] for each path.
    for (let p = 0, offset = 0; p < pathCount; p++, offset += 1 + paths[offset]) paths[offset + 1 + 5] = count;
    return create(bodies, paths, pathCount);
  };
  return backend;
}
