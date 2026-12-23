// The print bed: the one that is drawn, and the one that lines touch.

export const LINE_RADIUS = .00078; // m, as drawn and as it lies on things
export const LINE_FRICTION = .45; // of a braided line on an edge, estimate
// The default bed fits all our machines: at home, their lines clear its edge.
const MARGIN = .15, DEFAULT_SIZE = 1;

// Width and depth (m) of a bed centred on the origin, around the part that is
// loaded, if any.
export function bedSize(bounds) {
  if (!bounds) return { x: DEFAULT_SIZE, y: DEFAULT_SIZE };
  const around = (min, max, least) => Math.max(least, 2 * Math.max(Math.abs(min), Math.abs(max)) + MARGIN);
  return { x: around(bounds.minX, bounds.maxX, .38), y: around(bounds.minY, bounds.maxY, .24) };
}

// Solver contacts are on only where tools touch things too.
export const linesTouch = world => world.getResource('collisionsEnabled') !== false && Boolean(world.getResource('printContact'));
