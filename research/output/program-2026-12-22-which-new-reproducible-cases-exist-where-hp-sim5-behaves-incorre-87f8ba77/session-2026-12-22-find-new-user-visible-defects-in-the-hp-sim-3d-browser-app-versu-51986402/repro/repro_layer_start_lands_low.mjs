// Deposit a 20 mm square perimeter, 0.8 x 0.4 mm bead, raising the nozzle exactly one bead height per layer.
// Each course is supported by the one below, so every bead centre must sit half a bead below the nozzle.
import { app, report } from './harness.mjs';
const { PrintSurface } = await app('hp-sim-3d/app/printContact.js');
function layers(count, width, height, rise) {
  const surface = new PrintSurface({ width, height });
  const side = 0.02, step = 0.0001, n = Math.round(side / step);
  let time = 0, worst = 0, low = 0;
  for (let layer = 1; layer <= count; layer++) {
    for (let i = 0; i < 4 * n; i++) {
      const r = (i % n) * step, corner = Math.floor(i / n);
      const [x, y] = [[r, 0], [side, r], [side - r, side], [0, side - r]][corner];
      const z = height + (layer - 1) * rise, event = { pos: [x, y, z] };
      surface.deposit(event, time += 0.002);
      const error = z - height / 2 - event.landedPos[2];
      worst = Math.max(worst, error);
      if (layer > 1 && error > height / 2) low += step;
    }
  }
  return { worst: worst * 1000, low: low * 1000 / Math.max(1, count - 1) };
}
const one = layers(1, 0.0008, 0.0004, 0.0004), small = layers(10, 0.0008, 0.0004, 0.0004), big = layers(10, 0.002, 0.001, 0.001);
report([
  ['control, first layer: largest drop below the nozzle gap (mm)', one.worst, 0, 0.001],
  ['0.8 x 0.4 mm bead, 10 layers: largest drop (mm)', small.worst, 0, 0.04],
  ['0.8 x 0.4 mm bead: length per layer drawn one layer low (mm)', small.low, 0, 0.05],
  ['2 x 1 mm bead, 10 layers: largest drop (mm)', big.worst, 0, 0.1],
  ['2 x 1 mm bead: length per layer drawn one layer low (mm)', big.low, 0, 0.05],
]);
