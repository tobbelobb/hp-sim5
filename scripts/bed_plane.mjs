// Only a physical clearance failure counts against an accepted calibration.
// Malformed data and missing motion remain errors in the benchmark itself.
export class ProbeContact extends Error {
  constructor(readings, point) {
    super(`Bed probe clearance ${point.gap} mm at X${point.x} Y${point.y} (step ${point.step})`);
    this.readings = readings;
  }
}

// Fit the plane z = xSlope*x + ySlope*y + offset in commanded millimetres.
// A positive value means the nozzle has less clearance than commanded.
// Only the probe gap and command are available here, never the scene layout.
export function fitBedPlane(readings) {
  const mean = f => readings.reduce((sum, p) => sum + f(p), 0) / readings.length;
  const error = p => p.z - p.gap;
  if (readings.length < 3 || readings.some(p => ![p.x, p.y, p.z, p.gap].every(Number.isFinite))) {
    throw new Error('Invalid bed probe readings');
  }
  const x = mean(p => p.x), y = mean(p => p.y);
  const xx = mean(p => (p.x - x) ** 2), yy = mean(p => (p.y - y) ** 2);
  const xy = mean(p => (p.x - x) * (p.y - y));
  const xz = mean(p => (p.x - x) * error(p)), yz = mean(p => (p.y - y) * error(p));
  const det = xx * yy - xy * xy;
  if (!(det > 1e-10 * xx * yy)) throw new Error('Collinear bed probe positions');
  const contact = readings.find(p => p.gap <= 0);
  if (contact) throw new ProbeContact(readings, contact);
  const xSlope = (xz * yy - yz * xy) / det;
  const ySlope = (yz * xx - xz * xy) / det;
  const offset = mean(error) - x * xSlope - y * ySlope;
  const residuals = readings.map(p => error(p) - xSlope * p.x - ySlope * p.y - offset);
  return { xSlope, ySlope, offset, residuals };
}

// RRF bilinear interpolation reproduces an affine function exactly. Extend
// to the full 240 mm reach of the benchmark to avoid clipping on high moves.
export function heightMap({ xSlope, ySlope, offset }) {
  const grid = [-250, 250];
  return [
    'RepRapFirmware height map file v2',
    'axis0,axis1,min0,max0,min1,max1,radius,spacing0,spacing1,num0,num1',
    'X,Y,-250,250,-250,250,-1,500,500,2,2',
    ...grid.map(y => grid.map(x => (offset + x * xSlope + y * ySlope).toFixed(6)).join(',')),
    '',
  ].join('\n');
}

// Simulate a non-contact gauge over the flat bed. The simulator samples the
// nozzle clearance only in the dwell after each probe move, before printing.
export function surveyBed(samples, dt, homeStep, moves) {
  const ends = [];
  const gap = Math.round(.15 / dt);
  for (let step = homeStep + gap; step < samples.length; step++) {
    if (!samples[step][4]) continue;
    if (!ends.length || step - ends.at(-1) > gap) ends.push(step);
    else ends[ends.length - 1] = step;
  }
  if (ends.length !== moves.length || ends.at(-1) + gap >= samples.length) {
    throw new Error(`Incomplete bed survey at step ${samples.length}: ${ends.join(', ')}`);
  }
  const readings = moves.map(([x, y, z], i) => {
    const step = ends[i] + gap;
    return { x, y, z, step, gap: Math.round(samples[step][3] * 100) / 100 };
  });
  return { readings, plane: fitBedPlane(readings), map_step: samples.length };
}
