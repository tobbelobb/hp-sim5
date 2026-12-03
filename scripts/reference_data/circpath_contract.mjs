// The same oracle accepts time-stamped reflector predictions from any implementation.
import fs from 'node:fs';
import { createHash } from 'node:crypto';
import { pathToFileURL } from 'node:url';

const directory = new URL('../../tests/fixtures/reference_data/circpath/', import.meta.url);
const json = name => JSON.parse(fs.readFileSync(new URL(name, directory), 'utf8'));
export const contract = json('contract.json');
export const cases = json(contract.cases).cases;

function readTable(path, columns, caseId) {
  const csv = fs.readFileSync(path, 'utf8');
  if (caseId && !path.pathname.endsWith('/' + caseId + '.' + createHash('sha256').update(csv).digest('hex') + '.csv')) {
    throw Error(`Fixture content does not match manifest for ${caseId}`);
  }
  const [header, ...lines] = csv.trim().split(/\r?\n/);
  if (header !== columns.join(',')) throw Error(`Unexpected columns in ${path}`);
  return lines.map((line, index) => {
    const cells = line.split(',');
    const values = cells.map(Number);
    if (values.length !== columns.length || cells.some(cell => !cell.trim()) || !values.every(Number.isFinite)) {
      throw Error(`Invalid data in ${path} at row ${index + 2}`);
    }
    return values;
  });
}

export function readCase(id) {
  const spec = cases.find(entry => entry.id === id);
  if (!spec) throw Error(`Unknown ${contract.id} case: ${id}`);
  const columns = ['time_s', ...contract.axes.map(axis => `payout_${axis}_m`),
    ...['target', 'tracker', 'tracker_mean', 'controller_pose'].flatMap(signal => Array.from('xyz', a => `${signal}_${a}_m`)),
    'repeatability_m', ...contract.axes.map(axis => `winch_${axis}_logged_N`)];
  const rows = readTable(new URL(spec.fixture, directory), columns, id);
  if (rows.length !== spec.samples || rows.some(([time], i) => Math.abs(time - i / 100) > 1e-8)) {
    throw Error(`Incomplete 100 Hz recording: ${id}`);
  }
  const drive = {
    massKg: spec.mass_kg, initialPosition: spec.initial_position_m,
    initialWinchForces: spec.initial_winch_force_logged_N,
    samples: rows.map(row => ({ time: row[0], payout: row.slice(1, 9) })),
  };
  const observations = rows.map(row => ({
    time: row[0], target: row.slice(9, 12), tracker: row.slice(12, 15),
    mean: row.slice(15, 18), controllerPose: row.slice(18, 21), repeatability: row[21], winchForceLoggedN: row.slice(22),
  }));
  return { spec, drive, observations };
}

export function score({ spec, observations }, prediction) {
  if (observations.length !== prediction.length) throw Error('Prediction must cover the entire recording');
  let squared = 0, controllerSquared = 0, peak = 0, measuredAccuracy = 0, repeatability = 0;
  observations.forEach(({ time, tracker, target, mean, controllerPose, repeatability: spread }, i) => {
    const point = prediction[i];
    if (point.length !== 4 || !point.every(Number.isFinite) || Math.abs(point[0] - time) > 1e-8) {
      throw Error(`Invalid prediction at ${time} s`);
    }
    const error = Math.hypot(...point.slice(1).map((x, k) => x - tracker[k])) * 1000;
    squared += error ** 2;
    controllerSquared += controllerPose.reduce((sum, x, k) => sum + (x - tracker[k]) ** 2, 0);
    peak = Math.max(peak, error);
    measuredAccuracy = Math.max(measuredAccuracy, 1000 * Math.hypot(...target.map((x, k) => x - mean[k])));
    repeatability = Math.max(repeatability, spread * 1000);
  });
  return { case: spec.id, samples: observations.length, reflector_rms_mm: Math.sqrt(squared / observations.length),
    controller_pose_rms_mm: 1000 * Math.sqrt(controllerSquared / observations.length),
    reflector_max_mm: peak, landmark_mean_path_error_mm: measuredAccuracy,
    landmark_repeatability_mm: repeatability,
    publication_alignment: spec.publication_alignment };
}

export function checkLimits(result, layer) {
  const { limits, regression } = contract.layers[layer];
  const baseline = regression?.cases[result.case];
  if (regression && !baseline) throw Error(`Missing ${layer} reference run for ${result.case}`);
  for (const [metric, absoluteLimit] of Object.entries(limits)) {
    const limit = regression
      ? Math.min(absoluteLimit, baseline[metric] + regression.margin_mm[metric])
      : absoluteLimit;
    if (!(result[metric] <= limit)) throw Error(`${result.case}: ${metric} = ${result[metric]} exceeds ${limit}`);
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const [, , id, path, layer] = process.argv;
  const result = score(readCase(id), readTable(path, contract.prediction_columns));
  console.log(JSON.stringify(result, null, 2));
  if (layer) checkLimits(result, layer);
}
