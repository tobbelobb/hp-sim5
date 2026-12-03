import fs from 'node:fs';
import { cases, contract, readCase, score, checkLimits } from '../../../scripts/reference_data/circpath_contract.mjs';

test('every CircPath phenomenon links back to the executable case from its implementation row', () => {
  const map = fs.readFileSync(new URL('../../../PHYSICS_implementation_map.md', import.meta.url), 'utf8');
  const ids = map.split('\n').filter(line => /^\| [A-Z]\d+ \|/.test(line) &&
    line.includes('(tests/fixtures/reference_data/circpath/contract.json)')).map(row => row.split('|')[1].trim());
  expect(ids.sort()).toEqual([...contract.phenomena].sort());
});

test('both payloads have all four control modes and complete measured trajectories', () => {
  expect(cases).toHaveLength(8);
  expect(new Set(cases.map(entry => entry.id)).size).toBe(8);
  for (const mass of [13.9, 29.1]) {
    expect(cases.filter(c => c.mass_kg === mass).map(c => c.mode).sort()).toEqual(['APC25', 'APC50', 'APC75', 'STD']);
  }
  for (const spec of cases) {
    const { drive, observations } = readCase(spec.id);
    expect(spec.samples).toBe(597);
    expect(spec.tracker_laps).toBe(10);
    expect(spec.initial_winch_force_logged_N).toHaveLength(8);
    expect(spec.initial_winch_force_logged_N.every(f => Number.isFinite(f) && f >= 0)).toBe(true);
    expect(observations[0].winchForceLoggedN).toEqual(spec.initial_winch_force_logged_N);
    expect(drive.samples[0].payout).toEqual(Array(8).fill(0));
    expect(spec.publication_alignment.repeatability_segments).toBeGreaterThan(1);
    expect(Math.max(...observations.map(r => r.tracker[0])) - Math.min(...observations.map(r => r.tracker[0]))).toBeGreaterThan(1.6);
  }
});

test('a known reflector bias scores in mm, and missing or shifted predictions fail', () => {
  const recording = readCase('20_Std_Load13900');
  const prediction = recording.observations.map(({ time, tracker: [x, y, z] }) => [time, x + .1, y, z]);
  const result = score(recording, prediction);
  expect(result.reflector_rms_mm).toBeCloseTo(100, 8);
  expect(result.reflector_max_mm).toBeCloseTo(100, 8);
  expect(() => checkLimits(result, 'hp-sim-3d')).toThrow(/exceeds/);
  expect(() => score(recording, prediction.slice(1))).toThrow(/entire recording/);
  prediction[1][0] += .01;
  expect(() => score(recording, prediction)).toThrow(/Invalid prediction/);
});

test.each([[13.9, 52, 30], [29.1, 58, 55]])(
  'publication-aligned measurements recover the reported APC75 improvements at %s kg',
  (mass, accuracyGain, repeatabilityGain) => {
    const metrics = mode => cases.find(c => c.mass_kg === mass && c.mode === mode).publication_alignment;
    const standard = metrics('STD');
    const apc = metrics('APC75');
    // The text reports rounded improvements. Allow three percentage points
    // for the registration and sample segmentation used in the replication scripts.
    for (const [metric, gain] of [['accuracy_mm', accuracyGain], ['repeatability_mm', repeatabilityGain]]) {
      const measuredGain = 100 * (1 - apc[metric] / standard[metric]);
      expect(Math.abs(measuredGain - gain)).toBeLessThan(3);
    }
  },
);

test('the per-case envelope rejects loss of the measured unloaded STD improvement', () => {
  const recording = readCase('20_Std_Load13900');
  const rigid = score(recording, recording.observations.map(row => [row.time, ...row.controllerPose]));
  const { limits, regression } = contract.layers['hp-sim-3d'];
  expect(rigid.reflector_rms_mm).toBeLessThan(limits.reflector_rms_mm);
  expect(rigid.reflector_max_mm).toBeLessThan(limits.reflector_max_mm);
  expect(() => checkLimits(rigid, 'hp-sim-3d')).toThrow(/exceeds/);
  expect(Object.keys(regression.cases).sort()).toEqual(cases.map(c => c.id).sort());
});
