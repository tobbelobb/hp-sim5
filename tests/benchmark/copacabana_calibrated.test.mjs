// Calibrated, then held-out COPacabana (DaRUS-4614) physics benchmark.
// Fits 7 kinematic/installation nuisance parameters on 20_Std_Load13900 PlaneA
// against the rebuilt WASM solver and scores blind on the 7 other PlaneA runs
// and all 8 100 Hz CircPath trajectories.
import test from 'node:test';
import assert from 'node:assert/strict';
import { cases as circPathCases, readCase, score } from '../../scripts/reference_data/circpath_contract.mjs';
import { simulate } from '../../scripts/reference_data/replay_4614_circpath.mjs';
import {
  TRAIN_EXPERIMENT,
  calibratedLimitFailures,
  runCalibratedHoldout,
} from '../../scripts/reference_data/calibrate_4614_copacabana.mjs';

test('identity calibration matches uncalibrated CircPath replay', () => {
  const recording = readCase(TRAIN_EXPERIMENT);
  const raw = score(recording, simulate(recording.drive));
  const identity = score(recording, simulate(recording.drive, {
    anchorScale: [1, 1, 1],
    homeOffsetM: [0, 0, 0],
    encoderScale: 1,
  }));
  assert.ok(Math.abs(raw.reflector_rms_mm - identity.reflector_rms_mm) < 1e-12);
  assert.ok(Math.abs(raw.reflector_max_mm - identity.reflector_max_mm) < 1e-12);
});

test('calibrated COPacabana holdout stays within physics regression limits', t => {
  const result = runCalibratedHoldout();
  t.diagnostic(JSON.stringify(result));
  assert.equal(result.train_case, TRAIN_EXPERIMENT);
  assert.equal(Object.hasOwn(result.planeA_held_out.cases, TRAIN_EXPERIMENT), false);
  assert.equal(Object.keys(result.planeA_held_out.cases).length, 7);
  assert.equal(Object.keys(result.circpath_held_out.cases).length, circPathCases.length);
  assert.deepEqual(calibratedLimitFailures(result), []);
  assert.equal(result.accepted, true);
});
