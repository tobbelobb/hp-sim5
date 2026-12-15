import { existsSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { collectSweepData, MACHINE_CONFIGS } from '../../behaviors/sweep_data_collection.mjs';
import { tuneForce } from '../../behaviors/force_tuning.mjs';
import { collectWithSlipRecovery } from '../../behaviors/slip_recovery.mjs';
import { UnmeasurableSweepError } from '../../behaviors/spool_reserve.mjs';
import { returnMotorsToOrigin } from '../../primitives/uncalibrated_actions.mjs';

jest.mock('../../behaviors/force_tuning.mjs', () => ({
  ...jest.requireActual('../../behaviors/force_tuning.mjs'),
  tuneForce: jest.fn(),
}));
jest.mock('../../behaviors/slip_recovery.mjs', () => ({
  ...jest.requireActual('../../behaviors/slip_recovery.mjs'),
  collectWithSlipRecovery: jest.fn(),
}));
jest.mock('../../primitives/uncalibrated_actions.mjs', () => ({
  ...jest.requireActual('../../primitives/uncalibrated_actions.mjs'),
  waitForStableEncoders: jest.fn().mockResolvedValue(undefined),
  getCurrentLengths: jest.fn().mockResolvedValue([1, 2, 3, 0]),
  returnMotorsToOrigin: jest.fn().mockResolvedValue(undefined),
}));

function interruptedCollection(outputFile, args = {}, interrupt = true) {
  const send = async line => {
    if (line.startsWith('M569.4') && interrupt) throw new Error('collection interrupted after tuning');
    if (line === 'M666') return { reply: 'M666 R30:30:30:30 Q0 U1:1:1:1 O1:1:1:1 S20000' };
    return { reply: '' };
  };
  return collectSweepData(send, {
    args: { outputFile, maxSweeps: 1, sensorCollectionForce: 1, ...args },
    machineType: 'hangprinter_3', machineConfig: MACHINE_CONFIGS.hangprinter_3,
    motorIds: ['40.0', '41.0', '42.0', '43.0'], speedup: 1,
  });
}

beforeEach(() => {
  tuneForce.mockReset();
  collectWithSlipRecovery.mockReset();
  returnMotorsToOrigin.mockReset().mockResolvedValue(undefined);
});

test.each(['', '0', '-1', 'Infinity', '4000junk'])('rejects invalid feed %j before tuning', async feed => {
  await expect(interruptedCollection('unused', { feed })).rejects.toThrow('--feed');
  expect(tuneForce).not.toHaveBeenCalled();
});

test.each([
  [{ jointSweeps: true }, 6000, 1400],
  [{ jointSweeps: true, feed: '1200' }, 1200, 1200],
  [{}, 1400, 1400],
])('planned returns and rejection recovery respect the collection feed for %j', async (args, planned, recovery) => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'sweep-feed-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockRejectedValue(new UnmeasurableSweepError('No coupled interval'));
  try {
    await interruptedCollection(outputFile, {
      fixedTargets: '0,0', completedSweeps: 3, returnToOrigin: true, ...args,
    }, false);
    expect(tuneForce.mock.calls[0][2]).toMatchObject({ feed: recovery, returnFeed: planned });
    const returns = returnMotorsToOrigin.mock.calls.map(([, options]) => options);
    expect(returns[0].feed).toBe(recovery);
    expect(returns[0].returnFeed).toBeUndefined();
    expect(returns[1]).toMatchObject({ feed: recovery, returnFeed: planned });
  } finally { rmSync(directory, { recursive: true, force: true }); }
});

test.each([
  ['hangprinter_3', null, 1400],
  ['hangprinter_5', null, 2400],
  ['hangprinter_5', '900', 900],
])('joint positioning limits the first move on %s with feed %s', async (machineType, feed, expected) => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'sweep-position-'));
  const machineConfig = MACHINE_CONFIGS[machineType];
  const motorIds = machineConfig.axes.map((_, i) => `${40 + i}.0`);
  const send = async line => {
    if (line === 'M666') return { reply: `M666 R${motorIds.map(() => 30).join(':')} Q0 S20000` };
    if (line.startsWith('G1 H2')) throw new Error(`first move: ${line}`);
    return { reply: '' };
  };
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockImplementationOnce((_, collect, forces) => collect(forces, 0));
  try {
    await expect(collectSweepData(send, {
      args: { outputFile: path.join(directory, 'sweeps.json'), jointSweeps: true, feed, maxSweeps: 1,
        maxTravelMm: 100, sensorCollectionForce: 1 },
      machineType, machineConfig, motorIds, speedup: 1,
    })).rejects.toThrow(new RegExp(`first move: G1 H2 .* F${expected}$`));
  } finally { rmSync(directory, { recursive: true, force: true }); }
});

test.each([null, '75'])('joint startup sizes from force tuning unless travel is explicit (%s)', async maxTravelMm => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'sweep-travel-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2,
    tuningMeta: { active_anchor: 1, d_max_deg: 360 } });
  collectWithSlipRecovery.mockResolvedValue({
    forces: { forceLow: .01, forceMid: .2, forceMax: 2 }, dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [],
  });
  try {
    await interruptedCollection(outputFile, { jointSweeps: true, maxTravelMm }, false);
    const dataset = JSON.parse(readFileSync(outputFile, 'utf8'));
    const step = maxTravelMm ? 75 : 30 * Math.PI;
    expect(dataset.config.max_travel_mm).toBeCloseTo(step);
    expect(dataset.sweeps[0].fixed_lengths[1]).toBeCloseTo(-step / 2);
    expect(returnMotorsToOrigin).not.toHaveBeenCalled();
  } finally { rmSync(directory, { recursive: true, force: true }); }
});

test.each([
  [{ forceBaseRadii: '29' }, 0], [{ forceBuildupFactor: 0 }, 0], [{ complianceProbe: '2,3,1' }, 0.01],
  [{}, 0, ''], [{}, 0, 'S0'],
])('joint collection stops before motor commands or spool writes for %j Q%s', async (args, buildup, stiffness = 'S20000') => {
  const sent = [];
  const send = async line => {
    sent.push(line);
    return { reply: `M666 R30:30:30:30 Q${buildup} U1:1:1:1 O1:1:1:1 ${stiffness}` };
  };
  await expect(collectSweepData(send, {
    args: { jointSweeps: true, ...args },
    machineType: 'hangprinter_3', machineConfig: MACHINE_CONFIGS.hangprinter_3,
    motorIds: ['40.0', '41.0', '42.0', '43.0'], speedup: 1,
  })).rejects.toThrow(/Joint (calibration|buildup)/);
  expect(sent).toEqual(['M666']);
});

test.each([false, true])('only resolved later boundary failures become rejected-probe evidence, later=%s', async later => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'probe-rejection-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockRejectedValue(new UnmeasurableSweepError('No coupled interval', { retained_points: 0 }));
  try {
    const pending = interruptedCollection(outputFile, { fixedTargets: '0,0', completedSweeps: later ? 3 : 0 }, false);
    if (later) {
      await pending;
      const dataset = JSON.parse(readFileSync(outputFile, 'utf8'));
      expect(dataset.sweeps).toEqual([]);
      expect(dataset.acquisition_rejections).toHaveLength(1);
      expect(dataset.acquisition_rejections[0]).toMatchObject({ fixed_anchors: [0,3], fixed_lengths: [0,0], reason: 'No coupled interval' });
      expect(returnMotorsToOrigin).toHaveBeenCalledTimes(1);
    } else {
      await expect(pending).rejects.toThrow('No coupled interval');
      expect(existsSync(outputFile)).toBe(false);
    }
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test('failed return to origin aborts without publishing a boundary', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'probe-return-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockRejectedValue(new UnmeasurableSweepError('No coupled interval'));
  returnMotorsToOrigin.mockRejectedValueOnce(new Error('Return failed'));
  try {
    await expect(interruptedCollection(outputFile, { fixedTargets: '0,0', completedSweeps: 3 }, false)).rejects.toThrow('Return failed');
    expect(existsSync(outputFile)).toBe(false);
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test('ordinary collector errors never masquerade as learned reach boundaries', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'probe-transport-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockRejectedValue(new Error('Transport disconnected'));
  try {
    await expect(interruptedCollection(outputFile, { fixedTargets: '0,0', completedSweeps: 3 }, false)).rejects.toThrow('Transport disconnected');
    expect(existsSync(outputFile)).toBe(false);
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test.each([1, 2])('ordinary return failures abort collection with maxSweeps=%s', async maxSweeps => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'ordinary-return-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockResolvedValue({ forces: { forceLow: .01, forceMid: .2, forceMax: 2 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [] });
  returnMotorsToOrigin.mockRejectedValue(new Error('Return movement failed'));
  try {
    await expect(interruptedCollection(outputFile, { fixedTargets: '0,0', maxSweeps, returnToOrigin: true }, false))
      .rejects.toThrow('Return movement failed');
    // A final-return failure retains measurement evidence; a between-sweep
    // failure never publishes a completed multi-sweep dataset.
    expect(existsSync(outputFile)).toBe(maxSweeps === 1);
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test.each([false, true])('preserves completed tuning before a later failure, tuning_failed=%s', async tuningFailed => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'force-checkpoint-'));
  const outputFile = path.join(directory, 'nested', 'sweeps.json');
  tuneForce.mockResolvedValue({
    forceLow: .0124, forceMid: .248, forceMax: 2.61,
    tuningMeta: { method: 'incremental-compliance', tuning_failed: tuningFailed, noise_sigma_deg: [.02, .03, .02, 0] },
  });
  try {
    await expect(interruptedCollection(outputFile, { sensorCollectionForce: null })).rejects.toThrow('collection interrupted after tuning');
    const checkpoint = JSON.parse(readFileSync(`${outputFile}.force-tuning.json`, 'utf8'));
    expect(checkpoint.stage).toBe(tuningFailed
      ? 'force_tuning_failed_fallback_selected' : 'force_tuning_complete_before_sweeps');
    expect(checkpoint.machine_type).toBe('hangprinter_3');
    expect(checkpoint.m666.R).toEqual([30, 30, 30, 30]);
    expect(checkpoint.requested_sensor_collection_force_n).toBeNull();
    expect(checkpoint.sensor_collection_force_n).toBe(1.24);
    expect(checkpoint.force_tuning).toMatchObject({
      force_low_n: .0124, force_mid_n: .248, force_max_n: 2.61,
      method: 'incremental-compliance', tuning_failed: tuningFailed,
    });
    expect(existsSync(outputFile)).toBe(false);
    expect(existsSync(`${outputFile}.force-tuning.json.tmp`)).toBe(false);
    expect(tuneForce).toHaveBeenCalledTimes(1);
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test('manual forces replace stale automatic metadata without running tuning', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'force-checkpoint-'));
  const outputFile = path.join(directory, 'sweeps.json');
  writeFileSync(`${outputFile}.force-tuning.json`, JSON.stringify({ force_tuning: { auto_tuned: true } }));
  try {
    await expect(interruptedCollection(outputFile, { forceLow: .01, forceMid: .05, forceMax: .5 }))
      .rejects.toThrow('collection interrupted after tuning');
    expect(tuneForce).not.toHaveBeenCalled();
    const checkpoint = JSON.parse(readFileSync(`${outputFile}.force-tuning.json`, 'utf8'));
    expect(checkpoint.stage).toBe('manual_force_selection_before_sweeps');
    expect(checkpoint.force_tuning).toMatchObject({ auto_tuned: false, method: 'manual', force_low_n: .01, force_mid_n: .05, force_max_n: .5 });
    expect(checkpoint.force_tuning.tuned_at).toBeUndefined();
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test('stops before collection when the checkpoint cannot be written', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'force-checkpoint-'));
  const blocked = path.join(directory, 'blocked');
  writeFileSync(blocked, 'existing file');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .25, forceMax: 2 });
  try {
    await expect(interruptedCollection(path.join(blocked, 'sweeps.json'))).rejects.toMatchObject({ code: 'EEXIST' });
    expect(tuneForce).toHaveBeenCalledTimes(1);
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test('final dataset records recovered forces while checkpoint retains the earlier selection', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'force-checkpoint-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .0124, forceMid: .248, forceMax: 2.61 });
  collectWithSlipRecovery.mockResolvedValue({
    forces: { forceLow: .0124, forceMid: .3, forceMax: 3, sensorCollectionForce: 1.5 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [],
  });
  try {
    await interruptedCollection(outputFile, { fixedTargets: '0,0' }, false);
    const checkpoint = JSON.parse(readFileSync(`${outputFile}.force-tuning.json`, 'utf8'));
    const dataset = JSON.parse(readFileSync(outputFile, 'utf8'));
    expect(checkpoint.force_tuning).toMatchObject({ force_mid_n: .248, force_max_n: 2.61, pullout_force_n: 2.61 });
    expect(dataset.config.force_tuning).toMatchObject({ force_mid_n: .3, force_max_n: 3, pullout_force_n: 3 });
    expect(dataset.config.force_tuning.tuned_at).toBe(checkpoint.force_tuning.tuned_at);
    expect(dataset.sweeps[0].metadata.sensor_force_n).toBe(1.5);
    expect(checkpoint.requested_sensor_collection_force_n).toBe(1);
    expect(checkpoint.sensor_collection_force_n).toBe(1);
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test.each([
  [{ noiseSamples: 4 }, 8, 8],
  [{ noiseMinSamples: 20 }, 20, 20],
  [{ noiseSamples: 12, noiseMinSamples: 4 }, 12, 4],
])('collection with %j requests enough samples for its evidence minimum', async (options, count, minimum) => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'projection-mode-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .0124, forceMid: .248, forceMax: 2.61 });
  collectWithSlipRecovery.mockResolvedValue({
    forces: { forceLow: .0124, forceMid: .248, forceMax: 2.61 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [],
  });
  try {
    await interruptedCollection(outputFile, { fixedTargets: '0,0', ...options }, false);
    const dataset = JSON.parse(readFileSync(outputFile, 'utf8'));
    expect(dataset.config.noise_model.project_zero_tension).toBe(false);
    expect(dataset.config.encoder_noise).toMatchObject({ sample_count: count, min_samples: minimum });
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test('selects relative coordinates before RRF motion starts', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'relative-moves-'));
  const sent = [];
  tuneForce.mockResolvedValue({ forceLow: .0124, forceMid: .248, forceMax: 2.61 });
  collectWithSlipRecovery.mockResolvedValue({
    forces: { forceLow: .0124, forceMid: .248, forceMax: 2.61 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [],
  });
  const send = async line => {
    sent.push(line);
    if (line === 'M666') return { reply: 'M666 R30:30:30:30 Q0 U1:1:1:1 O1:1:1:1' };
    return { reply: '' };
  };
  try {
    await collectSweepData(send, {
      args: { outputFile: path.join(directory, 'sweeps.json'), maxSweeps: 1, sensorCollectionForce: 1, fixedTargets: '0,0' },
      machineType: 'hangprinter_3', machineConfig: MACHINE_CONFIGS.hangprinter_3,
      motorIds: ['40.0', '41.0', '42.0', '43.0'], speedup: 1,
    });
    expect(sent.indexOf('G91')).toBeGreaterThanOrEqual(0);
    expect(sent.indexOf('G91')).toBeLessThan(sent.findIndex(line => line.startsWith('M569.4')));
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});

test('the dataset records RRF steps per mm, which sets the step tolerance of drive tracking', async () => {
  // M92 was once parsed like M666, which turned "X: 16.977" into an empty list and
  // left drive tracking stricter than one 0.059 mm motor step.
  const directory = mkdtempSync(path.join(os.tmpdir(), 'probe-m92-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockRejectedValue(new UnmeasurableSweepError('No coupled interval', { retained_points: 0 }));
  const send = async line => {
    if (line === 'M666') return { reply: 'M666 R30:30:30:30 Q0 U1:1:1:1 O1:1:1:1' };
    if (line === 'M92') return { reply: 'Steps/mm: X: 16.977, Y: 16.977, Z: 33.954, U: 16.977, E: 95.922' };
    return { reply: '' };
  };
  try {
    await collectSweepData(send, {
      args: { outputFile, maxSweeps: 1, sensorCollectionForce: 1, fixedTargets: '0,0', completedSweeps: 3 },
      machineType: 'hangprinter_3', machineConfig: MACHINE_CONFIGS.hangprinter_3,
      motorIds: ['40.0', '41.0', '42.0', '43.0'], speedup: 1,
    });
    const { config } = JSON.parse(readFileSync(outputFile, 'utf8'));
    expect(config.m92).toEqual({ X: 16.977, Y: 16.977, Z: 33.954, U: 16.977, E: 95.922 });
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test.each(['klipper', 'rrf'])('HP3 planned returns preserve the sequential force on %s', async firmware => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'hp3-return-'));
  const machineConfig = MACHINE_CONFIGS.hangprinter_3;
  const motorIds = ['40.0', '41.0', '42.0', '43.0'];
  const mmPerDeg = Math.PI / 6; // M666 reports a 30 mm radius and direct, single-line drives.
  const lengths = [10, 20, 0, 0];
  const commands = [];
  let nowMs = 0;
  const send = async line => {
    commands.push(line);
    if (line === 'M666') return { reply: 'M666 R30:30:30:30 Q0 U1:1:1:1 O1:1:1:1' };
    if (line.startsWith('M569.3')) return { reply: lengths.map(mm => mm / mmPerDeg).join(' ') };
    const move = line.match(/^G1 H2 ([A-Z])(-?[\d.]+) F[\d.]+$/);
    // Let both coordinated RRF attempts fall short so the collector exercises sequential fallback.
    if (move) lengths[machineConfig.axes.indexOf(move[1])] += Number(move[2]);
    return { reply: '' };
  };
  send.firmware = firmware;
  send.simulationClock = { now: () => nowMs, sleep: async ms => { nowMs += ms; } };
  const returnCommands = [];
  const actualReturn = jest.requireActual('../../primitives/uncalibrated_actions.mjs').returnMotorsToOrigin;
  returnMotorsToOrigin.mockImplementation(async (sendFn, options) => {
    lengths.splice(0, lengths.length, 10, 20, 0, 0);
    const start = commands.length;
    await actualReturn(sendFn, options);
    returnCommands.push(commands.slice(start));
  });
  collectWithSlipRecovery.mockResolvedValue({
    forces: { forceLow: .01, forceMid: .2, forceMax: 2 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [],
  });
  try {
    await collectSweepData(send, {
      args: { outputFile: path.join(directory, 'sweeps.json'), maxSweeps: 2, fixedTargets: '0,0',
        forceLow: .01, forceMid: .2, forceMax: 2, returnToOrigin: true },
      machineType: 'hangprinter_3', machineConfig, motorIds, speedup: 1,
    });
    const [x, y] = machineConfig.axes;
    const modes = forces => `M569.4 P${motorIds.join(':')} T${forces}`;
    const hold = modes('0.0:0.0:0.0:0.0');
    const coordinatedMove = `G1 H2 ${x}-10.000 ${y}-20.000 F1565.248`;
    const expected = [
      ...(firmware === 'rrf' ? [hold, coordinatedMove, hold, hold, coordinatedMove, hold] : []),
      hold,
      modes('1:0.0:0.0:1'), `G1 H2 ${y}-20.000 F1400`, hold,
      modes('0.0:0.0:1:1'), `G1 H2 ${x}-10.000 F1400`, hold,
      modes('0.0:1:0.0:1'), hold,
      modes('0.0:1:1:0.0'), hold,
    ];
    expect(returnCommands.map(trace => trace.filter(line => /^(M569\.4|G1 H2) /.test(line))))
      .toEqual([expected, expected]);
  } finally { rmSync(directory, { recursive: true, force: true }); }
});

test.each([1, 2])('redundant-machine returns keep the top held and other low winches compliant, maxSweeps=%s', async maxSweeps => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'hp5-return-'));
  collectWithSlipRecovery.mockResolvedValue({ forces: { forceLow: .01, forceMid: .2, forceMax: 2 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [] });
  const send = async line => ({ reply: line === 'M666'
    ? 'M666 R30:30:30:30:30 Q0 U2:2:2:2:4 O1:1:1:1:1' : '' });
  try {
    await collectSweepData(send, {
      args: { outputFile: path.join(directory, 'sweeps.json'), maxSweeps, fixedTargets: '0,0',
        forceLow: .01, forceMid: .2, forceMax: 2, returnToOrigin: true },
      machineType: 'hangprinter_5_pulley_reduced', machineConfig: MACHINE_CONFIGS.hangprinter_5_pulley_reduced,
      motorIds: ['40.0', '41.0', '42.0', '43.0', '44.0'], speedup: 1,
    });
    expect(returnMotorsToOrigin).toHaveBeenCalledTimes(maxSweeps);
    for (const [, options] of returnMotorsToOrigin.mock.calls) {
      expect(options).toMatchObject({ midForce: .01, forbiddenForceAnchors: [4], returnFirstAnchors: [4] });
    }
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test('held lengths are the targets the fixed error angles refer to, not a later encoder read', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'held-lengths-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  const point = { l_drive: 10, l_sensor: 20, fixed_error_angles_deg: [0.1, null, null, -0.1] };
  collectWithSlipRecovery.mockResolvedValue({ dataPoints: [point], recoveries: [], spoolReserve: {},
    forces: { forceMid: .2, forceMax: 2, sensorCollectionForce: 1 } });
  try {
    // The mocked encoders read [1, 2, 3, 0] after the sweep: the held lines drifted from the targets.
    await interruptedCollection(outputFile, { fixedTargets: '5,-7' }, false);
    const dataset = JSON.parse(readFileSync(outputFile, 'utf8'));
    expect(dataset.sweeps[0].fixed_lengths).toEqual([5, -7]);
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test('the saved spool trace includes the return to origin', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'return-trace-'));
  const outputFile = path.join(directory, 'sweeps.json');
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockResolvedValue({ forces: { forceLow: .01, forceMid: .2, forceMax: 2 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [] });
  const send = async line => ({ reply: line === 'M666' ? 'M666 R30:30:30:30 Q0 U1:1:1:1 O1:1:1:1' : '' });
  send.spoolTrace = { session_id: 's1', read_count: 1, read: [0] };
  returnMotorsToOrigin.mockImplementation(async () => { send.spoolTrace.read_count = 2; send.spoolTrace.read.push(1); });
  try {
    await collectSweepData(send, {
      args: { outputFile, maxSweeps: 1, sensorCollectionForce: 1, fixedTargets: '0,0', returnToOrigin: true },
      machineType: 'hangprinter_3', machineConfig: MACHINE_CONFIGS.hangprinter_3,
      motorIds: ['40.0', '41.0', '42.0', '43.0'], speedup: 1,
    });
    const [trace] = JSON.parse(readFileSync(outputFile, 'utf8')).spool_trace;
    expect(trace).toMatchObject({ session_id: 's1', read_count: 2, read: [0, 1] });
  } finally { rmSync(directory, {recursive: true, force: true}); }
});

test.each([[undefined, 0, true], [1.5, 0, false], [undefined, 3, false]])(
  'matched pairs refuse a profile without an extra sensor load before motion, extra=%s completed=%s',
  async (extra, completedSweeps, refused) => {
    const directory = mkdtempSync(path.join(os.tmpdir(), 'matched-pairs-'));
    const profile = path.join(directory, 'profile.json');
    writeFileSync(profile, JSON.stringify([{ drive_mm: [-600, 0], force_n: [1, 3], extra_sensor_force_n: extra }]));
    collectWithSlipRecovery.mockRejectedValue(new Error('collection reached'));
    const send = async line => ({ reply: line === 'M666' ? 'M666 R30:30:30:30:30 Q0 U2:2:2:2:4 O1:1:1:1:1' : '' });
    try {
      const pending = collectSweepData(send, {
        args: { outputFile: path.join(directory, 'sweeps.json'), maxSweeps: 1, fixedTargets: '0,0',
          forceLow: .01, forceMid: .2, forceMax: 2, matchedPairs: true, completedSweeps, sensorForceProfile: profile },
        machineType: 'hangprinter_5_pulley_reduced', machineConfig: MACHINE_CONFIGS.hangprinter_5_pulley_reduced,
        motorIds: ['40.0', '41.0', '42.0', '43.0', '44.0'], speedup: 1,
      });
      await expect(pending).rejects.toThrow(refused ? 'needs extra_sensor_force_n' : /./);
      expect(collectWithSlipRecovery).toHaveBeenCalledTimes(refused ? 0 : 1);
    } finally { rmSync(directory, { recursive: true, force: true }); }
  });

test('collector probe geometry is supplied by the estimator, independently of M669 anchors', async () => {
  const directory = mkdtempSync(path.join(os.tmpdir(), 'autocal-hardware-ingress-'));
  const estimated = [[0, -1800, -270], [1600, 900, -310], [-1660, 950, -250], [0, 0, 1920]];
  tuneForce.mockResolvedValue({ forceLow: .01, forceMid: .2, forceMax: 2 });
  collectWithSlipRecovery.mockResolvedValue({
    forces: { forceLow: .01, forceMid: .2, forceMax: 2 },
    dataPoints: [{ l_drive: 1, l_sensor: 2 }], recoveries: [],
  });
  const commands = [];
  try {
    for (const [prefix, anchors] of [['nominal', 'A0:-1900:-280 D0:0:1900'], ['wrong', 'A900:-1200:200 D700:9:3100']]) {
      const sent = [];
      const send = async line => {
        sent.push(line);
        if (line === 'M666') return { reply: 'M666 R30:30:30:30 Q0 U1:1:1:1 O1:1:1:1' };
        if (line === 'M669') return { reply: `M669 ${anchors} R0:0:0:0` };
        return { reply: '' };
      };
      commands.push(sent);
      const outputFile = path.join(directory, `${prefix}.json`);
      await collectSweepData(send, {
        args: { outputFile, maxSweeps: 1, sensorCollectionForce: 1, fixedTargets: '0,0',
          complianceProbe: '2,3,1', probeAnchors: estimated },
        machineType: 'hangprinter_3', machineConfig: MACHINE_CONFIGS.hangprinter_3,
        motorIds: ['40.0', '41.0', '42.0', '43.0'], speedup: 1,
      });
      const dataset = JSON.parse(readFileSync(outputFile, 'utf8'));
      expect(dataset.config.m669).toEqual({ R: [0, 0, 0, 0] });
    }
    expect(commands[0]).toEqual(commands[1]);
  } finally {
    rmSync(directory, { recursive: true, force: true });
  }
});
