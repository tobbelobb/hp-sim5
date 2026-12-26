import { performForceSweep, pulloutDeceleration, sensorForceAt, sensorForceProfileFor } from '../../behaviors/sweep_data_collection.mjs';
import { EncoderStabilityTimeoutError, FixedAnchorDriftError } from '../../primitives/uncalibrated_actions.mjs';

// Endpoint travel may continue indefinitely under force. Measurements must still
// settle after the drive is held, and every fixed-anchor reading stays guarded.
function movingPullout({
  feed = 1400, recoveryFeed = feed, slowAfterMm = Infinity, jointSweeps = false, fixedDrift = false,
  measurementDrift = false, transportError = null, stalled = false, preparationDrift = false,
  sensorForceProfile = null, sensorSpoolGearRatio = 1, probeSpoolReserve = false,
  pulloutLimit = Infinity, sensorGain = 4, meanCrossing = false, forceLosesCoupling = false,
  sweepPoints = 2, driveStepMm = 0, stepMmByAnchor = [], extraGain = null,
  firstMoveElasticRelaxMm = 0, probeReturnErrorMm = 0, driveScale = 1, matchedPairs = false,
} = {}) {
  let now = 0;
  let modes = preparationDrift ? [0, 2.4, 2.4, 0] : [0, 0, 0, 0];
  let preparing = preparationDrift;
  let angles = extraGain === null ? [0, 0, 0, 0] : [0, 0, 0, 0, 0];
  let driveMovesSeen = 0;
  const commands = [];
  const points = [];
  let lastSleepMs = null, noiseBatch = 0;
  const send = async line => {
    commands.push({ line, now });
    if (line.startsWith('M569.4')) {
      modes = line.split(' T')[1].split(':').map(Number);
      if (forceLosesCoupling && modes[2] > 2.5) angles[2] = 600.5;
      preparing = false;
    }
    if (line.startsWith('M569.3')) {
      if (modes[1] > 0 && transportError) throw transportError;
      return { reply: angles.join(' ') };
    }
    const move = line.match(/^G1 H2 Y([-\d.]+)/);
    if (move) {
      driveMovesSeen += 1;
      const requested = Number(move[1]) * driveScale;
      const relax = driveMovesSeen === 1 ? firstMoveElasticRelaxMm : 0;
      // Firmware moves whole steps; truncation can leave almost one step short.
      angles[1] += (driveStepMm ? Math.trunc(requested / driveStepMm) * driveStepMm : requested) - relax;
      if (driveMovesSeen === 3) angles[1] += probeReturnErrorMm;
      if (!(forceLosesCoupling && modes[2] > 2.5)) angles[2] -= sensorGain * requested;
      if (extraGain !== null && modes[4] > 0.1) angles[4] += extraGain * requested;
    }
    return { reply: '' };
  };
  send.simulationClock = {
    now: () => now,
    sleep: async ms => {
      if (stalled && modes[1] > 0) throw new Error('Simulation advance stalled');
      now += ms;
      if (preparing && now >= 60000) return;
      if (modes[1] > 0) {
        const rate = Number.isFinite(slowAfterMm) && -angles[1] < slowAfterMm ? 20 : 1;
        const next = Math.max(-pulloutLimit, angles[1] - rate * ms / 1000);
        angles[2] -= next - angles[1];
        angles[1] = next;
        if (fixedDrift) angles[0] = 2;
      } else if (measurementDrift && modes[2] > 0) angles[2] += ms / 1000;
      if (ms === 40 && lastSleepMs !== 40) {
        noiseBatch += 1;
        if (meanCrossing && noiseBatch === 2) angles[2] += .1;
      }
      lastSleepMs = ms;
    },
  };
  const run = () => performForceSweep(send, { driveAnchor: 1, sensorAnchor: 2 }, {
    axes: extraGain === null ? ['X', 'Y', 'Z', 'U'] : ['X', 'Y', 'Z', 'U', 'V'],
    motorIds: angles.map((_, idx) => `${40 + idx}.0`),
    sweepPoints, feed, recoveryFeed, speedup: 1, mmPerDeg: angles.map(() => 1), datasetStartMs: 0,
    forceLow: .01, forceMid: .23, forceMax: 2.4, fixedAnchors: [0, 3], fixedTargets: [0, 0],
    forbiddenForceAnchors: [3], baseRadiusMm: 30, projectZeroTension: false,
    noiseSampleCount: 16, noiseSampleIntervalMs: 40, noiseMinSamples: 4, noiseSigmaFloorDeg: .01,
    onPoint: point => points.push(point), sensorForceProfile, sensorSpoolGearRatio, probeSpoolReserve,
    stepMmByAnchor, extraSensors: extraGain !== null, matchedPairs, jointSweeps,
  });
  return { run, commands, points, noiseBatches: () => noiseBatch };
}

test('early pullout shortens only the search and settles under the measurement force', async () => {
  const options = { slowAfterMm: 100, pulloutLimit: 160 };
  const full = await movingPullout(options).run();
  const trial = movingPullout({ ...options, jointSweeps: true });
  const result = await trial.run();
  expect(full.driveRange.start).toBe(-160);
  expect(result.driveRange.start).toBe(-101.5);
  expect(result.dataPoints).toHaveLength(2);
  expect(result.dataPoints[0].clock_time_ms).toBeLessThan(full.dataPoints[0].clock_time_ms - 50000);
  expect(result.dataPoints.every(p => p.sample_count === 16)).toBe(true);
  await expect(movingPullout({ ...options, jointSweeps: true, measurementDrift: true }).run())
    .rejects.toBeInstanceOf(EncoderStabilityTimeoutError);
  await expect(movingPullout({ ...options, jointSweeps: true, fixedDrift: true }).run())
    .rejects.toBeInstanceOf(FixedAnchorDriftError);
});

test('one speed spike, short travel and gaps cannot authorize a shortened pullout', () => {
  const stop = pulloutDeceleration(1, [1, 0.5], 0);
  let now = 0;
  const sample = (position, dt = 500) => stop({ timestampMs: now += dt, anglesDeg: [0, -2 * position] });
  for (const pos of [0, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61]) {
    expect(sample(pos)).toBe(false);
  }
  for (const pos of [71, 81, 82, 83]) expect(sample(pos)).toBe(false);
  expect(sample(84, 1500)).toBe(false);
  expect(sample(85)).toBe(false);
  expect(sample(86)).toBe(false);
  expect(sample(87)).toBe(true);
});

test('bounds moving endpoint search, then holds and settles before recording all samples', async () => {
  const trial = movingPullout();
  const result = await trial.run();
  const hold = trial.commands.find(command => command.now > 600000 && command.line === 'M569.4 P40.0:41.0:42.0:43.0 T0.0:0.0:0.46:0.0');
  expect(hold).toBeDefined();
  expect(result.dataPoints).toHaveLength(2);
  expect(result.driveRange.start).toBeCloseTo(-600.5);
  expect(result.dataPoints[0].raw_angles_deg[2]).toBeLessThanOrEqual(600.5 - 180);
  expect(trial.points[0].timestamp_ms).toBeGreaterThanOrEqual(hold.now + 1500);
  expect(result.dataPoints.every(point => point.sample_count === 16)).toBe(true);
});

test('drive tracking allows the one motor step that firmware moves cannot resolve', async () => {
  await expect(movingPullout({ driveStepMm: 0.2 }).run()).rejects.toThrow(/did not track.*tolerance 0\.050 mm/);
  const result = await movingPullout({ driveStepMm: 0.2, stepMmByAnchor: [0, 0.2, 0, 0] }).run();
  expect(result.dataPoints.length).toBeGreaterThan(0);
});

test('drive tracking corrects an elastic rotor offset once without masking a stall', async () => {
  const recovered = movingPullout({ feed: 6000, recoveryFeed: 1400, firstMoveElasticRelaxMm: 0.13, stepMmByAnchor: [0, 0.046, 0, 0] });
  const result = await recovered.run();
  expect(result.dataPoints.length).toBeGreaterThan(0);
  const driveMoves = recovered.commands
    .map(({ line }) => line.match(/^G1 H2 Y([-\d.]+)/))
    .filter(Boolean)
    .map(match => Number(match[1]));
  expect(driveMoves[1]).toBeCloseTo(0.13, 3);
  const moves = recovered.commands.filter(({ line }) => line.startsWith('G1 H2 Y'));
  expect(moves[0].line).toMatch(/ F6000$/);
  expect(moves[1].line).toMatch(/ F1400$/);

  await expect(movingPullout({ driveScale: 0.25 }).run()).rejects.toThrow(/did not track/);
});

test('continues to reject measurement drift after a bounded pullout', async () => {
  const trial = movingPullout({ measurementDrift: true });
  await expect(trial.run()).rejects.toBeInstanceOf(EncoderStabilityTimeoutError);
  expect(trial.points).toHaveLength(0);
});

test('half-turn sensor reserve follows spindle gearing, not a drive radius guess', async () => {
  const result = await movingPullout({ sensorSpoolGearRatio: 2 }).run();
  expect(result.dataPoints[0].raw_angles_deg[2]).toBeLessThanOrEqual(600.5 - 360);
  expect(result.spoolReserve.guarded_sensor_rewind_mm).toBeGreaterThanOrEqual(360);
  expect(result.spoolReserve.coupling_probes).toEqual([]);
});

test('joint startup keeps more of the measured arc after verifying a fractional final step', async () => {
  const full = await movingPullout({ sensorGain: 3 }).run();
  const joint = await movingPullout({ sensorGain: 3, jointSweeps: true }).run();
  expect(joint.spoolReserve.guarded_sensor_rewind_mm).toBeGreaterThanOrEqual(180);
  expect(joint.dataPoints[0].l_drive).toBeLessThan(full.dataPoints[0].l_drive);
  expect(joint.dataPoints[0].l_sensor_mu).toBeLessThanOrEqual(600.5 - 180);
  await expect(movingPullout({ jointSweeps: true, sensorGain: 0 }).run()).rejects.toThrow('too short');
});

test('later collection can reclaim only a reversibly tested part of the reserved interval', async () => {
  const early = await movingPullout({ sensorGain: 1, sweepPoints: 4 }).run();
  const later = await movingPullout({ probeSpoolReserve: true, sensorGain: 1, sweepPoints: 4 }).run();
  expect(early.spoolReserve.initial_half_turn_required).toBe(true);
  expect(early.spoolReserve.coupling_probes).toEqual([]);
  expect(later.spoolReserve.coupling_probes.some(probe => probe.accepted)).toBe(true);
  expect(later.spoolReserve.initial_half_turn_required).toBe(false);
  expect(later.dataPoints[0].l_drive).toBeLessThan(early.dataPoints[0].l_drive);
});

test.each([0, 20])('does not invent or overshoot a %s mm measured interval to satisfy reserve', async limit => {
  const trial = movingPullout({ pulloutLimit: limit });
  await expect(trial.run()).rejects.toThrow(limit === 0 ? 'No measured drive interval' : 'too short');
  expect(trial.points).toHaveLength(0);
  const total = trial.commands.reduce((sum, {line}) => sum + Number(line.match(/^G1 H2 Y([-\d.]+)/)?.[1] ?? 0), 0);
  expect(total).toBeLessThanOrEqual(limit);
});

test('drive movement without a sensor response never satisfies the initial reserve', async () => {
  const trial = movingPullout({ sensorGain: 0 });
  await expect(trial.run()).rejects.toThrow('too short');
  expect(trial.points).toHaveLength(0);
});

test('does not publish an encoder mean that crosses the initial half-turn boundary', async () => {
  const trial = movingPullout({ meanCrossing: true, sensorGain: 180.01 / 47.124 });
  await expect(trial.run()).rejects.toThrow('half-turn interval');
  expect(trial.points).toHaveLength(0);
});

test('rejects a guard that consumes all available travel instead of repeating one point', async () => {
  const trial = movingPullout({ pulloutLimit: 20, sensorGain: 10 });
  await expect(trial.run()).rejects.toThrow('No measurement interval');
  expect(trial.points).toHaveLength(0);
});

test('probe approval cannot authorize later samples outside its preload and interval', async () => {
  const trial = movingPullout({ probeSpoolReserve: true, forceLosesCoupling: true, sweepPoints: 4,
    sensorForceProfile: { drive_mm: [-600, 0], force_n: [1, 3] } });
  await expect(trial.run()).rejects.toThrow('Insufficient coupled measurement points');
  expect(trial.points.every(point => point.sensor_force_n < 2.5)).toBe(true);
});

test.each([
  [[1, 3], 1],
  [[3, 1], 4],
])('joint profile %j settles every point and preloads again on a decrease', async (forces, count) => {
  const trial = movingPullout({ jointSweeps: true, probeSpoolReserve: true, pulloutLimit: 400,
    sensorGain: 6, sweepPoints: 4, sensorForceProfile: { drive_mm: [-400, 0], force_n: forces } });
  const result = await trial.run();
  expect(trial.commands.filter(({ line }) => line.endsWith(' T0.0:0.0:0.46:0.0'))).toHaveLength(count);
  expect(result.dataPoints).toHaveLength(4);
  expect(result.dataPoints.every(point => point.sample_count === 16)).toBe(true);
  expect(trial.noiseBatches()).toBe(4);
});

test('settles preload once and uses the initial noise batch for each local probe', async () => {
  const trial = movingPullout({ probeSpoolReserve: true, pulloutLimit: 20,
    sensorGain: 10, sweepPoints: 5, sensorForceProfile: { drive_mm: [-20, 0], force_n: [1, 3] } });
  const result = await trial.run();
  const preloads = trial.commands.filter(({ line }) => line.endsWith(' T0.0:0.0:0.46:0.0'));
  expect(preloads).toHaveLength(5);
  expect(result.spoolReserve.coupling_probes).toHaveLength(5);
  // One baseline and four moves (away, back, toward, back) per point.
  const moves = trial.commands.filter(({ line }) => line.startsWith('G1 H2 Y'));
  expect(moves).toHaveLength(25);
  for (const [index, point] of result.dataPoints.entries()) {
    expect(point.sample_count).toBe(16);
    expect(point.clock_time_ms).toBeGreaterThanOrEqual(moves[index * 5 + 4].now + 1000);
  }
  expect(trial.noiseBatches()).toBe(25);
});

test('a spool probe allows one reported drive step on return and still rejects missed motion', async () => {
  // Approach the same target from opposite sides, half a step off each time.
  const options = { probeSpoolReserve: true, pulloutLimit: 20, sensorGain: 0.1, sweepPoints: 5,
    firstMoveElasticRelaxMm: 0.04, probeReturnErrorMm: 0.04, stepMmByAnchor: [0, 0.08, 0, 0] };
  const result = await movingPullout(options).run();
  expect(result.dataPoints).toHaveLength(5);
  for (const change of [{ stepMmByAnchor: [] }, { probeReturnErrorMm: 0.12 }]) {
    await expect(movingPullout({ ...options, ...change }).run()).rejects.toThrow('did not restore the held drive');
  }
});

test('later short arcs need successful local evidence at each unreserved point', async () => {
  const result = await movingPullout({ probeSpoolReserve: true, pulloutLimit: 20,
    sensorGain: 10, sweepPoints: 5 }).run();
  expect(result.dataPoints).toHaveLength(5);
  expect(new Set(result.dataPoints.map(point => point.drive_setpoint_mm)).size).toBe(5);
  expect(result.dataPoints.every(point => point.spool_reserve_method === 'local_encoder_coupling')).toBe(true);
});

test('unreserved samples with different profile forces receive fresh local probes', async () => {
  const trial = movingPullout({ probeSpoolReserve: true, sensorGain: 1, sweepPoints: 10,
    sensorForceProfile: { drive_mm: [-600, 0], force_n: [1, 3] } });
  const result = await trial.run();
  const accepted = result.spoolReserve.coupling_probes.filter(probe => probe.accepted);
  expect(accepted.length).toBeGreaterThan(1);
  expect(new Set(accepted.map(probe => probe.sensor_force_n)).size).toBe(accepted.length);
  const force = result.dataPoints[0].sensor_force_n;
  const changes = trial.commands.filter(command => command.line.startsWith('M569.4'));
  const first = changes.findIndex(command => Number(command.line.split(' T')[1].split(':')[2]) === force);
  const duringProbe = changes.slice(first).filter(command => command.now <= result.dataPoints[0].clock_time_ms);
  expect(duringProbe.every(command => Number(command.line.split(' T')[1].split(':')[2]) === force)).toBe(true);
});

test('allows slow fixed-target preparation before starting the bounded pullout', async () => {
  const trial = movingPullout({ preparationDrift: true });
  const result = await trial.run();
  expect(trial.commands.find(command => command.line.startsWith('M569.4')).now).toBeGreaterThan(60000);
  expect(result.dataPoints).toHaveLength(2);
});

test('does not recover fixed-anchor slip during endpoint search', async () => {
  const trial = movingPullout({ fixedDrift: true });
  await expect(trial.run()).rejects.toBeInstanceOf(FixedAnchorDriftError);
  expect(trial.points).toHaveLength(0);
});

test.each(['Transport disconnected', 'Timed out waiting for encoder stability (wall-clock deadline)'])(
  'does not recover an unrelated failure: %s', async message => {
    const error = new Error(message);
    const trial = movingPullout({ transportError: error });
    await expect(trial.run()).rejects.toBe(error);
    expect(trial.points).toHaveLength(0);
  },
);

test('does not recover stalled simulation advances', async () => {
  const trial = movingPullout({ stalled: true });
  await expect(trial.run()).rejects.toThrow('Simulation advance stalled');
  expect(trial.points).toHaveLength(0);
});

test('sensor force follows the profile at every point of the sweep', async () => {
  const profile = { drive_anchor: 1, sensor_anchor: 2, drive_mm: [-600, 0], force_n: [1, 3] };
  const trial = movingPullout({ sensorForceProfile: profile });
  const result = await trial.run();
  const forces = result.dataPoints.map(point => point.sensor_force_n);
  expect(forces).toEqual(result.dataPoints.map(point => sensorForceAt(profile, point.drive_setpoint_mm)));
  expect(new Set(forces).size).toBe(2);
  for (const point of result.dataPoints) {
    const applied = trial.commands.filter(command => command.line.startsWith('M569.4')
      && Math.abs(Number(command.line.split(' T')[1].split(':')[2]) - point.sensor_force_n) < 1e-9);
    expect(applied.length).toBeGreaterThan(0);
    expect(applied[0].now).toBeLessThan(point.timestamp_ms);
  }
});

test('only the intersection of observed travel and force-profile support is measured', async () => {
  const result = await movingPullout({ probeSpoolReserve: true, sweepPoints: 5,
    sensorForceProfile: { drive_mm: [-200,-100], force_n: [1,2] } }).run();
  expect(result.dataPoints).toHaveLength(5);
  expect(result.dataPoints.every(point => point.l_drive >= -200 && point.l_drive <= -100)).toBe(true);
});

test('sensor force profile interpolates, holds its end values and must match the sweep direction', () => {
  const profile = { drive_anchor: 1, sensor_anchor: 2, fixed_anchors: [0, 3], fixed_lengths: [390, -100],
    drive_mm: [-100, 0, 200], force_n: [1, 2, 4] };
  expect(sensorForceAt(profile, -500)).toBe(1);
  expect(sensorForceAt(profile, -50)).toBeCloseTo(1.5);
  expect(sensorForceAt(profile, 100)).toBeCloseTo(3);
  expect(sensorForceAt(profile, 900)).toBe(4);
  const otherHeight = { ...profile, fixed_lengths: [390, -200], force_n: [2, 3, 5] };
  expect(sensorForceProfileFor([profile, otherHeight], 1, 2, [0, 3], [390, -200])).toBe(otherHeight);
  expect(() => sensorForceProfileFor([profile], 2, 1, [0, 3], [390, -100])).toThrow('found 0');
  expect(() => sensorForceProfileFor([profile, profile], 1, 2, [0, 3], [390, -100])).toThrow('found 2');
});


test.each([0, 0.00001, -2, 2])('spare sensor with gain %s uses normal sweep motion under measurement load', async extraGain => {
  const trial = movingPullout({ extraGain, sweepPoints: 5,
    sensorForceProfile: { drive_mm: [-600, 0], force_n: [1, 3], extra_sensor_force_n: 2 } });
  const result = await trial.run();
  const extras = result.dataPoints.map(point => point.extra_sensor_ranges[0]);
  expect(extras.every(extra => extra.anchor === 4 && extra.force_n === 2)).toBe(true);
  expect(extras.map(extra => extra.accepted)).toEqual([false, false, ...Array(3).fill(Math.abs(extraGain) === 2)]);
  const driveMoves = trial.commands.map(({line}) => line.match(/^G1 H2 Y([-\d.]+)/))
    .filter(Boolean).map(match => Number(match[1]));
  expect(driveMoves.every(move => move > 0)).toBe(true);
  // Once the first point is sampled, the next four points cost exactly four moves.
  const remainingMoves = trial.commands.filter(({line, now}) =>
    now > result.dataPoints[0].clock_time_ms && /^G1 H2 Y/.test(line));
  expect(remainingMoves).toHaveLength(4);
  expect(extras.every(extra => Number.isFinite(extra.length_mu_mm))).toBe(true);
  const modes = trial.commands.filter(({line}) => line.startsWith('M569.4'))
    .map(({line}) => line.split(' T')[1].split(':').map(Number));
  expect(modes.find(row => row[1] > 0)[4]).toBe(.01);
  expect(modes.some(row => row[1] === 0 && row[2] > 0 && row[4] === 2)).toBe(true);
});


test('the spare line is a sensor in the first constant-force measurement, without a profile', async () => {
  const trial = movingPullout({extraGain:2,sweepPoints:5});
  const result = await trial.run();
  const extras = result.dataPoints.map(point=>point.extra_sensor_ranges[0]);
  expect(extras.every(extra=>extra.anchor===4 && Math.abs(extra.force_n-1.15)<1e-9)).toBe(true);
  expect(extras.some(extra=>extra.accepted)).toBe(true);
});

test('matched pairs revisit every setpoint from half a step beyond it', async () => {
  const trial = movingPullout({ extraGain: 2, sweepPoints: 5, matchedPairs: true });
  const points = (await trial.run()).dataPoints;
  const forward = points.filter((_, idx) => idx % 2 === 0), revisits = points.filter((_, idx) => idx % 2 === 1);
  expect(forward.every(point => point.approach_angles_deg === undefined)).toBe(true);
  expect(revisits.map(point => point.step_index)).toEqual(forward.map(point => point.step_index));
  const step = forward[1].raw_angles_deg[1] - forward[0].raw_angles_deg[1];
  revisits.forEach((point, idx) => {
    expect(point.raw_angles_deg[1]).toBeCloseTo(forward[idx].raw_angles_deg[1], 6);
    expect(point.approach_angles_deg[1] - point.raw_angles_deg[1]).toBeCloseTo(step / 2, 6);
  });
  // Without the option nothing is revisited.
  const plain = await movingPullout({ extraGain: 2, sweepPoints: 5 }).run();
  expect(plain.dataPoints).toHaveLength(forward.length);
});

test('joint samples span equal bins inside the overlap and follow the commanded profile', async () => {
  const profile = { drive_mm: [-270, -90], force_n: [1, 2] };
  const trial = movingPullout({ jointSweeps: true, sweepPoints: 3, probeSpoolReserve: true, sensorForceProfile: profile });
  const result = await trial.run();
  expect(result.dataPoints.map(p => p.drive_setpoint_mm)).toEqual([-240, -180, -120]);
  for (const point of result.dataPoints) {
    expect(point.sensor_force_n).toBeCloseTo(sensorForceAt(profile, point.drive_setpoint_mm));
  }
});

test('sparse startup keeps the first half turn and rejects fixed cable drift', async () => {
  const trial = await movingPullout({ jointSweeps: true, sweepPoints: 3 }).run();
  expect(trial.dataPoints).toHaveLength(3);
  expect(trial.dataPoints[0].spool_reserve_method).toBe('half_turn');
  expect(trial.dataPoints.at(-1).drive_setpoint_mm).toBeLessThan(trial.driveRange.end);
  await expect(movingPullout({ jointSweeps: true, fixedDrift: true }).run()).rejects.toThrow(FixedAnchorDriftError);
});

test('joint acquisition recomputes the profile and verifies rewind after moving inside the first bin', async () => {
  const profile = { drive_mm: [-400, 0], force_n: [1, 3] };
  const trial = movingPullout({ jointSweeps: true, sweepPoints: 4, probeSpoolReserve: true,
    sensorForceProfile: profile, pulloutLimit: 400, sensorGain: 2 });
  const result = await trial.run();
  expect(result.dataPoints.map(p => p.drive_setpoint_mm)).toEqual([-300, -250, -150, -50]);
  expect(result.dataPoints[0].spool_reserve_method).toBe('half_turn');
  expect(result.dataPoints[0].sensor_force_n).toBe(1.5);
  expect(result.dataPoints[0].l_sensor_mu).toBeLessThanOrEqual(400 - 180);
  expect(result.spoolReserve.coupling_probes).toHaveLength(0);
});

test('a short joint interval still needs a reversible probe at the new force', async () => {
  const profile = { drive_mm: [-120, 0], force_n: [1, 3] };
  const trial = movingPullout({ jointSweeps: true, sweepPoints: 4, probeSpoolReserve: true,
    sensorForceProfile: profile, pulloutLimit: 120, sensorGain: 2 });
  const result = await trial.run();
  expect(result.spoolReserve.coupling_probes[0]).toMatchObject({ accepted: true, sensor_force_n: 1.5 });
  expect(result.dataPoints[0].spool_reserve_method).toBe('local_encoder_coupling');
  expect(result.dataPoints[0].sensor_force_n).toBe(1.5);
  expect(result.dataPoints[0].sample_count).toBe(16);
});
