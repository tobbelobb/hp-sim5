import { recordCollectorReply } from '../../cli/collect_sweep_data.mjs';
import { createSpoolTrace, forceModeOutcomes } from '../../primitives/spool_trace.mjs';
import {
  command_state as commandState, snapshot_readings as snapshotReadings,
} from '../../../../tests/fixtures/kinematics/force_observation.json';

describe('createSpoolTrace', () => {
  test('logs reads that moved or saw new forces, numbering every read', () => {
    const { trace, record } = createSpoolTrace(['40.0', '41.0', '42.0']);
    record('M569.3 P40.0:41.0:42.0', '[0.00, 0.00, 0.00]', 0);
    record('M569.4 P40.0:41.0:42.0 T0.0:2.5:0.0', '', 10);
    record('G1 H2 X1', '', 20);
    record('M569.3 P40.0:41.0:42.0', '[1.00, -2.00, 0.00]', 30);
    record('M569.3 P40.0:41.0:42.0', '[1.00, -2.01, 0.00]', 40);
    record('M569.4 P42.0 T4', '', 50);
    record('M569.3 P42.0', '[3.00]', 60);
    record('M569.3 P40.0:41.0:42.0', '[1.00, -2.00, 3.00]', 65);
    record('M569.4 P41.0 T0.0', '', 70);
    record('M569.3 P40.0:41.0:42.0', '[1.00, -1.00, 3.00]', 80);
    expect(trace).toMatchObject({
      encoder_rezeroed: false,
      read_count: 6,
      read: [0, 1, 3, 5],
      time_ms: [0, 30, 60, 80],
      angles_deg: [[0, 1, 1, 1], [0, -2, -2.01, -1], [0, 0, 3, 3]],
      forces_n: [[null, null, null, null], [null, 2.5, 2.5, null], [null, null, 4, 4]],
    });
    expect(typeof trace.session_id).toBe('string');
  });

  test('flags a re-zero after the history has started', () => {
    const { trace, record } = createSpoolTrace(['40.0']);
    record('M569.3 P40.0 S', '', 0);
    expect(trace.encoder_rezeroed).toBe(false);
    record('M569.3 P40.0', '[1.00]', 10);
    record('M569.3 P40.0 S', '', 20);
    expect(trace.encoder_rezeroed).toBe(true);
  });

  test('gives every session its own id', () => {
    expect(createSpoolTrace([40]).trace.session_id).not.toBe(createSpoolTrace([40]).trace.session_id);
  });

  // A3: the request, the firmware's reply and the setpoint in effect are separate columns.
  // Each case changes one of sign, sub-threshold request, rejection and missing reply.
  test.each(commandState.cases)('keeps request, firmware outcome and setpoint apart: $name', row => {
    const { trace, record } = createSpoolTrace(commandState.motor_ids);
    record(commandState.setup.line, commandState.setup.reply, 0);
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 10);
    record(row.line, row.reply, 20);
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 30);
    const last = column => trace[column].map(axis => axis.at(-1));
    expect(trace.read).toEqual([0, 1]);
    expect(last('requested_forces_n')).toEqual(row.requested_forces_n);
    expect(last('command_outcomes')).toEqual(row.command_outcomes);
    expect(last('forces_n')).toEqual(row.forces_n);
    expect(last('setpoint_outcomes')).toEqual(row.setpoint_outcomes);
  });

  test('a firmware reply is the only outcome evidence; the drive mode is not recorded', () => {
    expect(forceModeOutcomes('pos_mode, -0.000030 Nm, ', 2)).toEqual(['position', 'torque']);
    expect(forceModeOutcomes('ok', 2)).toEqual(['unreported', 'unreported']);
    expect(forceModeOutcomes(undefined, 1)).toEqual(['unreported']);
    expect(forceModeOutcomes('Error: M569.4 requires one T value per P', 2)).toEqual(['rejected', 'rejected']);
    const { trace } = createSpoolTrace([40]);
    expect(Object.keys(trace).filter(key => /mode|ack/i.test(key))).toEqual([]);
    expect(trace.clock).toBe('collector.Date.now');
    expect(createSpoolTrace([40], { clock: 'browser.researchClock' }).trace.clock).toBe('browser.researchClock');
  });

  // A3 handoff: the snapshot in each encoder reply becomes a typed proximal reading of that read.
  test('records the reply snapshot as a proximal strand tension reading', () => {
    const { motor_ids: motorIds, clock, records, force_reading: expected } = snapshotReadings;
    const { trace, record, forceReadings } = createSpoolTrace(motorIds, { clock });
    records.forEach(({ line, reply, time_ms: timeMs, observation }) => record(line, reply, timeMs, observation));
    expect(trace.angles_deg).toEqual([[0, -1000]]);
    expect(forceReadings).toEqual([expected]);
  });

  const snapshot = (generation, step, tensions, channels = ['A', 'B']) => ({
    version: 1, source: 'simulator', clock: 'native.fixedStep', generation, step, time_ms: step * 2,
    encoder_channels: channels.map((axis, i) => ({ driver: `4${i}.0`, axis })),
    motors: Object.entries(tensions).map(([axis, values], entity) => ({ axis, entity, strands: values.map((tension_n, path) => (
      { path, segment: 10 + path, proximal: true, distal: false, tension_n })) })),
  });

  test('collector ingress sends only reply text to calibration and ignores injected snapshot clocks', () => {
    const run = payload => {
      const collector = createSpoolTrace(['40.0', '41.0'], { clock: 'browser.researchClock' });
      const reply = '[0.00, -2.00]';
      const observed = recordCollectorReply(collector, 'M569.3 P40.0:41.0', { reply, ...payload }, 25);
      const { session_id: _session, ...trace } = collector.trace;
      return { observed, trace };
    };
    const baseline = run({});
    expect(baseline.observed).toEqual({ reply: '[0.00, -2.00]' });
    const good = snapshot(1, 1, { A: [100], B: [200] });
    good.clock_sample = { source: 'browser.researchClock', time_ms: 9999, generation: 1 };
    expect(run({ forceObservation: good, truePose: [1, 2, 3], realizedTorque: 7 })).toEqual(baseline);
    expect(run({ forceObservation: { ...good, motors: 'corrupt' }, force_readings: [{ source: 'firmware' }] }))
      .toEqual(baseline);
    expect(baseline.trace.time_ms).toEqual([25]);
    expect(baseline.trace).not.toHaveProperty('force_readings');
  });

  test('keeps reads without a snapshot and later generations apart', () => {
    const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'simulation', replyStamped: true });
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 0);
    record('M569.3 P40.0:41.0', '[-1.00, 0.00]', 10, snapshot(1, 5, { A: [4], B: [6] }));
    record('M569.3 P40.0:41.0', '[-2.00, 0.00]', 20);
    record('M569.3 P40.0:41.0', '[-3.00, 0.00]', 30, snapshot(2, 1, { A: [7], B: [8] }));
    const [first, second] = forceReadings;
    expect(forceReadings).toHaveLength(2);
    expect(first).toMatchObject({ generation: 1, values_n: [[null, 4, null, null], [null, 6, null, null]],
      sample_time_ms: [[null, 10, null, null], [null, 10, null, null]], sample_ids: [[null, 5, null, null], [null, 5, null, null]] });
    expect(first.inference).toEqual(second.inference);
    expect(second).toMatchObject({ generation: 2, values_n: [[null, null, null, 7], [null, null, null, 8]] });
  });

  // A clock polled after the reply (as the Klipper browser adapter does) must not time the read.
  test('keeps transport timestamps independent from snapshot payloads', () => {
    const replyAt = (step, sampleMs) => ({ ...snapshot(1, step, { A: [4], B: [6] }),
      clock_sample: { source: 'browser.researchClock', time_ms: sampleMs, generation: 1 } });
    const sampled = createSpoolTrace(['40.0', '41.0'], { clock: 'browser.researchClock' });
    sampled.record('M569.3 P40.0:41.0', '[0.00, 0.00]', 20, replyAt(1, 20));
    sampled.record('M569.3 P40.0:41.0', '[-1.00, 0.00]', 40, replyAt(2, 40));
    expect(sampled.trace.time_ms).toEqual([20, 40]);
    expect(sampled.forceReadings[0]).toMatchObject({ clock: 'browser.researchClock',
      sample_time_ms: [[20, 40], [20, 40]], sample_ids: [[1, 2], [1, 2]] });

    // Without a reply clock sample on the trace clock, the snapshot keeps its own clock (unaligned).
    const polled = createSpoolTrace(['40.0', '41.0'], { clock: 'browser.researchClock' });
    polled.record('M569.3 P40.0:41.0', '[0.00, 0.00]', 25, snapshot(1, 10, { A: [4], B: [6] }));
    expect(polled.trace.time_ms).toEqual([25]);
    expect(polled.forceReadings[0]).toMatchObject({ clock: 'native.fixedStep', sample_time_ms: [[20], [20]] });

    // A trace clock stamped by each reply times the snapshot at the read.
    const stamped = createSpoolTrace(['40.0', '41.0'], { clock: 'headless.collectorClock', replyStamped: true });
    stamped.record('M569.3 P40.0:41.0', '[0.00, 0.00]', 25, snapshot(1, 10, { A: [4], B: [6] }));
    expect(stamped.forceReadings[0]).toMatchObject({ clock: 'headless.collectorClock', sample_time_ms: [[25], [25]] });
  });

  test('shares one location per generation across its timing clocks', () => {
    const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'browser.researchClock' });
    const sampled = (step, tensions) => ({ ...snapshot(1, step, tensions),
      clock_sample: { source: 'browser.researchClock', time_ms: step * 2, generation: 1 } });
    // No reply sample: the snapshot's own clock. B has no motor yet.
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 5, snapshot(1, 1, { A: [4] }));
    // Reply sample on the trace clock, with a different A membership and B's first one.
    record('M569.3 P40.0:41.0', '[-1.00, 0.00]', 10, sampled(5, { A: [4, 5], B: [6] }));
    record('M569.3 P40.0:41.0', '[-2.00, 0.00]', 20, sampled(10, { A: [4], B: [6] }));
    const [own, onTrace] = forceReadings;
    expect([own.clock, onTrace.clock]).toEqual(['native.fixedStep', 'browser.researchClock']);
    expect(onTrace.locations).toEqual(own.locations);
    expect(own.locations[0].strands).toEqual([{ path: 0, segment: 10 }]);
    expect(onTrace.values_n).toEqual([[null, null, 4], [null, 6, 6]]);
    expect(own.values_n).toEqual([[4, null, null], [null, null, null]]);
  });

  test('keeps the encoder row when the optional snapshot is malformed', () => {
    const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'simulation' });
    const malformed = [
      { ...snapshot(1, 1, { A: [4], B: [6] }), motors: [{ axis: 'A', entity: 0, strands: 'x' }, null] },
      { ...snapshot(1, 2, { A: [4], B: [6] }), encoder_channels: [null, null], clock_sample: 5 },
      { ...snapshot(1, 3, { A: [4], B: [6] }), motors: [{ axis: 'A', entity: 0, strands: [null, 7] }] },
      'not an observation',
      // Valid membership and tensions, but no usable clock: no stream, so replay can fall back.
      { ...snapshot(1, 5, { A: [4], B: [6] }), clock: '   ' },
    ];
    malformed.forEach((observation, i) => {
      expect(() => record('M569.3 P40.0:41.0', `[-${i + 1}.00, 0.00]`, 10 * (i + 1), observation)).not.toThrow();
    });
    expect(trace.read).toEqual([0, 1, 2, 3, 4]);
    expect(trace.angles_deg[0]).toEqual([-1, -2, -3, -4, -5]);
    expect(forceReadings.flatMap(stream => stream.values_n.flat()).every(value => value === null)).toBe(true);
    expect(forceReadings.every(stream => stream.clock.trim())).toBe(true);
  });

  // Membership (which strands) is separate from availability (whether every member has a tension).
  test('fills a location once its membership is first observed, whatever tensions it had', () => {
    const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'simulation', replyStamped: true });
    const incomplete = snapshot(1, 1, { A: [4], B: [6, NaN] });
    incomplete.motors.push({ ...incomplete.motors[0], entity: 9 });
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 0, incomplete);
    record('M569.3 P40.0:41.0', '[-1.00, 0.00]', 10, snapshot(1, 2, { A: [4], B: [6, 8] }));
    const [stream] = forceReadings;
    expect(stream.locations).toEqual([
      { axis: 'A', motor_entity: 0, strands: [{ path: 0, segment: 10 }] },
      { axis: 'B', motor_entity: 1, strands: [{ path: 0, segment: 10 }, { path: 1, segment: 11 }] },
    ]);
    expect(stream.values_n).toEqual([[null, 4], [null, 7]]);
    expect(stream.strand_values_n).toEqual([[null, [4]], [null, [6, 8]]]);
    expect(stream.sample_time_ms).toEqual([[null, 10], [null, 10]]);
  });

  test('never takes a location from repeated strand identities', () => {
    const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'simulation', replyStamped: true });
    const repeated = snapshot(1, 1, { A: [4], B: [6, 6] });
    repeated.motors[1].strands[1].path = 0;
    repeated.motors[1].strands[1].segment = 10;
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 0, repeated);
    const [stream] = forceReadings;
    expect(stream.locations[1]).toBeNull();
    expect(stream.values_n).toEqual([[4], [null]]);
    record('M569.3 P40.0:41.0', '[-1.00, 0.00]', 10, snapshot(1, 2, { A: [4], B: [6, 8] }));
    expect(stream.values_n).toEqual([[4, 4], [null, 7]]);
  });

  test('leaves an axis unread when its channels, strand identities or membership are ambiguous', () => {
    const { trace, record, forceReadings } = createSpoolTrace(['40.0', '41.0'], { clock: 'simulation', replyStamped: true });
    const strandsOfB = (step, edit) => {
      const value = snapshot(1, step, { A: [4], B: [6, 8] });
      edit(value.motors[1].strands);
      return value;
    };
    record('M569.3 P40.0:41.0', '[0.00, 0.00]', 0, snapshot(1, 1, { A: [4], B: [6, 8] }));
    record('M569.3 P40.0:41.0', '[-1.00, 0.00]', 10, strandsOfB(2, strands => { strands[1].path = 0; strands[1].segment = 10; }));
    record('M569.3 P40.0:41.0', '[-2.00, 0.00]', 20, strandsOfB(3, strands => { strands[1].path = 0.5; }));
    record('M569.3 P40.0:41.0', '[-3.00, 0.00]', 30, strandsOfB(4, strands => { strands[1].segment = 12; }));
    record('M569.3 P40.0:41.0', '[-4.00, 0.00]', 40, snapshot(1, 5, { A: [4], B: [6, 8] }, ['A']));
    record('M569.3 P40.0:41.0', '[-5.00, 0.00]', 50, { ...snapshot(1, 6, { A: [4], B: [6, 8] }), version: 2 });
    record('M569.3 P40.0:41.0', '[-6.00, 0.00]', 60, snapshot(1, 7, { A: [4], B: [6, 8] }));
    const [stream] = forceReadings;
    expect(stream.locations[1].strands).toEqual([{ path: 0, segment: 10 }, { path: 1, segment: 11 }]);
    // A repeated or non-integer strand identity, a changed strand set, a channel list that does not
    // match the read, and an unknown snapshot version leave cells unread; the located axis reads again.
    expect(stream.values_n).toEqual([[4, 4, 4, 4, null, null, 4], [7, null, null, null, null, null, 7]]);
  });
});
