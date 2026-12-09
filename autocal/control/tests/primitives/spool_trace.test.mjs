import { createSpoolTrace, forceModeOutcomes } from '../../primitives/spool_trace.mjs';
import { command_state as commandState } from '../../../../tests/fixtures/kinematics/force_observation.json';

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
});
