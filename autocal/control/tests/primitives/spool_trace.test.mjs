import { createSpoolTrace } from '../../primitives/spool_trace.mjs';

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
});
