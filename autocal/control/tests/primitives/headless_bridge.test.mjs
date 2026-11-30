import { createHeadlessBridge } from '../../primitives/headless_bridge.mjs';
import { sendHpSimSettings } from '../../primitives/encoder_utils.mjs';

test('headless settings return the applied encoder acknowledgement to the collector', async () => {
  const settings = { physicsSubsteps: 1, closedLoopMotorsEnabled: true, lineLayeringEnabled: false };
  const fetch = jest.spyOn(globalThis, 'fetch').mockImplementation(async (url) => ({
    ok: true,
    json: async () => ({ backend: 'headless-js', collector_time_s: 0,
      ...(url.endsWith('/payload') ? { result: { simulationSettings: settings } } : {}),
    }),
  }));
  try {
    const bridge = await createHeadlessBridge('http://local-simulator');
    await expect(sendHpSimSettings(bridge, settings)).resolves.toEqual(settings);
  } finally { fetch.mockRestore(); }
});

// A fake service: payloads listed in `fail` fail; a reset is acknowledged unless `refuseReset`.
function mockService(state) {
  return jest.spyOn(globalThis, 'fetch').mockImplementation(async (url, { body }) => {
    const { payload, line } = JSON.parse(body);
    state.calls.push(payload?.type ?? line ?? url.split('/').pop());
    const fail = payload && state.fail.has(payload.type);
    const replies = payload?.type === 'reset' && !state.refuseReset ? [{ type: 'reset_ack' }] : [];
    return {
      ok: !fail,
      json: async () => ({ backend: 'headless-js', collector_time_s: 0, error: fail ? `${payload.type} failed` : undefined,
        replies, result: line ? { reply: 'ok' } : {} }),
    };
  });
}

test('a reset after a failed payload runs and recovers the collection', async () => {
  const state = { calls: [], fail: new Set(['command']), refuseReset: false };
  const fetch = mockService(state);
  try {
    const bridge = await createHeadlessBridge('http://local-simulator');
    bridge.broadcast({ type: 'command' });
    await expect(bridge.sendGcodeLine('G1 X1')).rejects.toThrow('command failed');
    await bridge.resetSimulation();
    await expect(bridge.sendGcodeLine('G1 X1')).resolves.toEqual({ reply: 'ok' });
    expect(state.calls).toEqual(['status', 'command', 'reset', 'G1 X1']);
  } finally { fetch.mockRestore(); }
});

test('a failed reset after a failed payload keeps the collection blocked', async () => {
  const state = { calls: [], fail: new Set(['command']), refuseReset: true };
  const fetch = mockService(state);
  try {
    const bridge = await createHeadlessBridge('http://local-simulator');
    bridge.broadcast({ type: 'command' });
    await expect(bridge.resetSimulation()).rejects.toThrow('did not acknowledge the reset');
    await expect(bridge.sendGcodeLine('G1 X1')).rejects.toThrow('did not acknowledge the reset');
    await expect(bridge.simulationClock.sleep(10)).rejects.toThrow('did not acknowledge the reset');
    expect(state.calls).toEqual(['status', 'command', 'reset']);
  } finally { fetch.mockRestore(); }
});
