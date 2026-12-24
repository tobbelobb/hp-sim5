import { parseEncoderReply, parseM666, parseM666_1, parseM92, runMoveWithWait, sendHpSimSettings } from '../../primitives/encoder_utils.mjs';

test('parses RRF steps per mm for every axis', () => {
  expect(parseM92('Steps/mm: X: 16.977, Y: 16.977, Z: 16.977, U: 16.977, E: 95.922'))
    .toEqual({ X: 16.977, Y: 16.977, Z: 16.977, U: 16.977, E: 95.922 });
});

test('parses M666 G5 T and S6 Z arrays independently', () => {
  const parsed = parseM666(
    'M666 A0 Q0.0000 K0.0150 V1\nR75.00:75.00\nS20000.00\nT40.00:35.00\nZ15.00:0.00\nF1 B0 P0'
  );
  expect(parsed.T).toEqual([40, 35]);
  expect(parsed.Z).toEqual([15, 0]);
  expect(parsed.K).toBeCloseTo(0.015, 9);
  expect(parsed.V).toBe(1);
});

test('parses M666.1 L3 structural compliance vector without colliding with M666 C torque constants', () => {
  const parsed = parseM666_1('M666.1 C0.125000:0.000000:0.250000:0.050000');
  expect(parsed.C).toEqual([0.125, 0, 0.25, 0.05]);
  expect(parseM666_1('Error: Unknown command')).toEqual({});
});

test('scientific encoder values near zero remain one value per motor', () => {
  expect(parseEncoderReply('0 -5.684341886080802e-14 3.1E+2 +.25')).toEqual([0, -(2 ** -44), 310, .25]);
});

describe('runMoveWithWait', () => {
  test('raw RRF motion waits for standstill after the nominal travel time', async () => {
    const calls = [];
    const send = async line => { calls.push(line); return { reply: '' }; };
    send.firmware = 'rrf';
    await runMoveWithWait(send, 'G1 H2 U40 F6000', 1, {
      axes: ['U'], delayFn: async ms => calls.push(ms),
    });
    expect(calls).toEqual(['G1 H2 U40 F6000', 500, 'M400']);
  });

  test.each(['G1 H2 U40 F6000', 'M400'])('stops on an RRF error from %s', async failed => {
    const send = async line => ({ reply: line === failed ? 'Error: motion failed' : '' });
    send.firmware = 'rrf';
    await expect(runMoveWithWait(send, 'G1 H2 U40 F6000', 1, { delayFn: async () => {} }))
      .rejects.toThrow('motion failed');
  });

  test('skips fallback delay for klipper motion commands that already waited in the bridge', async () => {
    const delays = [];
    const send = async () => ({ hadMotion: true });
    send.firmware = 'klipper';

    await runMoveWithWait(send, 'G1 H2 X10 F600', 10, {
      axes: ['X'],
      delayFn: async (ms) => {
        delays.push(ms);
      },
    });

    expect(delays).toHaveLength(0);
  });

  test('keeps fallback delay for non-klipper bridges', async () => {
    const delays = [];
    const send = async () => ({});
    send.firmware = 'rrf';

    await runMoveWithWait(send, 'G1 X10 F600', 10, {
      axes: ['X'],
      delayFn: async (ms) => {
        delays.push(ms);
      },
    });

    expect(delays).toHaveLength(1);
    expect(delays[0]).toBeCloseTo(1100, 6);
  });
});

test('simulator configuration is acknowledged before collection proceeds', async () => {
  const settings = { closedLoopMotorsEnabled: true, lineLayeringEnabled: true, physicsSubsteps: 4 };
  const bridge = {
    broadcast: jest.fn(),
    sendEncoderRequest: jest.fn(async () => ({ simulationSettings: settings })),
  };
  await expect(sendHpSimSettings(bridge, settings)).resolves.toEqual(settings);
  expect(bridge.broadcast).toHaveBeenCalledWith({ type: 'simulation_settings', ...settings });
  bridge.sendEncoderRequest.mockResolvedValue({});
  await expect(sendHpSimSettings(bridge, settings)).rejects.toThrow('reload the simulator page');
  bridge.sendEncoderRequest.mockResolvedValue({ simulationSettings: { closedLoopMotorsEnabled: false } });
  await expect(sendHpSimSettings(bridge, settings)).rejects.toThrow('did not apply');
});

test('a collection does not proceed on servos it did not ask for', async () => {
  const settings = { closedLoopMotorsEnabled: true, closedLoopServoSpeedup: 'perfect' };
  const bridge = { broadcast: jest.fn(), sendEncoderRequest: jest.fn(async () => ({ simulationSettings: settings })) };
  await expect(sendHpSimSettings(bridge, settings)).resolves.toEqual(settings);
  bridge.sendEncoderRequest.mockResolvedValue({ simulationSettings: { ...settings, closedLoopServoSpeedup: 1 } });
  await expect(sendHpSimSettings(bridge, settings)).rejects.toThrow('closedLoopServoSpeedup=perfect');
  // A simulator page from before Servo Tracking ignores the setting.
  bridge.sendEncoderRequest.mockResolvedValue({ simulationSettings: { closedLoopMotorsEnabled: true } });
  await expect(sendHpSimSettings(bridge, settings)).rejects.toThrow('reload the simulator page');
});

 test('rejects an unacknowledged physics substep count', async () => {
  const bridge = { broadcast: jest.fn(), sendEncoderRequest: jest.fn(async () => ({
    simulationSettings: { physicsSubsteps: 1 },
  })) };
  await expect(sendHpSimSettings(bridge, { physicsSubsteps: 4 })).rejects.toThrow('physicsSubsteps=4');
});
