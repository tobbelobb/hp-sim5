const { EventEmitter } = require('node:events');
const fs = require('node:fs');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');

function flushMicrotasks() {
  return new Promise((resolve) => {
    queueMicrotask(resolve);
  });
}

function getFreePort() {
  return new Promise((resolve) => {
    const server = net.createServer().listen(0, '127.0.0.1', () => {
      const { port } = server.address();
      server.close(() => resolve(port));
    });
  });
}

function createTempKlipperConfig(contents) {
  const tempDir = fs.mkdtempSync(path.join(os.tmpdir(), 'hp-sim5-klipper-'));
  const configPath = path.join(tempDir, 'printer.cfg');
  fs.writeFileSync(configPath, contents, 'utf8');
  return {
    tempDir,
    configPath,
    cleanup() {
      fs.rmSync(tempDir, { recursive: true, force: true });
    },
  };
}

describe('createKlipperTerminalBridge', () => {
  let createKlipperTerminalBridge;
  let stepAngleRad;

  beforeEach(async () => {
    jest.resetModules();
    ({ createKlipperTerminalBridge } = await import('../../../integrations/klipper/klipperTerminalBridge.js'));
    ({ STEP_ANGLE_RAD: stepAngleRad } = await import('../../../integrations/klipper/klipperFirmwareModel.js'));
  });

  function createHarness(options = {}) {
    const {
      encoderResolver = null,
      configPath = null,
      onBroadcast = null,
      ...bridgeOptions
    } = options;
    const readMotionTime = jest.fn(() => ({ print_time: 0, estimated_print_time: 0 }));
    const drain = jest.fn(async () => ({}));
    const client = Object.assign(new EventEmitter(), {
      request: jest.fn(async (method) => (method === 'objects/query'
        ? { status: { toolhead: readMotionTime() } }
        : drain())),
      subscribe: jest.fn(async (_method, _params, _handler, subscribeOptions = {}) => {
        const result = { header: ['interval', 'count', 'add'] };
        if (typeof subscribeOptions.onResponse === 'function') {
          subscribeOptions.onResponse(result);
        }
        return result;
      }),
      unsubscribe: jest.fn(),
    });
    const klippyState = new EventEmitter();
    klippyState.getSnapshot = () => ({
      motionSources: {
        steppers: [],
      },
    });
    const payloads = [];
    const bridge = createKlipperTerminalBridge({
      client,
      klippyState,
      configPath,
      wsPort: 0,
      motionIdleMs: 5,
      onBroadcast: (payload) => {
        payloads.push(payload);
        onBroadcast?.(payload);
      },
      encoderResolver,
      ...bridgeOptions,
    });
    return {
      client,
      readMotionTime,
      drain,
      klippyState,
      bridge,
      payloads,
    };
  }

  test('rewrites G1 H2 moves into FORCE_MOVE scripts using configured steppers', () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge } = createHarness({ configPath: tempConfig.configPath });

    try {
      const rewritten = bridge.rewriteGcodeLine('G1 H2 X12.5 Y-6.25 F1500');
      expect(rewritten).toBe(
        'FORCE_MOVE STEPPER=stepper_a DISTANCE=12.5 VELOCITY=25 ACCEL=500\n'
        + 'FORCE_MOVE STEPPER=stepper_b DISTANCE=-6.25 VELOCITY=25 ACCEL=500',
      );
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('keeps unsupported relative H2 moves unchanged when no matching stepper exists', () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge } = createHarness({ configPath: tempConfig.configPath });

    try {
      expect(bridge.rewriteGcodeLine('G1 H2 U10 F1200')).toBe('G1 H2 U10 F1200');
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('extends gcode/script timeout for long FORCE_MOVE scripts', () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge } = createHarness({ configPath: tempConfig.configPath });

    try {
      const rewritten = bridge.rewriteGcodeLine('G1 H2 X-457.850 F1400');
      expect(rewritten).toBe(
        'FORCE_MOVE STEPPER=stepper_a DISTANCE=-457.85 VELOCITY=23.333333333333332 ACCEL=500',
      );
      expect(bridge.estimateGcodeScriptTimeoutMs(rewritten, 15_000)).toBeGreaterThan(24_000);
      expect(bridge.estimateGcodeScriptTimeoutMs('G4 P60000', 60_000)).toBe(25_000);
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('subscribes and unsubscribes dump_stepper streams from runtime motion source updates', async () => {
    const { client, klippyState, bridge } = createHarness();

    try {
      klippyState.emit('motion-sources-changed', { steppers: ['stepper_b', 'stepper_a'] });
      await flushMicrotasks();
      await flushMicrotasks();

      expect(client.subscribe).toHaveBeenCalledTimes(2);
      expect(client.subscribe).toHaveBeenNthCalledWith(
        1,
        'motion_report/dump_stepper',
        { name: 'stepper_a' },
        expect.any(Function),
        { id: 'sub:motion:stepper:stepper_a', onResponse: expect.any(Function) },
      );
      expect(client.subscribe).toHaveBeenNthCalledWith(
        2,
        'motion_report/dump_stepper',
        { name: 'stepper_b' },
        expect.any(Function),
        { id: 'sub:motion:stepper:stepper_b', onResponse: expect.any(Function) },
      );

      klippyState.emit('motion-sources-changed', { steppers: ['stepper_b'] });
      await flushMicrotasks();
      await flushMicrotasks();

      expect(client.unsubscribe).toHaveBeenCalledWith('sub:motion:stepper:stepper_a');
    } finally {
      bridge.close();
    }
  });

  test('forwards simultaneous stepper batches as a shared API motion session and emits a final reply', async () => {
    const { client, klippyState, bridge, payloads } = createHarness();

    try {
      klippyState.emit('motion-sources-changed', { steppers: ['stepper_a', 'stepper_b'] });
      await flushMicrotasks();
      await flushMicrotasks();

      const handlersByStepper = new Map(
        client.subscribe.mock.calls.map((call) => [call[1].name, call[2]]),
      );

      const result = await bridge.runGcodeCommand('G1 A1 B1', async () => {
        handlersByStepper.get('stepper_a')({
          first_clock: 0,
          start_mcu_position: 0,
          data: [[60000, 2, 0]],
        });
        handlersByStepper.get('stepper_b')({
          first_clock: 0,
          start_mcu_position: 0,
          data: [[60000, 2, 0]],
        });
        bridge.handleGcodeOutput('ok move\n');
      });

      expect(result).toMatchObject({
        reply: 'ok move',
        hadMotion: true,
        printedLiveOutput: true,
      });

      expect(payloads).toHaveLength(2);
      expect(payloads[0]).toEqual({
        type: 'commands',
        session: expect.stringMatching(/:1$/),
        gcode: 'G1 A1 B1',
        commands: expect.any(Array),
      });
      const finalMove = payloads[0].commands.at(-1);
      expect(finalMove.type).toBe('Move');
      expect(finalMove.A / stepAngleRad).toBeCloseTo(2, 8);
      expect(finalMove.B / stepAngleRad).toBeCloseTo(2, 8);
      expect(payloads[1]).toEqual({
        type: 'reply',
        gcode: 'G1 A1 B1',
        reply: 'ok move',
      });
    } finally {
      bridge.close();
    }
  });

  test('delivers buffered and late steps from a rejected script before reporting the error', async () => {
    const { client, drain, bridge, payloads } = createHarness({ motionIdleMs: 25 });
    try {
      await bridge.syncMotionSources(['stepper_a', 'stepper_b'], ['toolhead']);
      const report = new Map(client.subscribe.mock.calls.map((call) => [call[1].name, call[2]]));
      const steps = (name, position, time) => report.get(name)({
        start_mcu_position: position, first_time: time, last_time: time, data: [[60_000, 1, 0]],
      });
      const rejected = Object.assign(new Error('Invalid speed'), { code: 'WebRequestError' });
      drain.mockImplementationOnce(async () => {
        steps('stepper_a', 501, 1.01);
        // The API delivers each stepper separately, even after M400 replies.
        setTimeout(() => report.get('toolhead')({ data: [[1.005, 0.005]] }), 5);
        setTimeout(() => steps('stepper_b', 4, 1.01), 10);
      });
      await expect(bridge.runGcodeCommand('G1 X1\nG1 X2 F-1', async () => {
        report.get('toolhead')({ data: [[1, 0.01]] });
        steps('stepper_a', 500, 1.009);
        throw rejected;
      })).rejects.toBe(rejected);

      expect(client.request).toHaveBeenCalledWith(
        'gcode/script', { script: 'M400' }, { retryOnDisconnect: false },
      );
      expect(payloads.map(({ type }) => type)).toEqual(['commands', 'reply']);
      expect(payloads[0].commands.at(-1).A / stepAngleRad).toBeCloseTo(2);
      expect(payloads[0].commands.at(-1).B / stepAngleRad).toBeCloseTo(1);
      expect(payloads[1].reply).toBe('Invalid speed');

      await bridge.runGcodeCommand('G1 X2', async () => steps('stepper_a', 502, 2));
      expect(payloads[2].commands.at(-1).A / stepAngleRad).toBeCloseTo(3);
    } finally {
      bridge.close();
    }
  });

  test('an uncertain script outcome blocks later firmware execution until an acknowledged reset', async () => {
    let resetSent;
    const resetPayload = new Promise((resolve) => { resetSent = resolve; });
    const { client, drain, bridge, payloads } = createHarness({
      wsPort: await getFreePort(),
      onBroadcast: (payload) => {
        if (payload.type === 'reset') resetSent(payload);
      },
    });
    try {
      await bridge.syncMotionSources(['stepper_a']);
      const report = client.subscribe.mock.calls[0][2];
      await expect(bridge.runGcodeCommand('G1 X1', async () => {
        report({ start_mcu_position: 20, data: [[60_000, 2, 0]] });
        throw Object.assign(new Error('script timed out'), { code: 'ETIMEDOUT' });
      })).rejects.toThrow('script timed out');
      expect(payloads).toEqual([]);
      const next = jest.fn();
      await expect(bridge.runGcodeCommand('G1 X2', next)).rejects.toThrow('results since then are invalid');
      expect(next).not.toHaveBeenCalled();

      drain.mockImplementationOnce(async () => {
        report({ start_mcu_position: 22, data: [[60_000, 8, 0]] });
      });
      const reset = bridge.resetSimulation({ timeoutMs: 1000 });
      const { session } = await resetPayload;
      bridge.motionGuard.observe({ type: 'reset_ack', session });
      await reset;

      await bridge.runGcodeCommand('G1 X2', async () => {
        report({ start_mcu_position: 30, data: [[60_000, 2, 0]] });
      });
      expect(payloads[1].commands.at(-1).A / stepAngleRad).toBeCloseTo(2);
    } finally {
      bridge.close();
    }
  });

  test('a disconnect invalidates buffered motion and blocks subsequent commands', async () => {
    const { client, bridge, payloads } = createHarness();
    try {
      await bridge.syncMotionSources(['stepper_a']);
      const report = client.subscribe.mock.calls[0][2];
      await expect(bridge.runGcodeCommand('G1 X1', async () => {
        report({ start_mcu_position: 20, data: [[60_000, 2, 0]] });
        client.emit('disconnected');
      })).rejects.toThrow('Klippy disconnected');
      expect(payloads).toEqual([]);
      const execute = jest.fn();
      await expect(bridge.runGcodeCommand('G1 X2', execute)).rejects.toThrow('Klippy disconnected');
      expect(execute).not.toHaveBeenCalled();
    } finally {
      bridge.close();
    }
    expect(client.listenerCount('disconnected')).toBe(0);
  });

  test('a rejected Klippy script delivers the same physics inputs as its paired MCU recording', async () => {
    const { playFirmwareRecording } = await import('../../../integrations/shared/scheduleFirmwareRecording.js');
    const { FileFormat } = await import('../../../integrations/shared/fileFormatUtils.js');
    const fixture = path.resolve(__dirname, '../../fixtures/klipper_failed_script');
    const read = (name) => fs.readFileSync(path.join(fixture, name));
    const batches = read('api.ndjson').toString().trim().split('\n').map((line) => JSON.parse(line));
    const gcode = read('script.gcode').toString().trim();
    const { client, drain, bridge, payloads } = createHarness({ configPath: path.join(fixture, 'printer.cfg') });
    try {
      await bridge.syncMotionSources(['extruder', 'stepper_a', 'stepper_b', 'stepper_c'], ['toolhead']);
      const report = new Map(client.subscribe.mock.calls.map((call) => [call[1].name, call[2]]));
      drain.mockImplementationOnce(async () => {
        for (const { name, params } of batches) report.get(name)(params);
      });
      await expect(bridge.runGcodeCommand(gcode, async () => {
        throw Object.assign(new Error("Invalid speed in 'G1 X0 F-1'"), { code: 'WebRequestError' });
      })).rejects.toThrow('Invalid speed');

      const fromLog = [];
      await playFirmwareRecording(new Blob([read('mcu.serial')]).stream(), FileFormat.MCU_SERIAL, {
        command: (command) => fromLog.push(command),
        idle: (steps) => fromLog.push(...Array(steps).fill(null)),
      }, { dt: 1 / 500 });
      const fromApi = payloads[0].commands.flatMap((command) => (
        command.type === 'Idle' ? Array(command.steps).fill(null) : [command]
      ));
      expect(fromLog).toHaveLength(486);
      expect(fromApi).toEqual(fromLog);
    } finally {
      bridge.close();
    }
  });

  test.each([true, false])('rejects motion history beyond the retention window (tail received: %s)', async (hasTail) => {
    const { client, readMotionTime, bridge, payloads } = createHarness();
    try {
      await bridge.syncMotionSources(['stepper_a']);
      const report = client.subscribe.mock.calls[0][2];
      readMotionTime.mockReturnValueOnce({ print_time: 0, estimated_print_time: 0 })
        .mockReturnValueOnce({ print_time: 476.87, estimated_print_time: 0 });

      await expect(bridge.runGcodeCommand('G1 X1\nG4 P476000', async () => {
        if (hasTail) report({
          first_clock: 22_336_360_500, last_clock: 22_336_811_043,
          first_step_time: 446.72721, last_step_time: 446.73622086,
          start_mcu_position: 217, data: [[146_132, 2, 304_411]],
        });
      })).rejects.toThrow('Klipper motion history cannot be verified');
      expect(payloads).toEqual([]);
      const next = jest.fn();
      await expect(bridge.runGcodeCommand('G1 X2', next)).rejects.toThrow('results since then are invalid');
      expect(next).not.toHaveBeenCalled();
    } finally {
      bridge.close();
    }
  });

  test('rejects a gap in step clocks even when the reported position does not change', async () => {
    const { client, bridge, payloads } = createHarness();
    try {
      await bridge.syncMotionSources(['stepper_a']);
      const report = client.subscribe.mock.calls[0][2];
      await expect(bridge.runGcodeCommand('G1 X1', async () => {
        report({ first_clock: 60_000, last_clock: 120_000, start_mcu_position: 0, data: [[60_000, 2, 0]] });
        report({ first_clock: 300_000, last_clock: 300_000, start_mcu_position: 2, data: [[60_000, 1, 0]] });
      })).rejects.toThrow('incomplete Klipper step history for stepper_a');
      expect(payloads).toEqual([]);
    } finally {
      bridge.close();
    }
  });

  test('counts each stepper\'s MCU position from where it stood when the session began', async () => {
    const { client, klippyState, bridge, payloads } = createHarness();

    try {
      klippyState.emit('motion-sources-changed', { steppers: ['stepper_a', 'stepper_b'] });
      await flushMicrotasks();
      await flushMicrotasks();
      const handlersByStepper = new Map(client.subscribe.mock.calls.map((call) => [call[1].name, call[2]]));
      const batch = (name, startMcuPosition) => handlersByStepper.get(name)({
        first_clock: 0,
        start_mcu_position: startMcuPosition,
        data: [[60000, 2, 0]],
      });

      await bridge.runGcodeCommand('G1 A1', async () => {
        batch('stepper_a', 500);
        batch('stepper_a', 502);
        bridge.handleGcodeOutput('ok\n');
      });
      // Stepper B first moves in a later command, from where it stood all along.
      await bridge.runGcodeCommand('G1 A2 B1', async () => {
        batch('stepper_a', 504);
        batch('stepper_b', -70);
        bridge.handleGcodeOutput('ok\n');
      });

      const cmdPayloads = payloads.filter((payload) => payload.type === 'commands');
      expect(cmdPayloads).toHaveLength(2);
      expect(cmdPayloads[0].commands.at(-1).A / stepAngleRad).toBeCloseTo(4, 8);
      expect(cmdPayloads[0].commands.at(-1).B).toBeUndefined();
      expect(cmdPayloads[1].commands.at(-1).A / stepAngleRad).toBeCloseTo(6, 8);
      expect(cmdPayloads[1].commands.at(-1).B / stepAngleRad).toBeCloseTo(2, 8);
    } finally {
      bridge.close();
    }
  });

  test('an inverted dir_pin turns the simulated motor the other way, and M569.3 reads logically', async () => {
    // Klipper streams logical steps; its .serial carries the physical direction signal.
    // The simulator stands in for the MCU, so it applies `!` as the upload path does.
    // hangprinter_m569 already flips the torque of an inverted stepper.
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: !gpiochip1/gpio1
rotation_distance: 246.20
m569_address: 40.0

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
rotation_distance: 246.20
m569_address: 41.0
`);
    const encoderResolver = jest.fn(async () => ({ anglesDeg: [12.5, 3.25] }));
    const { client, klippyState, bridge, payloads } = createHarness({ configPath: tempConfig.configPath, encoderResolver });
    try {
      klippyState.emit('motion-sources-changed', { steppers: ['stepper_a', 'stepper_b'] });
      await flushMicrotasks();
      await flushMicrotasks();
      const handlersByStepper = new Map(client.subscribe.mock.calls.map((call) => [call[1].name, call[2]]));
      await bridge.runGcodeCommand('G1 Y30', async () => {
        handlersByStepper.get('stepper_a')({ first_clock: 0, start_mcu_position: 100, data: [[60000, 2, 0]] });
        handlersByStepper.get('stepper_a')({ first_clock: 1, start_mcu_position: 102, data: [[60000, -3, 0]] });
        handlersByStepper.get('stepper_b')({ first_clock: 0, start_mcu_position: 7, data: [[60000, 2, 0]] });
        bridge.handleGcodeOutput('ok\n');
      });
      const cmdPayloads = payloads.filter((payload) => payload.type === 'commands');
      expect(cmdPayloads).toHaveLength(1);
      // stepper_a has invertDir: +2 logical -> -2 physical, then -3 logical -> +3 physical => net +1 step.
      expect(cmdPayloads[0].commands.at(-1).A / stepAngleRad).toBeCloseTo(1, 8);
      expect(cmdPayloads[0].commands.at(-1).B / stepAngleRad).toBeCloseTo(2, 8);
      const result = await bridge.runGcodeCommand('M569.3 P40.0:41.0', async () => {
        bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
      });
      expect(result.reply).toBe('[-12.50, 3.25, ]');
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('a late batch from before a reset does not set the next session\'s MCU origin', async () => {
    // A WebSocket link, so the reset runs the bridge's own reset handling.
    const { client, klippyState, bridge, payloads } = createHarness({ wsPort: await getFreePort() });

    try {
      klippyState.emit('motion-sources-changed', { steppers: ['stepper_a'] });
      await flushMicrotasks();
      await flushMicrotasks();
      const handler = new Map(client.subscribe.mock.calls.map((call) => [call[1].name, call[2]])).get('stepper_a');
      const batch = (startMcuPosition) => handler({ first_clock: 0, start_mcu_position: startMcuPosition, data: [[60000, 2, 0]] });

      await bridge.runGcodeCommand('G1 A1', async () => {
        batch(500);
        // The next session starts while this command's output still arrives.
        const reset = bridge.resetSimulation({ timeoutMs: 1000 });
        bridge.motionGuard.observe({ type: 'reset_ack', session: bridge.motionGuard.session });
        await reset;
        batch(520);
        bridge.handleGcodeOutput('ok\n');
      });
      const nextSession = bridge.motionGuard.session;
      await bridge.runGcodeCommand('G1 A2', async () => {
        batch(530);
        bridge.handleGcodeOutput('ok\n');
      });

      const nextCmds = payloads
        .filter((payload) => payload.type === 'commands' && payload.session === nextSession);
      expect(nextCmds).toHaveLength(1);
      // Starts from 0 in the new session, moving by +2 steps (not +12 from the stale 520 batch).
      expect(nextCmds[0].commands.at(-1).A / stepAngleRad).toBeCloseTo(2, 8);
    } finally {
      bridge.close();
    }
  });

  test('forwards toolhead trapq batches into the API motion session', async () => {
    const { client, klippyState, bridge, payloads } = createHarness();

    try {
      klippyState.emit('motion-sources-changed', {
        steppers: ['stepper_a'],
        trapq: ['toolhead'],
      });
      await flushMicrotasks();
      await flushMicrotasks();

      const stepperHandler = client.subscribe.mock.calls.find(
        (call) => call[0] === 'motion_report/dump_stepper' && call[1].name === 'stepper_a',
      )[2];
      const trapqHandler = client.subscribe.mock.calls.find(
        (call) => call[0] === 'motion_report/dump_trapq' && call[1].name === 'toolhead',
      )[2];

      await bridge.runGcodeCommand('G1 X100', async () => {
        trapqHandler({
          data: [[1, 0.5, 0, 0, [0, 0, 0], [1, 0, 0]]],
        });
        stepperHandler({
          first_clock: 0,
          first_time: 1.005,
          start_mcu_position: 0,
          data: [[60000, 1, 0]],
        });
      });

      const cmdPayload = payloads.find((payload) => payload.type === 'commands');
      expect(cmdPayload).toMatchObject({
        type: 'commands',
        gcode: 'G1 X100',
      });
      // Step lands 5ms after trapq start (2.5 buckets -> buckets 0..2), preceded by no wall-clock pacer.
      expect(cmdPayload.commands.at(-1).A / stepAngleRad).toBeCloseTo(1, 8);
    } finally {
      bridge.close();
    }
  });

  test('finishes a motion session as soon as stepper coverage reaches the trapq end', async () => {
    const { client, klippyState, bridge } = createHarness({
      motionIdleMs: 250,
    });

    try {
      klippyState.emit('motion-sources-changed', {
        steppers: ['stepper_a'],
        trapq: ['toolhead'],
      });
      await flushMicrotasks();
      await flushMicrotasks();

      const stepperHandler = client.subscribe.mock.calls.find(
        (call) => call[0] === 'motion_report/dump_stepper' && call[1].name === 'stepper_a',
      )[2];
      const trapqHandler = client.subscribe.mock.calls.find(
        (call) => call[0] === 'motion_report/dump_trapq' && call[1].name === 'toolhead',
      )[2];

      const resultPromise = bridge.runGcodeCommand('G1 X100', async () => {
        trapqHandler({
          data: [[10.0, 0.6, 0, 0, [0, 0, 0], [1, 0, 0]]],
        });
        stepperHandler({
          first_clock: 0,
          start_mcu_position: 0,
          last_time: 10.2,
          data: [[60000, 1, 0]],
        });
      });

      await expect(Promise.race([
        resultPromise.then(() => 'resolved'),
        new Promise((resolve) => setTimeout(() => resolve('timeout'), 50)),
      ])).resolves.toBe('timeout');

      stepperHandler({
        first_clock: 60_000,
        start_mcu_position: 1,
        last_time: 10.595,
        data: [[60000, 1, 0]],
      });

      await expect(Promise.race([
        resultPromise,
        new Promise((resolve) => setTimeout(() => resolve('timeout'), 50)),
      ])).resolves.toMatchObject({
        reply: 'ok',
        hadMotion: true,
        printedLiveOutput: false,
      });
    } finally {
      bridge.close();
    }
  });

  test('subscribes to dump_trapq only in debug mode and logs trapq batches', async () => {
    const debugEntries = [];
    const { client, klippyState, bridge } = createHarness({
      debugTrapq: true,
      debugLog: (event, payload) => debugEntries.push({ event, ...payload }),
    });

    try {
      klippyState.emit('motion-sources-changed', {
        steppers: ['stepper_a'],
        trapq: ['toolhead'],
      });
      await flushMicrotasks();
      await flushMicrotasks();

      expect(client.subscribe).toHaveBeenCalledWith(
        'motion_report/dump_trapq',
        { name: 'toolhead' },
        expect.any(Function),
        { id: 'sub:motion:trapq:toolhead', onResponse: expect.any(Function) },
      );

      const trapqHandler = client.subscribe.mock.calls.find(
        (call) => call[0] === 'motion_report/dump_trapq' && call[1].name === 'toolhead',
      )[2];
      trapqHandler({
        data: [[0, 1, 2, 3, 4, 5]],
      });

      expect(debugEntries).toEqual(expect.arrayContaining([
        expect.objectContaining({
          event: 'api-response',
          method: 'motion_report/dump_trapq',
          channel: 'initial',
          name: 'toolhead',
          result: { header: ['interval', 'count', 'add'] },
        }),
        expect.objectContaining({
          event: 'api-response',
          method: 'motion_report/dump_trapq',
          channel: 'async',
          name: 'toolhead',
          params: { data: [[0, 1, 2, 3, 4, 5]] },
        }),
      ]));
    } finally {
      bridge.close();
    }
  });

  test('overrides placeholder M569.3 output with simulated encoder values', async () => {
    const encoderResolver = jest.fn(async ({ axes }) => {
      expect(axes).toEqual(['A', 'B']);
      return { anglesDeg: [12.3456, -4.4], forceObservation: { source: 'simulator', step: 7 },
        simulationClock: { source: 'browser.researchClock', time_ms: 14, generation: 1, wall_time_ms: 99 } };
    });
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge, payloads } = createHarness({ encoderResolver, configPath: tempConfig.configPath });

    try {
      const result = await bridge.runGcodeCommand('M569.3 Pstepper_a:stepper_b', async () => {
        const forwarded = bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
        expect(forwarded).toEqual([]);
      });

      expect(encoderResolver).toHaveBeenCalledTimes(1);
      expect(result).toMatchObject({
        reply: '[12.35, -4.40, ]',
        // The reply's clock sample, not a later poll, times the read.
        forceObservation: { source: 'simulator', step: 7,
          clock_sample: { source: 'browser.researchClock', time_ms: 14, generation: 1 } },
        hadMotion: false,
        printedLiveOutput: false,
      });
      expect(payloads).toEqual([
        {
          type: 'reply',
          gcode: 'M569.3 Pstepper_a:stepper_b',
          reply: '[12.35, -4.40, ]',
        },
      ]);
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('uses configured M569 addresses from the Klipper config file', async () => {
    const tempDir = fs.mkdtempSync(path.join(os.tmpdir(), 'hp-sim5-klipper-'));
    const configPath = path.join(tempDir, 'printer.cfg');
    fs.writeFileSync(configPath, `
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
m569_address: 55.0

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
m569_address: 56.0
`, 'utf8');

    const encoderResolver = jest.fn(async ({ axes }) => {
      expect(axes).toEqual(['A', 'B']);
      return { anglesDeg: [12.3456, -4.4], forceObservation: { source: 'simulator', step: 7 } };
    });
    const { bridge, payloads } = createHarness({ encoderResolver, configPath });

    try {
      const result = await bridge.runGcodeCommand('M569.3 P55.0:56.0', async () => {
        const forwarded = bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
        expect(forwarded).toEqual([]);
      });

      expect(encoderResolver).toHaveBeenCalledTimes(1);
      expect(result).toMatchObject({
        reply: '[12.35, -4.40, ]',
        forceObservation: { source: 'simulator', step: 7 },
        hadMotion: false,
        printedLiveOutput: false,
      });
      expect(payloads).toEqual([
        {
          type: 'reply',
          gcode: 'M569.3 P55.0:56.0',
          reply: '[12.35, -4.40, ]',
        },
      ]);
    } finally {
      bridge.close();
      fs.rmSync(tempDir, { recursive: true, force: true });
    }
  });

  test('tracks M569.3 S references locally across simulated encoder reads', async () => {
    const encoderResolver = jest.fn(async ({ axes }) => {
      expect(axes).toEqual(['A']);
      return [90];
    });
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge } = createHarness({ encoderResolver, configPath: tempConfig.configPath });

    try {
      const setReference = await bridge.runGcodeCommand('M569.3 Pstepper_a S', async () => {
        bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
      });
      const relative = await bridge.runGcodeCommand('M569.3 Pstepper_a', async () => {
        bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
      });

      expect(setReference.reply).toBe('[0.00, ]');
      expect(relative.reply).toBe('[0.00, ]');
      expect(encoderResolver).toHaveBeenCalledTimes(2);
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('falls back to the Klipper placeholder reply when no simulator encoder is available', async () => {
    const encoderResolver = jest.fn(async () => []);
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge, payloads } = createHarness({ encoderResolver, configPath: tempConfig.configPath });

    try {
      const result = await bridge.runGcodeCommand('M569.3 Pstepper_a:stepper_b', async () => {
        const forwarded = bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
        expect(forwarded).toEqual([]);
      });

      expect(result).toMatchObject({
        reply: 'Error: M569.3: Message not received',
        printedLiveOutput: false,
      });
      expect(payloads).toEqual([
        {
          type: 'reply',
          gcode: 'M569.3 Pstepper_a:stepper_b',
          reply: 'Error: M569.3: Message not received',
        },
      ]);
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('a known delivery failure fails the command instead of returning a firmware result', async () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
`);
    let bridge;
    const encoderResolver = jest.fn(async () => {
      bridge.motionGuard.observe({ type: 'commands_rejected', reason: 'file_job_owns_playback', session: bridge.motionGuard.session });
      throw bridge.motionGuard.fault;
    });
    ({ bridge } = createHarness({ encoderResolver, configPath: tempConfig.configPath }));
    try {
      // The encoder override does not swallow the failure behind Klipper's placeholder reply.
      await expect(bridge.runGcodeCommand('M569.3 Pstepper_a', async () => {
        bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
      })).rejects.toThrow('rejected motion (file_job_owns_playback)');
      const execute = jest.fn();
      await expect(bridge.runGcodeCommand('G1 X1', execute)).rejects.toThrow('rejected motion');
      expect(execute).not.toHaveBeenCalled();
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('an unanswered simulated read replies as unanswered, never with the firmware placeholder value', async () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
`);
    const encoderResolver = jest.fn(async () => { throw new Error('Browser simulator did not answer within 5 ms'); });
    const { bridge } = createHarness({ encoderResolver, configPath: tempConfig.configPath });
    try {
      const result = await bridge.runGcodeCommand('M569.3 Pstepper_a', async () => {
        bridge.handleGcodeOutput('[123.000, ]\n');
      });
      expect(result.reply).toBe('Error: M569.3: Message not received');
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('translates M569.4 torque replies into hp-sim torque mode commands', async () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge, payloads } = createHarness({ configPath: tempConfig.configPath });

    try {
      const result = await bridge.runGcodeCommand('M569.4 Pstepper_a:stepper_b T1.0:2.0', async () => {
        const forwarded = bridge.handleGcodeOutput('-0.039185 Nm, -0.078369 Nm,\n');
        expect(forwarded).toEqual(['-0.039185 Nm, -0.078369 Nm,']);
      });

      expect(result).toMatchObject({
        reply: '-0.039185 Nm, -0.078369 Nm,',
        printedLiveOutput: true,
      });
      expect(payloads).toEqual([
        expect.objectContaining({
          type: 'command',
          gcode: 'M569.4 Pstepper_a:stepper_b T1.0:2.0',
          command: expect.objectContaining({
            type: 'SetTorqueMode',
            axis: 'A',
            driver: 'stepper_a',
            torqueNm: -0.039185,
          }),
        }),
        expect.objectContaining({
          type: 'command',
          gcode: 'M569.4 Pstepper_a:stepper_b T1.0:2.0',
          command: expect.objectContaining({
            type: 'SetTorqueMode',
            axis: 'B',
            driver: 'stepper_b',
            torqueNm: -0.078369,
          }),
        }),
        {
          type: 'reply',
          gcode: 'M569.4 Pstepper_a:stepper_b T1.0:2.0',
          reply: '-0.039185 Nm, -0.078369 Nm,',
        },
      ]);
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('translates mixed M569.4 position and torque replies into hp-sim mode changes', async () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge, payloads } = createHarness({ configPath: tempConfig.configPath });

    try {
      await bridge.runGcodeCommand('M569.4 Pstepper_a:stepper_b T0:2.0', async () => {
        bridge.handleGcodeOutput('pos_mode, -0.078369 Nm,\n');
      });

      expect(payloads).toEqual([
        expect.objectContaining({
          type: 'command',
          gcode: 'M569.4 Pstepper_a:stepper_b T0:2.0',
          command: expect.objectContaining({
            type: 'SetPositionMode',
            axis: 'A',
            driver: 'stepper_a',
            torqueNm: 0,
          }),
        }),
        expect.objectContaining({
          type: 'command',
          gcode: 'M569.4 Pstepper_a:stepper_b T0:2.0',
          command: expect.objectContaining({
            type: 'SetTorqueMode',
            axis: 'B',
            driver: 'stepper_b',
            torqueNm: -0.078369,
          }),
        }),
        {
          type: 'reply',
          gcode: 'M569.4 Pstepper_a:stepper_b T0:2.0',
          reply: 'pos_mode, -0.078369 Nm,',
        },
      ]);
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('reports missing m569_address when a named stepper lacks one in a mixed config', async () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
m569_address: 55.0

[stepper_b]
step_pin: gpiochip1/gpio3
dir_pin: gpiochip1/gpio4
enable_pin: gpiochip1/gpio5
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge } = createHarness({ configPath: tempConfig.configPath });

    try {
      const result = await bridge.runGcodeCommand('M569.4 Pstepper_a:stepper_b T1.0:2.0', async () => {
        bridge.handleGcodeOutput('m569_address not configured for stepper_b\n');
      });

      expect(result.reply).toBe('m569_address not configured for stepper_b');
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  test('reports unknown M569 tokens when no stepper name or address matches', async () => {
    const tempConfig = createTempKlipperConfig(`
[stepper_a]
step_pin: gpiochip1/gpio0
dir_pin: gpiochip1/gpio1
enable_pin: gpiochip1/gpio2
microsteps: 16
rotation_distance: 246.20
`);
    const { bridge } = createHarness({ configPath: tempConfig.configPath });

    try {
      const result = await bridge.runGcodeCommand('M569.3 Pdoes_not_exist', async () => {
        bridge.handleGcodeOutput('does_not_exist did not match any stepper name or m569_address.\n');
      });

      expect(result.reply).toBe('does_not_exist did not match any stepper name or m569_address.');
    } finally {
      bridge.close();
      tempConfig.cleanup();
    }
  });

  describe('machines with more than four anchors', () => {
    const repoRoot = path.resolve(__dirname, '../../..');
    const HP5 = path.join(repoRoot, 'public/klipper/hp5/printer-hp5-linux-mcu.cfg');
    const HP5R = path.join(repoRoot, 'public/klipper/hp5_pulley_reduced/printer-hp5_pulley_reduced-linux-mcu.cfg');
    const CUBECORNERS = path.join(repoRoot, 'public/klipper/cubecorners/printer-cubecorners-linux-mcu.cfg');
    // Autocal's per-anchor raw-move letters (RRF axis order) and Klipper's names for the same anchors.
    const RRF_LETTERS = ['X', 'Y', 'Z', 'U', 'V', 'W', 'A', 'B'];
    const STEPPERS = ['stepper_a', 'stepper_b', 'stepper_c', 'stepper_d', 'stepper_e', 'stepper_f', 'stepper_g', 'stepper_h'];
    const SPOOLS = ['A', 'B', 'C', 'D', 'I', 'J', 'L', 'O'];

    test.each([['HP5', HP5, 5], ['CubeCorners', CUBECORNERS, 8]])(
      '%s: Autocal raw moves reach the stepper of the same anchor',
      (_name, configPath, anchors) => {
        const { bridge } = createHarness({ configPath });
        try {
          for (let index = 0; index < anchors; index += 1) {
            expect(bridge.rewriteGcodeLine(`G1 H2 ${RRF_LETTERS[index]}5 F600`))
              .toBe(`FORCE_MOVE STEPPER=${STEPPERS[index]} DISTANCE=5 VELOCITY=10 ACCEL=500`);
          }
          // No anchor beyond the machine's own, and never the extruder.
          if (anchors < 8) {
            expect(bridge.rewriteGcodeLine(`G1 H2 ${RRF_LETTERS[anchors]}5 F600`))
              .toBe(`G1 H2 ${RRF_LETTERS[anchors]}5 F600`);
          }
        } finally {
          bridge.close();
        }
      },
    );

    test('CubeCorners: M569.3 on drivers 40.0-47.0 reads spools A B C D I J L O', async () => {
      const encoderResolver = jest.fn(async ({ axes }) => ({ anglesDeg: axes.map((_axis, i) => i + 0.5) }));
      const { bridge } = createHarness({ encoderResolver, configPath: CUBECORNERS });
      try {
        const result = await bridge.runGcodeCommand('M569.3 P40.0:41.0:42.0:43.0:44.0:45.0:46.0:47.0', async () => {
          bridge.handleGcodeOutput('Error: M569.3: Message not received\n');
        });
        expect(encoderResolver).toHaveBeenCalledWith(expect.objectContaining({ axes: SPOOLS }));
        expect(result.reply).toBe('[0.50, 1.50, 2.50, 3.50, 4.50, 5.50, 6.50, 7.50, ]');
      } finally {
        bridge.close();
      }
    });

    test('HP5: M569.4 on driver 44.0 puts spool I, not the extruder, in torque mode', async () => {
      const { bridge, payloads } = createHarness({ configPath: HP5 });
      try {
        await bridge.runGcodeCommand('M569.4 P44.0 T10', async () => {
          bridge.handleGcodeOutput('-0.300000 Nm,\n');
        });
        const commands = payloads.filter((payload) => payload.type === 'command').map((payload) => payload.command);
        expect(commands).toEqual([expect.objectContaining({
          type: 'SetTorqueMode', axis: 'I', driver: '44.0', torqueNm: -0.3,
        })]);
      } finally {
        bridge.close();
      }
    });

    test('catalog descriptors carry anchor index, spool axis and per-anchor mechanical advantage', async () => {
      const { buildMotorCatalogFromConfig } = await import('../../../integrations/klipper/klipperMotorAddressConfig.js');
      const cube = buildMotorCatalogFromConfig(CUBECORNERS);
      const anchors = cube.stepperDescriptors.filter((descriptor) => descriptor.anchorIndex !== null);
      expect(anchors.map((d) => [d.stepperName, d.anchorIndex, d.axis, d.addressKey])).toEqual(
        STEPPERS.map((name, i) => [name, i, SPOOLS[i], `${40 + i}.0`]),
      );
      expect(cube.stepperByName.get('extruder')).toMatchObject({ axis: 'E', anchorIndex: null });
      const hp5r = buildMotorCatalogFromConfig(HP5R);
      expect(hp5r.stepperDescriptors.filter((d) => d.anchorIndex !== null).map((d) => d.mechanicalAdvantage))
        .toEqual([2, 2, 2, 2, 4]);
    });
  });
});
