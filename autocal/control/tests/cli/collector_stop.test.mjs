import { spawn } from 'node:child_process';
import http from 'node:http';
import path from 'node:path';
import { createMotorHold } from '../../primitives/motor_hold.mjs';

const COLLECTOR = path.resolve('autocal/control/cli/collect_sweep_data.mjs');
const HOLD = 'M569.4 P40.0:41.0:42.0 T0.0:0.0:0.0';
const HELD = 'pos_mode, pos_mode, pos_mode, ';
const TORQUE = 'M569.4 P40.0:41.0:42.0 T1:1:1';

const wait = ms => new Promise(resolve => { setTimeout(resolve, ms); });

// A printer that takes G-code over HTTP. `answer` returns a reply, or null to never reply.
async function startPrinter(answer) {
  const lines = [];
  let firstLine;
  const contacted = new Promise(resolve => { firstLine = resolve; });
  const server = http.createServer(async (request, response) => {
    let body = '';
    for await (const chunk of request) body += chunk;
    lines.push(body);
    firstLine();
    const reply = await answer(body);
    if (reply !== null) response.end(reply);
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  return {
    lines, contacted, url: `http://127.0.0.1:${server.address().port}`,
    close: () => { server.closeAllConnections(); server.close(); },
  };
}

// Starts a collection, runs `stop(child)` once the first command arrives, and waits for the end.
async function stopCollectorMidCommand(answer, stop, args = []) {
  const printer = await startPrinter(answer);
  const child = spawn(process.execPath, [COLLECTOR, '--machineType', 'slideprinter', '--no-ws',
    '--server', printer.url, '--output-file', '/dev/null', ...args], { stdio: ['ignore', 'pipe', 'pipe'] });
  let output = '';
  child.stdout.on('data', data => { output += data; });
  child.stderr.on('data', data => { output += data; });
  const exited = new Promise(resolve => child.once('exit', resolve));
  try {
    await Promise.race([printer.contacted, exited]);
    await stop(child);
    return { code: await exited, lines: printer.lines, output };
  } finally {
    child.kill('SIGKILL');
    printer.close();
  }
}

// Holds at once, and answers any other command after `ms`.
const slowly = ms => async line => {
  if (line === HOLD) return HELD;
  await wait(ms);
  return '';
};

describe('stopping a collection holds the motors', () => {
  test.each([['SIGINT', 130], ['SIGTERM', 143], ['SIGHUP', 129]])('%s during a command', async (signal, code) => {
    const result = await stopCollectorMidCommand(slowly(300), child => child.kill(signal));
    expect(result.lines.at(-1)).toBe(HOLD);
    expect(result.lines.filter(line => line === HOLD)).toHaveLength(1);
    expect(result.code).toBe(code);
    expect(result.output).not.toContain('MOTORS MAY STILL BE PULLING');
  }, 15000);

  test('repeated signals do not cut the hold short', async () => {
    const result = await stopCollectorMidCommand(slowly(800), async child => {
      child.kill('SIGTERM');
      await wait(300);
      child.kill('SIGTERM');
      child.kill('SIGINT');
    });
    expect(result.lines.at(-1)).toBe(HOLD);
    expect(result.code).toBe(143);
  }, 15000);

  test('a command answered while the first hold awaits its reply is followed by another hold', async () => {
    const events = [];
    const result = await stopCollectorMidCommand(async line => {
      if (line === HOLD) {
        events.push('hold');
        await wait(800);
        return HELD;
      }
      await wait(1400);
      events.push('command');
      return '';
    }, child => child.kill('SIGTERM'));
    expect(events).toEqual(['hold', 'command', 'hold']);
    expect(result.code).toBe(143);
  }, 15000);

  test('losing the reader of its output stops the collector', async () => {
    const result = await stopCollectorMidCommand(slowly(300), child => {
      child.stdout.destroy();
      child.stderr.destroy();
    }, ['--debug-gcode', '--debug-gcode-responses']);
    expect(result.lines.at(-1)).toBe(HOLD);
    expect(result.code).toBe(1);
  }, 15000);

  test('a refused hold is reported and changes the exit code', async () => {
    const result = await stopCollectorMidCommand(
      line => (line === HOLD ? 'Warning: motor 41.0 is hot\nError: M569.4 failed' : ''), child => child.kill('SIGTERM'),
    );
    expect(result.code).toBe(4);
    expect(result.output).toContain('MOTORS MAY STILL BE PULLING');
  }, 15000);

  test('a command that never gets a reply leaves the hold unconfirmed', async () => {
    const result = await stopCollectorMidCommand(line => (line === HOLD ? HELD : null), child => child.kill('SIGTERM'));
    expect(result.lines.at(-1)).toBe(HOLD);
    expect(result.code).toBe(4);
    expect(result.output).toContain('an earlier command got no reply');
  }, 15000);
});

describe('createMotorHold', () => {
  const MOTORS = ['40.0', '41.0', '42.0'];
  let error;
  beforeEach(() => { error = jest.spyOn(console, 'error').mockImplementation(() => {}); });
  afterEach(() => error.mockRestore());

  test('waits for the torque command already sent, then blocks later ones', async () => {
    const sent = [];
    const motors = createMotorHold(MOTORS, async line => { sent.push(line); return { reply: HELD }; });
    let arrive;
    const torque = motors.run(() => new Promise(resolve => { arrive = resolve; }).then(() => sent.push(TORQUE)));
    const stopped = motors.stop();
    expect(() => motors.run(() => sent.push('late'))).toThrow('Collection stopped');
    arrive();
    await torque;
    expect(await stopped).toBe(true);
    expect(await motors.stop()).toBe(true);
    expect(sent).toEqual([TORQUE, HOLD]);
  });

  test('holds again when a torque command takes effect after the first hold', async () => {
    const sent = [];
    const motors = createMotorHold(MOTORS, async line => { sent.push(line); return { reply: HELD }; }, { inFlightWaitMs: 20 });
    motors.run(() => wait(100).then(() => sent.push(TORQUE)));
    expect(await motors.stop()).toBe(true);
    expect(sent).toEqual([HOLD, TORQUE, HOLD]);
  });

  test('holds again when a torque command takes effect before the first hold is acknowledged', async () => {
    const applied = [];
    const motors = createMotorHold(MOTORS, async line => {
      applied.push(line);
      await wait(200);
      return { reply: HELD };
    }, { inFlightWaitMs: 20 });
    motors.run(() => wait(100).then(() => applied.push(TORQUE)));
    expect(await motors.stop()).toBe(true);
    expect(applied).toEqual([HOLD, TORQUE, HOLD]);
  });

  test.each([
    ['a lost reply', new Error('socket hang up'), false],
    ['a refused connection', new TypeError('fetch failed', { cause: { code: 'ECONNREFUSED' } }), true],
  ])('after %s', async (_name, failure, held) => {
    const motors = createMotorHold(MOTORS, async () => ({ reply: HELD }));
    await motors.run(() => Promise.reject(failure)).catch(() => {});
    expect(await motors.stop()).toBe(held);
    expect(error).toHaveBeenCalledTimes(held ? 0 : 1);
  });

  test.each([
    [HELD, true],
    [`Warning: motor 41.0 is hot\n${HELD}`, true],
    [`Warning: motor 41.0 is hot\nError: M569.4 failed`, false],
    [`${HELD}\nError: M569.4 failed`, false],
    ['pos_mode, ', false],
    ['pos_mode, 0.100000 Nm, pos_mode, ', false],
    ['', false],
    [undefined, false],
  ])('reply %j confirms the hold: %s', async (reply, held) => {
    expect(await createMotorHold(MOTORS, async () => ({ reply })).stop()).toBe(held);
  });

  test('gives up on a printer that never answers', async () => {
    const motors = createMotorHold(MOTORS, () => new Promise(() => {}), { timeoutMs: 20 });
    expect(await motors.stop()).toBe(false);
    expect(error).toHaveBeenCalledWith(expect.stringContaining('MOTORS MAY STILL BE PULLING'));
  });
});
