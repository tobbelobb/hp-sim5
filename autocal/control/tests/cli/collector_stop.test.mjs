import { spawn } from 'node:child_process';
import http from 'node:http';
import path from 'node:path';
import { createMotorHold } from '../../primitives/motor_hold.mjs';

const COLLECTOR = path.resolve('autocal/control/cli/collect_sweep_data.mjs');
const HOLD = 'M569.4 P40.0:41.0:42.0 T0.0:0.0:0.0';
const TORQUE = 'M569.4 P40.0:41.0:42.0 T1:1:1';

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
    const reply = answer(body);
    if (reply !== null) response.end(reply);
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  return {
    lines, contacted, url: `http://127.0.0.1:${server.address().port}`,
    close: () => { server.closeAllConnections(); server.close(); },
  };
}

async function stopCollectorMidCommand(answer, signal, args = []) {
  const printer = await startPrinter(answer);
  const child = spawn(process.execPath, [COLLECTOR, '--machineType', 'slideprinter', '--no-ws',
    '--server', printer.url, '--output-file', '/dev/null', ...args], { stdio: ['ignore', 'pipe', 'pipe'] });
  let output = '';
  child.stdout.on('data', data => { output += data; });
  child.stderr.on('data', data => { output += data; });
  const exited = new Promise(resolve => child.once('exit', resolve));
  try {
    await Promise.race([printer.contacted, exited]);
    child.kill(signal);
    return { code: await exited, lines: printer.lines, output };
  } finally {
    child.kill('SIGKILL');
    printer.close();
  }
}

describe('stopping a collection holds the motors', () => {
  test.each([['SIGINT', 130], ['SIGTERM', 143], ['SIGHUP', 129]])('%s during an unanswered command', async (signal, code) => {
    const result = await stopCollectorMidCommand(line => (line === HOLD ? '' : null), signal);
    expect(result.lines.at(-1)).toBe(HOLD);
    expect(result.lines.filter(line => line === HOLD)).toHaveLength(1);
    expect(result.code).toBe(code);
  }, 15000);

  test('a refused hold is reported and changes the exit code', async () => {
    const result = await stopCollectorMidCommand(line => (line === HOLD ? 'Error: M569.4 failed' : null), 'SIGTERM');
    expect(result.code).toBe(4);
    expect(result.output).toContain('MOTORS MAY STILL BE PULLING');
  }, 15000);
});

describe('createMotorHold', () => {
  test('waits for the torque command already sent, then blocks later ones', async () => {
    const sent = [];
    const motors = createMotorHold(['40.0', '41.0', '42.0'], async line => { sent.push(line); return { reply: '' }; });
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

  test('gives up on a printer that never answers', async () => {
    const error = jest.spyOn(console, 'error').mockImplementation(() => {});
    const motors = createMotorHold(['40.0'], () => new Promise(() => {}), { timeoutMs: 20 });
    expect(await motors.stop()).toBe(false);
    expect(error).toHaveBeenCalledWith(expect.stringContaining('MOTORS MAY STILL BE PULLING'));
    error.mockRestore();
  });
});
