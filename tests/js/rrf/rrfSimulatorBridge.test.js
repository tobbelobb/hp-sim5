import net from 'node:net';
import http from 'node:http';
import { WebSocket } from 'ws';

import { createGcodeBridge } from '../../../integrations/rrf/rrfSimulatorBridge.mjs';

function sleep(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

async function getFreePort() {
  return new Promise((resolve, reject) => {
    const server = net.createServer();
    server.listen(0, '127.0.0.1', () => {
      const address = server.address();
      const port = typeof address === 'object' && address ? address.port : null;
      server.close((err) => {
        if (err) {
          reject(err);
          return;
        }
        resolve(port);
      });
    });
    server.on('error', reject);
  });
}

async function waitFor(predicate, timeoutMs = 1000) {
  const startMs = Date.now();
  // eslint-disable-next-line no-constant-condition
  while (true) {
    if (predicate()) {
      return;
    }
    if (Date.now() - startMs > timeoutMs) {
      throw new Error(`Timed out after ${timeoutMs}ms`);
    }
    // eslint-disable-next-line no-await-in-loop
    await sleep(10);
  }
}

async function waitForOpen(socket) {
  if (socket.readyState === WebSocket.OPEN) {
    return;
  }
  await new Promise((resolve, reject) => {
    socket.once('open', resolve);
    socket.once('error', reject);
  });
}

async function closeSocket(socket) {
  if (!socket || socket.readyState === WebSocket.CLOSED) {
    return;
  }
  await new Promise((resolve) => {
    socket.once('close', resolve);
    socket.close();
  });
}

function createEncoderClient(url, anglesDeg) {
  const socket = new WebSocket(url);
  const requests = [];
  socket.on('message', (data) => {
    const payload = JSON.parse(data.toString());
    if (payload?.type !== 'encoder_request') {
      return;
    }
    requests.push(payload);
    socket.send(JSON.stringify({
      type: 'encoder_response',
      requestId: payload.requestId,
      session: payload.session,
      anglesDeg,
    }));
  });
  return {
    socket,
    requests,
  };
}

describe('createGcodeBridge encoder websocket routing', () => {
  test('simulation-clock refresh tolerates a browser frame longer than two seconds', async () => {
    const wsPort = await getFreePort();
    const context = createGcodeBridge({ wsPort, sim: true, quiet: true });
    const socket = new WebSocket(`ws://127.0.0.1:${wsPort}`);
    socket.on('message', data => {
      const request = JSON.parse(data.toString());
      if (request.type !== 'encoder_request' || request.axes.length) return;
      setTimeout(() => socket.send(JSON.stringify({
        type: 'encoder_response', requestId: request.requestId, session: request.session,
        simulationClock: { time_ms: 123, generation: 0 },
      })), 2100);
    });
    try {
      await waitForOpen(socket);
      await context.simulationClock.refresh();
      expect(context.simulationClock.now()).toBe(123);
      await expect(context.sendEncoderRequest(['A'], 10)).rejects.toThrow('encoder request (A) within 10 ms');
    } finally {
      await closeSocket(socket);
      context.close();
    }
  });

  test('sends encoder requests only to the most recently connected client', async () => {
    const wsPort = await getFreePort();
    const bridgeContext = createGcodeBridge({
      server: 'http://127.0.0.1:9',
      wsPort,
      quiet: true,
    });
    const wsUrl = `ws://127.0.0.1:${wsPort}`;
    const firstClient = createEncoderClient(wsUrl, [11]);
    const secondClient = createEncoderClient(wsUrl, [22]);

    try {
      await waitForOpen(firstClient.socket);
      await waitForOpen(secondClient.socket);
      await waitFor(() => bridgeContext.getReadyWsClients().length === 2);

      const response = await bridgeContext.sendEncoderRequest(['X'], 500);

      expect(response.anglesDeg).toEqual([22]);
      expect(firstClient.requests).toHaveLength(0);
      expect(secondClient.requests).toHaveLength(1);
    } finally {
      await closeSocket(firstClient.socket);
      await closeSocket(secondClient.socket);
      bridgeContext.close();
    }
  });

  test('falls back to an older ready client when the preferred client disconnects', async () => {
    const wsPort = await getFreePort();
    const bridgeContext = createGcodeBridge({
      server: 'http://127.0.0.1:9',
      wsPort,
      quiet: true,
    });
    const wsUrl = `ws://127.0.0.1:${wsPort}`;
    const firstClient = createEncoderClient(wsUrl, [11]);
    const secondClient = createEncoderClient(wsUrl, [22]);

    try {
      await waitForOpen(firstClient.socket);
      await waitForOpen(secondClient.socket);
      await waitFor(() => bridgeContext.getReadyWsClients().length === 2);

      await closeSocket(secondClient.socket);
      await waitFor(() => bridgeContext.getReadyWsClients().length === 1);

      const response = await bridgeContext.sendEncoderRequest(['X'], 500);

      expect(response.anglesDeg).toEqual([11]);
      expect(firstClient.requests).toHaveLength(1);
      expect(secondClient.requests).toHaveLength(0);
    } finally {
      await closeSocket(firstClient.socket);
      await closeSocket(secondClient.socket);
      bridgeContext.close();
    }
  });
});

// Exercise the production HTTP-to-WebSocket encoder path with an HTTP firmware stub.
async function withCommandFixture(options, onRequest, check) {
  const firmware = http.createServer((_request, response) => response.end('ok'));
  await new Promise(resolve => firmware.listen(0, '127.0.0.1', resolve));
  const wsPort = await getFreePort();
  const context = createGcodeBridge({ server: `http://127.0.0.1:${firmware.address().port}`, wsPort, quiet: true, ...options });
  const socket = new WebSocket(`ws://127.0.0.1:${wsPort}`);
  const timers = [];
  const later = (callback, ms) => timers.push(setTimeout(callback, ms));
  socket.on('message', data => {
    const request = JSON.parse(data.toString());
    if (request.type === 'encoder_request') onRequest(request, socket, later);
  });
  try {
    await waitForOpen(socket);
    await check(context, socket);
  } finally {
    timers.forEach(clearTimeout);
    await closeSocket(socket);
    context.close();
    await new Promise(resolve => firmware.close(resolve));
  }
}

const encoderCommand = 'M569.3 P40.0:41.0:42.0:43.0';

describe('M569.3 encoder reply budgets', () => {
  test('a shorter command deadline bounds an explicit long encoder budget', async () => {
    await withCommandFixture({ encoderTimeoutMs: 120000 }, () => {}, async context => {
      const started = Date.now();
      const result = await context.sendGcodeLine(encoderCommand, { timeout: 80 });
      expect(result.reply).toMatch(/within 80 ms/);
      expect(Date.now() - started).toBeLessThan(2000);
    });
  });

  test('a missing reply fails within the configured short encoder budget', async () => {
    await withCommandFixture({ encoderTimeoutMs: 60 }, () => {}, async context => {
      const result = await context.sendGcodeLine(encoderCommand, { timeout: 1000 });
      expect(result.reply).toMatch(/within 60 ms/);
    });
  });

  test('a pending request remains bounded when its client disconnects', async () => {
    await withCommandFixture({ encoderTimeoutMs: 80 }, (_request, socket, later) => {
      later(() => socket.close(), 20);
    }, async context => {
      const result = await context.sendGcodeLine(encoderCommand, { timeout: 120000 });
      expect(result.reply).toMatch(/within 80 ms/);
    });
  });

  test('a disconnected simulator still fails immediately', async () => {
    await withCommandFixture({ encoderTimeoutMs: 120000 }, () => {}, async (context, socket) => {
      await closeSocket(socket);
      await waitFor(() => context.getReadyWsClients().length === 0);
      const result = await context.sendGcodeLine(encoderCommand, { timeout: 120000 });
      expect(result.reply).toMatch(/disconnected; no WebSocket client/);
    });
  });

  test('concurrent replies route by request ID and ignore an unknown ID', async () => {
    const requests = [];
    await withCommandFixture({}, request => requests.push(request), async (context, socket) => {
      let firstResolved = false;
      const first = context.sendEncoderRequest(['A'], 1000).then(result => { firstResolved = true; return result; });
      const second = context.sendEncoderRequest(['B'], 1000);
      await waitFor(() => requests.length === 2);
      expect(requests[0].requestId).not.toBe(requests[1].requestId);
      socket.send(JSON.stringify({ type: 'encoder_response', requestId: 999999, anglesDeg: [99] }));
      socket.send(JSON.stringify({ type: 'encoder_response', requestId: requests[1].requestId, session: requests[1].session, anglesDeg: [22] }));
      expect((await second).anglesDeg).toEqual([22]);
      expect(firstResolved).toBe(false);
      socket.send(JSON.stringify({ type: 'encoder_response', requestId: requests[0].requestId, session: requests[0].session, anglesDeg: [11] }));
      expect((await first).anglesDeg).toEqual([11]);
    });
  });
});

test('a reset and motion queued before the browser connects keep one matching session', async () => {
  const wsPort = await getFreePort();
  const context = createGcodeBridge({ server: 'http://127.0.0.1:9', wsPort, quiet: true });
  const reset = context.resetSimulation();
  context.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
  const client = createEncoderClient(`ws://127.0.0.1:${wsPort}`, [11]);
  const received = [];
  client.socket.on('message', (data) => received.push(JSON.parse(data.toString())));
  try {
    // The session's motion waits for the acknowledgement of the reset that starts it.
    await waitFor(() => received.length === 1);
    const [{ session }] = received;
    expect(session).toMatch(/:2$/);
    await new Promise((resolve) => setTimeout(resolve, 20));
    expect(received).toHaveLength(1);
    client.socket.send(JSON.stringify({ type: 'reset_ack', session }));
    await reset;
    await waitFor(() => received.length === 2);
    expect(received.map((payload) => [payload.type, payload.session])).toEqual([['reset', session], ['command', session]]);
    client.socket.send(JSON.stringify({ type: 'commands_rejected', reason: 'file_job_owns_playback', session, count: 1 }));
    await waitFor(() => context.motionGuard.fault !== null);
  } finally {
    await closeSocket(client.socket);
    context.close();
  }
});

test('rejected motion fails the collection until hp-sim acknowledges a reset, ignoring stale sessions', async () => {
  const wsPort = await getFreePort();
  const context = createGcodeBridge({ server: 'http://127.0.0.1:9', wsPort, quiet: true });
  const client = createEncoderClient(`ws://127.0.0.1:${wsPort}`, [11]);
  const motion = [];
  const resets = [];
  client.socket.on('message', (data) => {
    const payload = JSON.parse(data.toString());
    if (payload.type === 'command') motion.push(payload);
    if (payload.type === 'reset') resets.push(payload);
  });
  try {
    await waitForOpen(client.socket);
    await waitFor(() => context.getReadyWsClients().length === 1);
    context.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => motion.length === 1);
    const first = motion[0].session;
    expect(first).toMatch(/:1$/);

    // A notice from an earlier session cannot fail the current collection.
    client.socket.send(JSON.stringify({ type: 'commands_rejected', reason: 'file_job_owns_playback', session: first.replace(/1$/, '0'), count: 1 }));
    expect((await context.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([11]);

    client.socket.send(JSON.stringify({ type: 'commands_rejected', reason: 'file_job_owns_playback', session: first, count: 1 }));
    await waitFor(() => context.motionGuard.fault !== null);
    expect(() => context.sendEncoderRequest(['A'], 500)).toThrow('rejected motion (file_job_owns_playback)');
    await expect(context.sendGcodeLine('G1 X1')).rejects.toThrow('rejected motion');

    // Sending a reset does not recover the session; hp-sim refusing it keeps the failure.
    const refused = context.resetSimulation();
    await waitFor(() => resets.length === 1);
    expect(context.motionGuard.fault).not.toBeNull();
    client.socket.send(JSON.stringify({ type: 'reset_rejected', reason: 'finish_asap_active', session: resets[0].session }));
    await expect(refused).rejects.toThrow('refused the reset (finish_asap_active)');
    expect(() => context.sendEncoderRequest(['A'], 500)).toThrow('rejected motion');

    // Only the acknowledgement of a reset starts the next session.
    const accepted = context.resetSimulation();
    await waitFor(() => resets.length === 2);
    client.socket.send(JSON.stringify({ type: 'reset_ack', session: resets[1].session }));
    await accepted;
    context.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    await waitFor(() => motion.length === 2);
    expect(motion[1].session).toBe(resets[1].session);
    expect((await context.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([11]);
  } finally {
    await closeSocket(client.socket);
    context.close();
  }
});

test.each([
  ['lost', async () => { throw new Error('fetch failed'); }],
  ['truncated', async () => ({ ok: true, text: async () => { throw new Error('terminated'); } })],
  ['timed out in firmware', async () => ({ ok: true, text: async () => 'Error: Command timed out' })],
])('a reply that was %s stops firmware commands until reset acknowledgement', async (_, fail) => {
  const context = createGcodeBridge({ wsPort: 0, quiet: true });
  let calls = 0;
  context.bridge.fetchImpl = async () => {
    calls += 1;
    return calls === 1 ? fail() : { ok: true, text: async () => 'ok' };
  };
  try {
    await expect(context.sendGcodeLine('G1 X400')).rejects.toThrow(/RRF reply failed.*HPSIM_RESET/);
    await expect(context.sendGcodeLine('G1 X0')).rejects.toThrow(context.motionGuard.fault);
    expect(calls).toBe(1);
    // Holding real motors must not wait for a reset that only a simulator can acknowledge.
    expect((await context.sendUrgentGcodeLine('M569.4 P40.0 T0.0')).reply).toBe('ok');
    const { session } = context.motionGuard.prepare({ type: 'reset' });
    context.motionGuard.observe({ type: 'reset_ack', session });
    expect((await context.sendGcodeLine('M114')).reply).toBe('ok');
  } finally {
    context.close();
  }
});

test('a refused connection leaves the terminal free to start RRF and retry', async () => {
  const context = createGcodeBridge({ wsPort: 0, quiet: true });
  try {
    context.bridge.fetchImpl = async () => {
      throw new Error('fetch failed', { cause: { code: 'ECONNREFUSED' } });
    };
    await expect(context.sendGcodeLine('M115')).rejects.toThrow('fetch failed');
    context.bridge.fetchImpl = async () => ({ ok: true, text: async () => 'ready' });
    expect((await context.sendGcodeLine('M115')).reply).toBe('ready');
  } finally {
    context.close();
  }
});
