// The motion-session protocol end to end: the production bridge transport talking to
// the production simulator controller over a real WebSocket.
import net from 'node:net';
import { WebSocket } from 'ws';
import { createSimulatorTransport } from '../../../integrations/shared/simulatorTransport.mjs';
import { createExternalCommandController } from '../../../hp-sim-3d/app/externalCommandSocket.js';
import { RemoteSpoolSystem } from '../../../hp-sim-3d/app/remoteSpoolSystem.js';
import { World } from '../../../src/js/cable_joints_3d/ecs.js';
import { sendHpSimReset } from '../../../autocal/control/primitives/encoder_utils.mjs';

const quiet = { info() {}, log() {}, warn() {} };

// Closed pages schedule a reconnect; it must not keep the test process alive.
const realSetTimeout = globalThis.setTimeout;
beforeAll(() => {
  globalThis.setTimeout = (...args) => realSetTimeout(...args).unref();
});
afterAll(() => {
  globalThis.setTimeout = realSetTimeout;
});

async function freePort() {
  const server = net.createServer();
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  const { port } = server.address();
  await new Promise((resolve) => server.close(resolve));
  return port;
}

async function waitFor(predicate, timeoutMs = 2000) {
  const start = Date.now();
  while (!predicate()) {
    if (Date.now() - start > timeoutMs) throw new Error('Timed out');
    await new Promise((resolve) => setTimeout(resolve, 5));
  }
}

// A simulator page: its controller over a fake world whose reset Finish ASAP can refuse.
function createPage(port) {
  const world = new World();
  const remote = new RemoteSpoolSystem();
  const page = { world, remote, asap: false, pushed: [], sockets: [] };
  class PageSocket extends WebSocket {
    constructor(url) {
      // A closed page stays closed instead of reconnecting.
      if (page.closed) return { addEventListener() {} };
      super(url);
      page.sockets.push(this);
    }
  }
  page.controller = createExternalCommandController({
    world, url: `ws://127.0.0.1:${port}`, WebSocketCtor: PageSocket, logger: quiet, runtime: { resume() {} },
    commands: {
      getRemoteSystem: () => remote,
      pushExternalCommands(batch) {
        page.pushed.push(...batch);
        return 'accepted';
      },
      handleUserReset() {
        if (page.asap) return false;
        remote.clearPlaybackState();
        return true;
      },
    },
  });
  page.controller.connect();
  page.close = async () => {
    page.closed = true;
    const socket = page.sockets.at(-1);
    await new Promise((resolve) => {
      socket.addEventListener('close', resolve);
      socket.close();
    });
  };
  return page;
}

async function setup() {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const pages = [];
  const open = async () => {
    const page = createPage(port);
    pages.push(page);
    await waitFor(() => transport.getReadyWsClients().length === pages.length - pages.filter((p) => p.closed).length);
    await new Promise((resolve) => setTimeout(resolve, 20));
    return page;
  };
  const teardown = async () => {
    for (const page of pages) if (!page.closed) await page.close();
    transport.close();
  };
  return { transport, open, teardown };
}

test('a reset clears a delivery failure only once hp-sim acknowledges it', async () => {
  const { transport, open, teardown } = await setup();
  try {
    const page = await open();
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => page.pushed.length === 2);
    expect(page.pushed[0]).toEqual({ type: 'Rebase reference' });

    // A world change the bridge did not request fails its session.
    page.remote.clearPlaybackState();
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    await waitFor(() => transport.motionGuard.fault !== null);
    expect(page.pushed).toHaveLength(2);
    expect(() => transport.sendEncoderRequest([], 500)).toThrow('invalidated the motion session (world_or_ownership_changed)');

    // A refused reset keeps the failure.
    page.asap = true;
    await expect(sendHpSimReset(transport, { quiet: true })).rejects.toThrow('refused the reset (finish_asap_active)');
    expect(() => transport.sendEncoderRequest([], 500)).toThrow('invalidated the motion session');

    page.asap = false;
    await sendHpSimReset(transport, { quiet: true });
    expect(transport.motionGuard.fault).toBeNull();
    expect((await transport.sendEncoderRequest([], 500)).sessionError).toBeUndefined();
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 3 } });
    // The reset gave the new session a new origin.
    await waitFor(() => page.pushed.length === 4);
    expect(page.pushed.slice(2)).toEqual([{ type: 'Rebase reference' }, { type: 'Move', A: 3 }]);
  } finally {
    await teardown();
  }
});

test('an observation after an unrequested world change is rejected, even after no-op settings', async () => {
  const { transport, open, teardown } = await setup();
  try {
    const page = await open();
    expect((await transport.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([null]);
    page.remote.resetAxisMapping();
    // Settings carry the session, so they cannot excuse the change either.
    transport.broadcast({ type: 'simulation_settings' });
    await expect(transport.sendEncoderRequest([], 500)).rejects.toThrow('world_or_ownership_changed');
  } finally {
    await teardown();
  }
});

test('a session fails when the page running it is replaced, but may move to a new page before it relies on one', async () => {
  const { transport, open, teardown } = await setup();
  try {
    const first = await open();
    await first.close();
    // Nothing relied on the first page yet.
    const second = await open();
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => second.pushed.length === 2);
    expect(transport.motionGuard.fault).toBeNull();

    // A second page connecting does not take over the session or its motion.
    const third = await open();
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    await waitFor(() => second.pushed.length === 3);
    expect(third.pushed).toEqual([]);
    expect(transport.motionGuard.fault).toBeNull();

    // The session's page goes away: the remaining page holds a different world.
    await second.close();
    const fourth = await open();
    expect(fourth).toBeDefined();
    expect(transport.motionGuard.fault?.message).toMatch('was replaced');
    expect(() => transport.sendEncoderRequest([], 500)).toThrow('was replaced');
  } finally {
    await teardown();
  }
});

test('observations move to a healthy page after an unbound preferred page times out', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const answering = new WebSocket(`ws://127.0.0.1:${port}`);
  answering.on('message', (data) => {
    const request = JSON.parse(data.toString());
    if (request.type === 'encoder_request') answering.send(JSON.stringify({ type: 'encoder_response', requestId: request.requestId, anglesDeg: [1] }));
  });
  await new Promise((resolve) => answering.once('open', resolve));
  await waitFor(() => transport.getReadyWsClients().length === 1);
  const silent = new WebSocket(`ws://127.0.0.1:${port}`);
  await new Promise((resolve) => silent.once('open', resolve));
  await waitFor(() => transport.getReadyWsClients().length === 2);
  try {
    await expect(transport.sendEncoderRequest(['A'], 50)).rejects.toThrow('within 50 ms');
    expect((await transport.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([1]);
  } finally {
    answering.close();
    silent.close();
    transport.close();
  }
});

test('motion dropped from a full bridge queue fails the session when a page connects', async () => {
  const { transport, open, teardown } = await setup();
  try {
    for (let i = 0; i < 5001; i += 1) transport.broadcast({ type: 'command', command: { type: 'Move', A: i } });
    await open();
    expect(transport.motionGuard.fault?.message).toMatch('bridge_queue_overflow');
  } finally {
    await teardown();
  }
});
