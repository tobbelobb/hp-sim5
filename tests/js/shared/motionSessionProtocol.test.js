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
    await waitFor(() => transport.motionGuard.fault !== null);
    const fourth = await open();
    expect(fourth).toBeDefined();
    expect(transport.motionGuard.fault?.message).toMatch('disconnected');
    expect(() => transport.sendEncoderRequest([], 500)).toThrow('disconnected');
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
    if (request.type === 'encoder_request') answering.send(JSON.stringify({ type: 'encoder_response', requestId: request.requestId, session: request.session, anglesDeg: [1] }));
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

// A raw simulator page: greets with `receiver`, records what it receives, and answers
// observations for the session it was sent.
async function rawPage(port, receiver, { ack = true } = {}) {
  const socket = new WebSocket(`ws://127.0.0.1:${port}`);
  const received = [];
  socket.on('message', (data) => {
    const payload = JSON.parse(data.toString());
    received.push(payload);
    if (payload.type === 'encoder_request') {
      socket.send(JSON.stringify({ type: 'encoder_response', requestId: payload.requestId, session: payload.session, anglesDeg: [1], receiver }));
    }
    if (payload.type === 'reset' && ack) socket.send(JSON.stringify({ type: 'reset_ack', session: payload.session, receiver }));
  });
  await new Promise((resolve) => socket.once('open', resolve));
  if (receiver) socket.send(JSON.stringify({ type: 'hello', receiver }));
  await new Promise((resolve) => setTimeout(resolve, 20));
  const close = () => new Promise((resolve) => { socket.once('close', resolve); socket.close(); });
  return { socket, received, close, motion: () => received.filter((payload) => payload.type === 'command') };
}

test('a session whose page disconnects fails, even when that page reconnects', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const a = await rawPage(port, 'A');
  transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
  const b = await rawPage(port, 'B');
  try {
    await waitFor(() => a.motion().length === 1);
    // Nothing proves that motion sent before the disconnect arrived.
    await a.close();
    await waitFor(() => transport.motionGuard.fault !== null);
    expect(transport.motionGuard.fault.message).toMatch('disconnected');
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 42 } });
    const again = await rawPage(port, 'A');
    await new Promise((resolve) => setTimeout(resolve, 20));
    expect(again.motion()).toEqual([]);
    expect(b.motion()).toEqual([]);
    expect(() => transport.sendEncoderRequest(['A'], 500)).toThrow('disconnected');

    // A reset starts the next session on the reconnected page.
    await sendHpSimReset(transport, { quiet: true });
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    await waitFor(() => again.motion().length === 1);
    expect(again.motion()[0].command).toEqual({ type: 'Move', A: 2 });
    await again.close();
  } finally {
    await b.close();
    transport.close();
  }
});

test('the simulator fails a session whose bridge connection dropped', async () => {
  const { transport, open, teardown } = await setup();
  try {
    const page = await open();
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => page.pushed.length === 2);
    const { session } = transport.motionGuard;
    page.controller.handlePayload({ type: 'command', command: { type: 'Move', A: 2 }, session });
    expect(page.pushed).toHaveLength(3);
    // After the connection drops, a bridge that kept the session (as a stale one would) moves nothing.
    await page.close();
    page.controller.handlePayload({ type: 'command', command: { type: 'Move', A: 3 }, session });
    expect(page.pushed).toHaveLength(3);
  } finally {
    await teardown();
  }
});

test('a second bridge cannot take over a world another bridge runs without a reset', async () => {
  const port = await freePort();
  const first = createSimulatorTransport({ wsPort: port, quiet: true });
  const secondPort = await freePort();
  const second = createSimulatorTransport({ wsPort: secondPort, quiet: true });
  const page = createPage(port);
  try {
    await waitFor(() => first.getReadyWsClients().length === 1);
    first.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => page.pushed.length === 2);

    // Bridge B reaches the same page (its controller) with its own first session.
    const payloadFromB = { type: 'command', command: { type: 'Move', A: 9 }, session: second.motionGuard.session };
    page.controller.handlePayload(payloadFromB);
    expect(page.pushed).toHaveLength(2);
    // Bridge A's session continues.
    first.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    await waitFor(() => page.pushed.length === 3);
    expect(first.motionGuard.fault).toBeNull();
  } finally {
    page.closed = true;
    page.sockets.at(-1).close();
    first.close();
    second.close();
  }
});

test('firmware waits for an outstanding reset, and does not run when it fails', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const page = await rawPage(port, 'A', { ack: false });
  try {
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => page.motion().length === 1);
    const reset = transport.resetSimulation({ timeoutMs: 1000 });
    let ran = false;
    const gcode = transport.motionGuard.ready().then(() => { ran = true; });
    await waitFor(() => page.received.some((payload) => payload.type === 'reset'));
    await new Promise((resolve) => setTimeout(resolve, 20));
    expect(ran).toBe(false);
    const { session } = page.received.find((payload) => payload.type === 'reset');
    page.socket.send(JSON.stringify({ type: 'reset_ack', session, receiver: 'A' }));
    await reset;
    await gcode;
    expect(ran).toBe(true);

    // A refused reset fails the firmware waiting on it.
    const refused = transport.resetSimulation({ timeoutMs: 1000 });
    const blocked = transport.motionGuard.ready();
    await waitFor(() => page.received.filter((payload) => payload.type === 'reset').length === 2);
    const next = page.received.filter((payload) => payload.type === 'reset').at(-1).session;
    page.socket.send(JSON.stringify({ type: 'reset_rejected', reason: 'finish_asap_active', session: next }));
    await expect(refused).rejects.toThrow('refused the reset');
    await expect(blocked).rejects.toThrow('refused the reset');
    await expect(transport.motionGuard.ready()).rejects.toThrow('refused the reset');
  } finally {
    await page.close();
    transport.close();
  }
});

test('a reset reaches one page, and an observation from before it cannot answer after it', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const silent = new WebSocket(`ws://127.0.0.1:${port}`);
  await new Promise((resolve) => silent.once('open', resolve));
  const pages = [await rawPage(port, 'A'), await rawPage(port, 'B')];
  try {
    await waitFor(() => transport.getReadyWsClients().length === 3);
    const stale = transport.sendEncoderRequest(['A'], 500).catch((error) => error);
    await transport.resetSimulation({ timeoutMs: 500 });
    expect((await stale).message).toMatch('superseded by an hp-sim reset');
    expect(pages.map((page) => page.received.filter((payload) => payload.type === 'reset').length).sort()).toEqual([0, 1]);
    // The page that acknowledged the reset runs the new session.
    const [owner] = pages.filter((page) => page.received.some((payload) => payload.type === 'reset'));
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => owner.motion().length === 1);
    expect(pages.reduce((sum, page) => sum + page.motion().length, 0)).toBe(1);
  } finally {
    silent.close();
    await Promise.all(pages.map((page) => page.close()));
    transport.close();
  }
});

test('an unacknowledged reset fails the session and is withdrawn', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  try {
    await expect(transport.resetSimulation({ timeoutMs: 30 })).rejects.toThrow('did not acknowledge the reset');
    expect(transport.motionGuard.fault).not.toBeNull();
    const page = await rawPage(port, 'A');
    expect(page.received.filter((payload) => payload.type === 'reset')).toEqual([]);
    await page.close();
  } finally {
    transport.close();
  }
});

test('firmware output of a command sent before a reset is not delivered into the next session', async () => {
  const { transport, open, teardown } = await setup();
  try {
    const page = await open();
    const before = transport.motionGuard.session;
    await sendHpSimReset(transport, { quiet: true });
    transport.broadcast({ type: 'command', command: { type: 'SetTorqueMode', axis: 'A', torqueNm: 1 }, session: before });
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => page.pushed.some((command) => command.type === 'Move'));
    expect(page.pushed.some((command) => command.type === 'SetTorqueMode')).toBe(false);
    expect(transport.motionGuard.fault).toBeNull();
  } finally {
    await teardown();
  }
});

test('a session set up on one page stays there when another page connects before its first move', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const a = await rawPage(port, 'A');
  try {
    transport.broadcast({ type: 'simulation_settings', physicsSubsteps: 2 });
    await transport.sendEncoderRequest([], 500);
    const b = await rawPage(port, 'B');
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => a.motion().length === 1);
    expect(b.received.filter((payload) => payload.type !== 'hello')).toEqual([]);
    await b.close();
  } finally {
    await a.close();
    transport.close();
  }
});

test('a reset after a queue overflow delivers none of the truncated session', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  for (let i = 0; i < 5002; i += 1) transport.broadcast({ type: 'command', command: { type: 'Move', A: i } });
  const reset = transport.resetSimulation({ timeoutMs: 1000 });
  const page = await rawPage(port, 'A');
  try {
    await reset;
    transport.broadcast({ type: 'command', command: { type: 'Move', A: -1 } });
    await waitFor(() => page.motion().length === 1);
    expect(page.received[0].type).toBe('reset');
    expect(page.motion().map((payload) => payload.command.A)).toEqual([-1]);
    expect(transport.motionGuard.fault).toBeNull();
  } finally {
    await page.close();
    transport.close();
  }
});

test('nothing of a proposed session runs before its reset is acknowledged, and only by the page reset', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const other = await rawPage(port, 'A');
  const owner = await rawPage(port, 'B', { ack: false });
  try {
    // The session runs on B, the newest page, which also gets the reset.
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => owner.motion().length === 1);
    let acknowledged = false;
    const reset = transport.resetSimulation({ timeoutMs: 1000 }).then(() => { acknowledged = true; });
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    expect(() => transport.sendEncoderRequest([], 100)).toThrow('reset in progress');
    await waitFor(() => owner.received.some((payload) => payload.type === 'reset'));
    const { session } = owner.received.find((payload) => payload.type === 'reset');
    // An acknowledgement from a page that was not reset does not count.
    other.socket.send(JSON.stringify({ type: 'reset_ack', session, receiver: 'A' }));
    await new Promise((resolve) => setTimeout(resolve, 30));
    expect(acknowledged).toBe(false);
    expect(owner.motion()).toHaveLength(1);
    owner.socket.send(JSON.stringify({ type: 'reset_ack', session, receiver: 'B' }));
    await reset;
    await waitFor(() => owner.motion().length === 2);
    expect(other.motion()).toEqual([]);

    // An acknowledgement with no reset pending clears nothing.
    transport.motionGuard.fail('test');
    owner.socket.send(JSON.stringify({ type: 'reset_ack', receiver: 'B' }));
    await new Promise((resolve) => setTimeout(resolve, 20));
    expect(transport.motionGuard.fault).not.toBeNull();
  } finally {
    await other.close();
    await owner.close();
    transport.close();
  }
});

test('a bridge without a simulator link cannot report a reset', async () => {
  await expect(createSimulatorTransport({ wsPort: 0 }).resetSimulation()).rejects.toThrow('No hp-sim WebSocket link');
});

test('a page that answers before greeting keeps the session when another page greets first', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const a = new WebSocket(`ws://127.0.0.1:${port}`);
  const motion = [];
  a.on('message', (data) => {
    const payload = JSON.parse(data.toString());
    if (payload.type === 'encoder_request') a.send(JSON.stringify({ type: 'encoder_response', requestId: payload.requestId, session: payload.session, anglesDeg: [] }));
    if (payload.type === 'command') motion.push(payload);
  });
  await new Promise((resolve) => a.once('open', resolve));
  await waitFor(() => transport.getReadyWsClients().length === 1);
  try {
    await transport.sendEncoderRequest([], 500);
    const b = await rawPage(port, 'B');
    a.send(JSON.stringify({ type: 'hello', receiver: 'A' }));
    await new Promise((resolve) => setTimeout(resolve, 20));
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await waitFor(() => motion.length === 1);
    expect(motion[0].receiver).toBe('A');
    expect(b.motion()).toEqual([]);
    await b.close();
  } finally {
    a.close();
    transport.close();
  }
});

test('payloads held for a reset go to the page that acknowledged it, even from a failed session', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const a = await rawPage(port, 'A');
  transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
  await waitFor(() => a.motion().length === 1);
  transport.motionGuard.fail('earlier_failure');
  await a.close();
  const reset = transport.resetSimulation({ timeoutMs: 1000 });
  transport.broadcast({ type: 'simulation_settings', physicsSubsteps: 2 });
  transport.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
  const b = await rawPage(port, 'B');
  try {
    await reset;
    await waitFor(() => b.motion().length === 1);
    const settings = b.received.find((payload) => payload.type === 'simulation_settings');
    expect(settings.receiver).toBe('B');
    expect(b.motion()[0].receiver).toBe('B');
  } finally {
    await b.close();
    transport.close();
  }
});

test('a session on a page that never identified itself fails when that page disconnects', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const a = new WebSocket(`ws://127.0.0.1:${port}`);
  const answers = [];
  a.on('message', (data) => {
    const payload = JSON.parse(data.toString());
    if (payload.type === 'encoder_request') answers.push(payload);
  });
  await new Promise((resolve) => a.once('open', resolve));
  await waitFor(() => transport.getReadyWsClients().length === 1);
  try {
    // A late first answer: meanwhile another page greets and motion is sent.
    const read = transport.sendEncoderRequest([], 500);
    await waitFor(() => answers.length === 1);
    const b = await rawPage(port, 'B');
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    a.send(JSON.stringify({ type: 'encoder_response', requestId: answers[0].requestId, session: answers[0].session, anglesDeg: [] }));
    await read;
    expect(b.motion()).toEqual([]);
    await new Promise((resolve) => { a.once('close', resolve); a.close(); });
    await waitFor(() => transport.motionGuard.fault !== null);
    expect(transport.motionGuard.fault.message).toMatch('disconnected');
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 2 } });
    await new Promise((resolve) => setTimeout(resolve, 20));
    expect(b.motion()).toEqual([]);
    await b.close();
  } finally {
    transport.close();
  }
});

test('motion queued for a session a failed reset ended never runs on a page that connects later', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  try {
    transport.broadcast({ type: 'command', command: { type: 'Move', A: 1 } });
    await expect(transport.resetSimulation({ timeoutMs: 20 })).rejects.toThrow('did not acknowledge the reset');
    const page = await rawPage(port, 'A');
    await new Promise((resolve) => setTimeout(resolve, 20));
    expect(page.received.filter((payload) => payload.type === 'command' || payload.type === 'reset')).toEqual([]);
    await page.close();
  } finally {
    transport.close();
  }
});

test('an identified page that disconnects before answering its first observation frees the session for another page', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const silent = new WebSocket(`ws://127.0.0.1:${port}`);
  const requests = [];
  silent.on('message', (data) => requests.push(JSON.parse(data.toString())));
  await new Promise((resolve) => silent.once('open', resolve));
  await waitFor(() => transport.getReadyWsClients().length === 1);
  try {
    // The page gets the first observation, greets only then, and leaves without answering.
    const read = transport.sendEncoderRequest(['A'], 300).catch((error) => error);
    await waitFor(() => requests.length === 1);
    silent.send(JSON.stringify({ type: 'hello', receiver: 'A' }));
    await waitFor(() => transport.motionGuard.receiver === 'A');
    await new Promise((resolve) => { silent.once('close', resolve); silent.close(); });
    expect(await read).toBeInstanceOf(Error);
    const healthy = await rawPage(port, 'B');
    expect((await transport.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([1]);
    expect(transport.motionGuard.fault).toBeNull();
    await healthy.close();
  } finally {
    transport.close();
  }
});

test('a greeted page that never answers its first observation does not hold the session', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const connect = async () => {
    const socket = new WebSocket(`ws://127.0.0.1:${port}`);
    await new Promise((resolve) => socket.once('open', resolve));
    socket.send(JSON.stringify({ type: 'hello', receiver: 'A' }));
    await waitFor(() => transport.motionGuard.receiver === 'A');
    return socket;
  };
  try {
    // It times out: the next observation goes to a healthy page.
    const silent = await connect();
    await expect(transport.sendEncoderRequest(['A'], 100)).rejects.toThrow('did not answer');
    const healthy = await rawPage(port, 'B');
    expect((await transport.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([1]);
    await healthy.close();
    await new Promise((resolve) => { silent.once('close', resolve); silent.close(); });
  } finally {
    transport.close();
  }
});

test('a greeted page that leaves before answering its first observation does not fail the session', async () => {
  const port = await freePort();
  const transport = createSimulatorTransport({ wsPort: port, quiet: true });
  const silent = new WebSocket(`ws://127.0.0.1:${port}`);
  await new Promise((resolve) => silent.once('open', resolve));
  silent.send(JSON.stringify({ type: 'hello', receiver: 'A' }));
  await waitFor(() => transport.motionGuard.receiver === 'A');
  try {
    const read = transport.sendEncoderRequest(['A'], 300).catch((error) => error);
    await new Promise((resolve) => { silent.once('close', resolve); silent.close(); });
    expect(await read).toBeInstanceOf(Error);
    expect(transport.motionGuard.fault).toBeNull();
    const healthy = await rawPage(port, 'B');
    expect((await transport.sendEncoderRequest(['A'], 500)).anglesDeg).toEqual([1]);
    await healthy.close();
  } finally {
    transport.close();
  }
});
