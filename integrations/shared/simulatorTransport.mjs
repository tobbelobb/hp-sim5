// The WebSocket link from a firmware bridge to hp-sim pages, shared by the RRF and
// Klipper bridges. It owns delivery: queueing until a page connects, session tagging
// (motionDeliveryGuard), routing observations to the page the session runs in, and
// acknowledged resets. A change here applies to both firmware bridges.
import { WebSocketServer } from 'ws';
import { createMotionDeliveryGuard, isMotionPayload } from './motionDeliveryGuard.js';

const MAX_PENDING_WS_PAYLOADS = 5000;
const DEFAULT_ENCODER_TIMEOUT_MS = 2000;

export function createSimulatorTransport({ wsPort, quiet = false, onClientChange = null, onBroadcast = null } = {}) {
  const wss = wsPort ? new WebSocketServer({ port: wsPort }) : null;
  const motionGuard = createMotionDeliveryGuard();
  const pendingWsPayloads = [];
  // Motion dropped from a full pending queue: the session runs only a suffix of
  // what was sent, so it fails once a page connects to run it.
  let droppedPendingMotion = false;
  let waitingForClientNoticePrinted = false;
  const pendingEncoderRequests = new Map();
  let encoderRequestSeq = 1;
  let clientSeq = 1;
  const clientInfo = new WeakMap();

  const getReadyWsClients = () => (wss
    ? Array.from(wss.clients).filter((client) => client.readyState === 1)
    : []);

  const hasReadyWsClients = () => getReadyWsClients().length > 0;

  // Observations come from the page the session runs in. A session not bound to a page
  // yet asks the newest page that has not timed out, then any page.
  const getEncoderClient = () => {
    const ready = getReadyWsClients().sort((a, b) => clientInfo.get(b).seq - clientInfo.get(a).seq);
    const bound = motionGuard.receiver;
    if (bound != null) {
      return ready.find((client) => clientInfo.get(client).receiver === bound) ?? null;
    }
    return ready.find((client) => !clientInfo.get(client).timedOut) ?? ready[0] ?? null;
  };

  const enqueuePendingPayload = (payload) => {
    pendingWsPayloads.push(payload);
    const overflow = pendingWsPayloads.length - MAX_PENDING_WS_PAYLOADS;
    if (overflow > 0) {
      droppedPendingMotion ||= pendingWsPayloads.slice(0, overflow).some((dropped) => dropped.session === motionGuard.session && isMotionPayload(dropped));
      pendingWsPayloads.splice(0, overflow);
    }
    if (!waitingForClientNoticePrinted && !quiet) {
      console.log('Waiting for hp-sim WebSocket client to connect before streaming...');
      waitingForClientNoticePrinted = true;
    }
  };

  const broadcast = (rawPayload) => {
    const payload = motionGuard.prepare(rawPayload);
    if (!payload) {
      return;
    }
    onBroadcast?.(payload);
    if (!wss) {
      return;
    }
    const readyClients = getReadyWsClients();
    if (readyClients.length === 0) {
      enqueuePendingPayload(payload);
      return;
    }
    const data = JSON.stringify(payload);
    readyClients.forEach((client) => {
      client.send(data);
    });
  };

  const flushPendingPayloads = () => {
    if (!hasReadyWsClients()) {
      return;
    }
    if (droppedPendingMotion) {
      droppedPendingMotion = false;
      motionGuard.observe({ type: 'commands_rejected', reason: 'bridge_queue_overflow', session: motionGuard.session });
    }
    if (pendingWsPayloads.length === 0) {
      return;
    }
    const batch = pendingWsPayloads.splice(0, pendingWsPayloads.length);
    if (!quiet) {
      console.log(`Streaming ${batch.length} queued message${batch.length === 1 ? '' : 's'} to hp-sim client.`);
    }
    batch.forEach((payload) => broadcast(payload));
    waitingForClientNoticePrinted = false;
  };

  const handleIncomingWsMessage = (client, data) => {
    let payload = null;
    try {
      payload = JSON.parse(data.toString());
    } catch (_err) {
      return;
    }
    const info = clientInfo.get(client);
    info.timedOut = false;
    if (payload?.type === 'hello') {
      info.receiver = payload.receiver;
      const connected = new Set(getReadyWsClients().map((ready) => clientInfo.get(ready).receiver));
      motionGuard.hello(payload.receiver, connected);
      return;
    }
    if (motionGuard.observe(payload)) {
      return;
    }
    if (payload?.type === 'encoder_response' && payload.requestId != null) {
      const pending = pendingEncoderRequests.get(payload.requestId);
      if (pending) {
        if (motionGuard.fault) pending.reject(motionGuard.fault);
        else pending.resolve(payload);
      }
    }
  };

  // Rejects with the session's delivery fault, so no caller can read an observation
  // of motion that did not run as sent.
  const sendEncoderRequest = (axes, timeoutMs = DEFAULT_ENCODER_TIMEOUT_MS) => {
    motionGuard.check();
    const encoderClient = getEncoderClient();
    if (!encoderClient) {
      throw new Error('Browser simulator is disconnected; no WebSocket client available for encoder/clock request');
    }
    const requestId = encoderRequestSeq++;
    const data = JSON.stringify(motionGuard.prepare({ type: 'encoder_request', requestId, axes }));
    return new Promise((resolve, reject) => {
      const settle = (fn) => (value) => {
        clearTimeout(timeout);
        pendingEncoderRequests.delete(requestId);
        fn(value);
      };
      const timeout = setTimeout(() => {
        clientInfo.get(encoderClient).timedOut = true;
        settle(reject)(new Error(`Browser simulator did not answer ${axes.length ? `encoder request (${axes.join(', ')})` : 'simulation-clock request'} within ${timeoutMs} ms; the browser may be busy or suspended`));
      }, Math.max(1, timeoutMs));
      pendingEncoderRequests.set(requestId, { resolve: settle(resolve), reject: settle(reject) });
      try {
        encoderClient.send(data);
      } catch (err) {
        clientInfo.get(encoderClient).timedOut = true;
        settle(reject)(new Error(`Could not send browser encoder/clock request: ${err.message}`));
      }
    });
  };

  // Resolves once hp-sim has reset and started the new session; rejects when hp-sim
  // refuses the reset (the session's fault then stays).
  const resetSimulation = async ({ timeoutMs } = {}) => {
    if (!wss) {
      return;
    }
    broadcast({ type: 'reset' });
    await motionGuard.awaitReset({ timeoutMs });
  };

  if (wss) {
    wss.on('connection', (socket) => {
      clientInfo.set(socket, { seq: clientSeq++, receiver: null, timedOut: false });
      socket.on('message', (data) => handleIncomingWsMessage(socket, data));
      socket.on('close', () => {
        onClientChange?.(hasReadyWsClients());
      });
      flushPendingPayloads();
      onClientChange?.(true);
    });
  }

  const waitForHpSimConnection = (timeoutMs = 0) => {
    if (!wss || hasReadyWsClients()) {
      return Promise.resolve();
    }
    if (!quiet) {
      const hint = `?gcode_ws=ws://localhost:${wsPort}`;
      console.log(`Waiting for hp-sim WebSocket client on ws://localhost:${wsPort} ...`);
      console.log(`  Collection is blocked until the simulator page connects. Open it with ${hint}`);
      console.log(`  (for example http://localhost:5173/hp-sim5/hp-sim-3d/${hint}) and keep the page open.`);
      console.log('  Press Ctrl-C to abort.');
    }
    return new Promise((resolve) => {
      let timer = null;
      const onConnection = () => {
        clearTimeout(timer);
        wss.off('connection', onConnection);
        resolve();
      };
      wss.on('connection', onConnection);
      if (timeoutMs > 0) {
        timer = setTimeout(onConnection, timeoutMs);
      }
    });
  };

  const close = () => {
    wss?.close();
    for (const pending of pendingEncoderRequests.values()) {
      pending.reject(new Error('encoder request bridge closed'));
    }
    pendingEncoderRequests.clear();
    pendingWsPayloads.splice(0, pendingWsPayloads.length);
  };

  return {
    wss,
    motionGuard,
    hasReadyWsClients,
    getReadyWsClients,
    broadcast,
    flushPendingPayloads,
    sendEncoderRequest,
    resetSimulation,
    waitForHpSimConnection,
    close,
  };
}
