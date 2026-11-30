// The WebSocket link from a firmware bridge to hp-sim pages, shared by the RRF and
// Klipper bridges. It owns delivery: session tagging (motionDeliveryGuard), sending
// each payload only to the page its session runs in, queueing until that page is
// connected, matching observations to their request and session, and acknowledged
// resets. A change here applies to both firmware bridges.
import { WebSocketServer } from 'ws';
import { createMotionDeliveryGuard, isMotionPayload, isSessionPayload } from './motionDeliveryGuard.js';

const MAX_PENDING_WS_PAYLOADS = 5000;
const DEFAULT_ENCODER_TIMEOUT_MS = 2000;

export function createSimulatorTransport({
  wsPort, quiet = false, onClientChange = null, onBroadcast = null, onReset = null,
} = {}) {
  const wss = wsPort ? new WebSocketServer({ port: wsPort }) : null;
  const motionGuard = createMotionDeliveryGuard();
  const pendingWsPayloads = [];
  // Sessions that lost motion from a full pending queue: each would run only part of
  // what was sent, so it fails and none of its queued motion is sent.
  const truncatedSessions = new Set();
  // The page a pending reset went to; only its acknowledgement counts.
  let resetPage = null;
  // The page a session relies on before that page has greeted (or one that never does).
  let sessionPage = null;
  let waitingForClientNoticePrinted = false;
  const pendingEncoderRequests = new Map();
  let encoderRequestSeq = 1;
  let clientSeq = 1;
  const clientInfo = new WeakMap();

  // Newest first.
  const getReadyWsClients = () => (wss
    ? Array.from(wss.clients).filter((client) => client.readyState === 1)
      .sort((a, b) => clientInfo.get(b).seq - clientInfo.get(a).seq)
    : []);

  const hasReadyWsClients = () => getReadyWsClients().length > 0;

  // The pages a payload goes to. A session payload goes to one page: the session's
  // page once bound (none while it is disconnected), otherwise the newest page that
  // greeted and has not timed out. Replies, pacing and display go to every page.
  const targetsFor = (payload) => {
    const ready = getReadyWsClients();
    if (!isSessionPayload(payload)) return ready;
    const bound = motionGuard.receiver;
    const sessionPages = bound != null
      ? ready.filter((client) => clientInfo.get(client).receiver === bound)
      : ready.filter((client) => client === sessionPage);
    if (payload.type === 'reset') return (sessionPages.length ? sessionPages : ready).slice(0, 1);
    if (bound != null || sessionPages.length) return sessionPages.slice(0, 1);
    const rank = (client) => (clientInfo.get(client).receiver != null ? 0 : 1) + (clientInfo.get(client).timedOut ? 2 : 0);
    return [...ready].sort((a, b) => rank(a) - rank(b)).slice(0, 1);
  };

  // True once the session relies on its page: motion or settings sent, an observation
  // answered, or a reset acknowledged. Until then (a greeting or an unanswered
  // observation at most) a timeout or disconnect releases the page so another can serve.
  let firm = false;

  // The session relies on this page from now on; an observation only tentatively.
  const bindTo = (client, { tentative = false } = {}) => {
    const { receiver } = clientInfo.get(client);
    if (receiver != null) motionGuard.bind(receiver);
    else if (motionGuard.receiver == null) sessionPage = client;
    if (!tentative) firm = true;
  };

  const release = () => {
    sessionPage = null;
    motionGuard.unbind();
  };

  const ownsSession = (client) => {
    const { receiver } = clientInfo.get(client);
    return motionGuard.receiver != null ? receiver === motionGuard.receiver : (sessionPage == null || sessionPage === client);
  };

  // Sends a payload to a page, tagged with that page when the session runs there. The
  // first session payload a page receives binds the session to it; an observation
  // binds only once the page answers, so a page that never does can be replaced.
  const sendTo = (client, payload) => {
    const { receiver } = clientInfo.get(client);
    if (isSessionPayload(payload) && payload.type !== 'reset') {
      bindTo(client, { tentative: payload.type === 'encoder_request' });
    }
    const tagged = receiver != null && receiver === motionGuard.receiver && payload.type !== 'reset'
      ? { ...payload, receiver } : payload;
    client.send(JSON.stringify(tagged));
  };

  // Motion of an earlier session never runs: a reset (applied or not) ended it. A reset
  // in flight does not yet clear the fault, but the session it proposes is not the faulted one.
  const isDeadMotion = (payload) => isMotionPayload(payload)
    && (truncatedSessions.has(payload.session) || payload.session !== motionGuard.session
      || (motionGuard.fault && !motionGuard.resetPending));
  // Until hp-sim acknowledges a reset, nothing of the session it proposes is sent.
  const heldForReset = (payload) => motionGuard.resetPending && payload.type !== 'reset'
    && payload.session === motionGuard.session;

  const enqueuePendingPayload = (payload) => {
    pendingWsPayloads.push(payload);
    const overflow = pendingWsPayloads.length - MAX_PENDING_WS_PAYLOADS;
    if (overflow > 0) {
      for (const dropped of pendingWsPayloads.splice(0, overflow)) {
        if (isMotionPayload(dropped)) truncatedSessions.add(dropped.session);
      }
    }
    if (!waitingForClientNoticePrinted && !quiet) {
      console.log('Waiting for hp-sim WebSocket client to connect before streaming...');
      waitingForClientNoticePrinted = true;
    }
  };

  const deliver = (payload) => {
    const targets = heldForReset(payload) ? [] : targetsFor(payload);
    if (targets.length === 0) {
      enqueuePendingPayload(payload);
      return;
    }
    if (payload.type === 'reset') resetPage = targets[0];
    targets.forEach((client) => sendTo(client, payload));
  };

  // Motion of a failed session is not sent: it could only run as a suffix.
  const broadcast = (rawPayload) => {
    const payload = motionGuard.prepare(rawPayload);
    if (!payload) {
      return;
    }
    // The proposed session relies on no page until its reset is acknowledged.
    if (payload.type === 'reset') firm = false;
    onBroadcast?.(payload);
    if (!wss || isDeadMotion(payload)) {
      return;
    }
    deliver(payload);
  };

  const flushPendingPayloads = () => {
    if (pendingWsPayloads.length === 0 || !hasReadyWsClients()) {
      return;
    }
    if (truncatedSessions.has(motionGuard.session)) {
      motionGuard.fail('bridge_queue_overflow');
    }
    const batch = pendingWsPayloads.splice(0, pendingWsPayloads.length).filter((payload) => !isDeadMotion(payload));
    if (!quiet) {
      console.log(`Streaming ${batch.length} queued message${batch.length === 1 ? '' : 's'} to hp-sim client.`);
    }
    batch.forEach(deliver);
    waitingForClientNoticePrinted = false;
  };

  const rejectPendingRequests = (error) => {
    for (const pending of pendingEncoderRequests.values()) {
      pending.reject(error);
    }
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
      motionGuard.hello(payload.receiver);
      if (client === sessionPage) motionGuard.bind(payload.receiver);
      flushPendingPayloads();
      return;
    }
    // A reset's outcome counts only from the page it went to.
    if ((payload?.type === 'reset_ack' || payload?.type === 'reset_rejected') && client !== resetPage) {
      return;
    }
    if (motionGuard.observe(payload)) {
      if (payload.type === 'reset_ack') {
        // A page that does not greet keeps the session it acknowledged.
        sessionPage = motionGuard.receiver == null ? client : null;
        firm = true;
        flushPendingPayloads();
      }
      return;
    }
    if (payload?.type === 'encoder_response' && payload.requestId != null) {
      const pending = pendingEncoderRequests.get(payload.requestId);
      if (!pending || pending.client !== client) return;
      if (motionGuard.fault) pending.reject(motionGuard.fault);
      else if (payload.session !== pending.session) {
        pending.reject(new Error('Browser simulator answered for another motion session'));
      } else if (!ownsSession(client)) {
        pending.reject(new Error('A browser simulator page the session does not run on answered'));
      } else {
        bindTo(client);
        pending.resolve(payload);
      }
    }
  };

  // Rejects with the session's delivery fault, so no caller can read an observation
  // of motion that did not run as sent.
  const sendEncoderRequest = (axes, timeoutMs = DEFAULT_ENCODER_TIMEOUT_MS) => {
    motionGuard.check();
    if (motionGuard.resetPending) {
      throw new Error('hp-sim reset in progress; wait for its acknowledgement before reading encoders or the clock');
    }
    const payload = motionGuard.prepare({ type: 'encoder_request', requestId: encoderRequestSeq++, axes });
    const [encoderClient] = targetsFor(payload);
    if (!encoderClient) {
      throw new Error('Browser simulator is disconnected; no WebSocket client available for encoder/clock request');
    }
    const { requestId, session } = payload;
    return new Promise((resolve, reject) => {
      const settle = (fn) => (value) => {
        clearTimeout(timeout);
        pendingEncoderRequests.delete(requestId);
        fn(value);
      };
      const timeout = setTimeout(() => {
        clientInfo.get(encoderClient).timedOut = true;
        if (!firm) release();
        settle(reject)(new Error(`Browser simulator did not answer ${axes.length ? `encoder request (${axes.join(', ')})` : 'simulation-clock request'} within ${timeoutMs} ms; the browser may be busy or suspended`));
      }, Math.max(1, timeoutMs));
      pendingEncoderRequests.set(requestId, { session, client: encoderClient, resolve: settle(resolve), reject: settle(reject) });
      try {
        sendTo(encoderClient, payload);
      } catch (err) {
        clientInfo.get(encoderClient).timedOut = true;
        settle(reject)(new Error(`Could not send browser encoder/clock request: ${err.message}`));
      }
    });
  };

  // Resolves once one hp-sim page has reset and started the new session. Rejects,
  // leaving the session failed, when hp-sim refuses or does not acknowledge it; an
  // unacknowledged reset is withdrawn so it cannot run later.
  const resetSimulation = async ({ timeoutMs } = {}) => {
    if (!wss) {
      throw new Error('No hp-sim WebSocket link to reset (the bridge runs without one)');
    }
    rejectPendingRequests(new Error('Encoder/clock request superseded by an hp-sim reset'));
    // A page that gets to the reset only after the bridge stopped waiting refuses it.
    broadcast({ type: 'reset', expiresInMs: timeoutMs });
    const { session } = motionGuard;
    try {
      await motionGuard.awaitReset({ timeoutMs });
    } catch (error) {
      // Nothing of a session hp-sim did not start may run later.
      for (let i = pendingWsPayloads.length - 1; i >= 0; i -= 1) {
        if (pendingWsPayloads[i].session === session) pendingWsPayloads.splice(i, 1);
      }
      throw error;
    }
    onReset?.();
  };

  if (wss) {
    wss.on('connection', (socket) => {
      clientInfo.set(socket, { seq: clientSeq++, receiver: null, timedOut: false });
      socket.on('message', (data) => handleIncomingWsMessage(socket, data));
      socket.on('close', () => {
        const { receiver } = clientInfo.get(socket);
        const sessionReceiver = receiver != null && receiver === motionGuard.receiver;
        if (socket === sessionPage || sessionReceiver) {
          if (firm) {
            if (socket === sessionPage) sessionPage = null;
            motionGuard.pageLost();
          } else {
            release();
          }
        }
        onClientChange?.(hasReadyWsClients());
      });
      // Pages that send no greeting can take the queue at once; others on hello.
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
    rejectPendingRequests(new Error('encoder request bridge closed'));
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
