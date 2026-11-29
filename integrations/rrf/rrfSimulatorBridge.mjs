#!/usr/bin/env node
import { WebSocketServer } from 'ws';
import { createBrowserClock } from '../../autocal/control/primitives/browser_clock.mjs';
import { RrfHttpBridge } from './rrfHttpBridge.js';
import { buildRrfHttpBridgeWsHint } from './rrf_http_bridge_cli_config.mjs';
import { createMotionDeliveryGuard } from '../shared/motionDeliveryGuard.js';

const MAX_PENDING_WS_PAYLOADS = 5000;
const DEFAULT_ENCODER_TIMEOUT_MS = 2000;
const DEFAULT_COMMAND_ENCODER_TIMEOUT_MS = 5000;

function buildWsHelpers({ wsPort, quiet = false, onClientChange }) {
  const wss = wsPort ? new WebSocketServer({ port: wsPort }) : null;
  const pendingWsPayloads = [];
  let waitingForClientNoticePrinted = false;
  const pendingEncoderRequests = new Map();
  let encoderRequestSeq = 1;
  let encoderClientSeq = 1;
  let preferredEncoderClient = null;
  const clientSeqBySocket = new WeakMap();
  const motionGuard = createMotionDeliveryGuard();

  const getReadyWsClients = () => (wss
    ? Array.from(wss.clients).filter((client) => client.readyState === 1)
    : []);

  const hasReadyWsClients = () => getReadyWsClients().length > 0;

  const getPreferredEncoderClient = () => {
    const readyClients = getReadyWsClients();
    if (readyClients.length === 0) {
      preferredEncoderClient = null;
      return null;
    }
    if (preferredEncoderClient && readyClients.includes(preferredEncoderClient)) {
      return preferredEncoderClient;
    }
    preferredEncoderClient = readyClients.reduce((best, client) => {
      if (!best) {
        return client;
      }
      const bestSeq = clientSeqBySocket.get(best) ?? 0;
      const clientSeq = clientSeqBySocket.get(client) ?? 0;
      return clientSeq >= bestSeq ? client : best;
    }, null);
    return preferredEncoderClient;
  };

  const enqueuePendingPayload = (payload) => {
    if (!wss || !payload) {
      return;
    }
    pendingWsPayloads.push(payload);
    const overflow = pendingWsPayloads.length - MAX_PENDING_WS_PAYLOADS;
    if (overflow > 0) {
      pendingWsPayloads.splice(0, overflow);
    }
    if (!waitingForClientNoticePrinted && !quiet) {
      console.log('Waiting for hp-sim WebSocket client to connect before streaming...');
      waitingForClientNoticePrinted = true;
    }
  };

  const broadcast = (rawPayload) => {
    const payload = motionGuard.prepare(rawPayload);
    if (!payload || !wss) {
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
    if (!hasReadyWsClients() || pendingWsPayloads.length === 0) {
      return;
    }
    const batch = pendingWsPayloads.splice(0, pendingWsPayloads.length);
    if (!quiet) {
      console.log(`Streaming ${batch.length} queued message${batch.length === 1 ? '' : 's'} to hp-sim client.`);
    }
    batch.forEach((payload) => broadcast(payload));
    waitingForClientNoticePrinted = false;
  };

  const handleIncomingWsMessage = (data) => {
    if (!data) {
      return;
    }
    let payload = null;
    try {
      payload = typeof data === 'string' ? JSON.parse(data) : JSON.parse(data.toString());
    } catch (_err) {
      return;
    }
    if (motionGuard.observe(payload)) {
      return;
    }
    if (payload?.type === 'encoder_response' && payload.requestId != null) {
      const pending = pendingEncoderRequests.get(payload.requestId);
      if (pending) {
        pendingEncoderRequests.delete(payload.requestId);
        if (motionGuard.fault) pending.reject(motionGuard.fault);
        else pending.resolve(payload);
      }
    }
  };

  const sendEncoderRequest = (axes, timeoutMs = DEFAULT_ENCODER_TIMEOUT_MS) => {
    motionGuard.check();
    const encoderClient = getPreferredEncoderClient();
    if (!encoderClient) {
      throw new Error('Browser simulator is disconnected; no WebSocket client available for encoder/clock request');
    }
    const requestId = encoderRequestSeq++;
    const payload = { type: 'encoder_request', requestId, axes };
    const data = JSON.stringify(payload);
    return new Promise((resolve, reject) => {
      const timeout = setTimeout(() => {
        pendingEncoderRequests.delete(requestId);
        if (preferredEncoderClient === encoderClient) {
          preferredEncoderClient = null;
        }
        reject(new Error(`Browser simulator did not answer ${axes.length ? `encoder request (${axes.join(', ')})` : 'simulation-clock request'} within ${timeoutMs} ms; the browser may be busy or suspended`));
      }, Math.max(1, timeoutMs));
      pendingEncoderRequests.set(requestId, {
        resolve: (value) => {
          clearTimeout(timeout);
          pendingEncoderRequests.delete(requestId);
          resolve(value);
        },
        reject: (err) => {
          clearTimeout(timeout);
          pendingEncoderRequests.delete(requestId);
          reject(err);
        },
      });
      try {
        encoderClient.send(data);
      } catch (err) {
        clearTimeout(timeout);
        pendingEncoderRequests.delete(requestId);
        if (preferredEncoderClient === encoderClient) {
          preferredEncoderClient = null;
        }
        reject(new Error(`Could not send browser encoder/clock request: ${err.message}`));
      }
    });
  };

  if (wss) {
    wss.on('connection', (socket) => {
      clientSeqBySocket.set(socket, encoderClientSeq++);
      preferredEncoderClient = socket;
      flushPendingPayloads();
      if (onClientChange) {
        onClientChange(true);
      }
      socket.on('message', (data) => handleIncomingWsMessage(data));
      socket.on('close', () => {
        if (preferredEncoderClient === socket) {
          preferredEncoderClient = null;
        }
        if (onClientChange) {
          onClientChange(hasReadyWsClients());
        }
      });
    });
  }

  const waitForHpSimConnection = (timeoutMs = 0) => {
    if (!wss || hasReadyWsClients()) {
      return Promise.resolve();
    }
    if (!quiet) {
      const hint = buildRrfHttpBridgeWsHint(wsPort);
      console.log(`Waiting for hp-sim WebSocket client on ws://localhost:${wsPort} ...`);
      console.log(`  Collection is blocked until the simulator page connects. Open it with ${hint}`);
      console.log(`  (for example http://localhost:5173/hp-sim5/hp-sim-3d/${hint}) and keep the page open.`);
      console.log('  Press Ctrl-C to abort.');
    }
    let settled = false;
    const resolveOnce = (resolve) => {
      if (settled) {
        return;
      }
      settled = true;
      resolve();
    };

    return new Promise((resolve) => {
      const cleanup = () => {
        wss.off('connection', onConnection);
      };

      const onConnection = () => {
        cleanup();
        resolveOnce(resolve);
      };

      wss.on('connection', onConnection);

      const timer = timeoutMs > 0
        ? setTimeout(() => {
          cleanup();
          resolveOnce(resolve);
        }, timeoutMs)
        : null;

      process.nextTick(() => {
        if (settled) {
          return;
        }
        if (hasReadyWsClients()) {
          if (timer) {
            clearTimeout(timer);
          }
          cleanup();
          resolveOnce(resolve);
        }
      });
    });
  };

  const close = () => {
    if (wss) {
      wss.close();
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
    waitForHpSimConnection,
    close,
  };
}

export function createGcodeBridge({
  server = process.env.RRF_SERVER_URL || 'http://localhost:8080',
  wsPort = 8790,
  quiet = false,
  onClientChange = null,
  encoderTimeoutMs = DEFAULT_COMMAND_ENCODER_TIMEOUT_MS,
  driverToAxis = null,
  sim = false,
} = {}) {
  const helpers = buildWsHelpers({ wsPort, quiet, onClientChange });
  if (sim && !helpers.wss) throw new Error('Browser simulation collection requires a WebSocket connection');
  // Clock polls must tolerate slow physics frames, just like collector waits.
  const simulationClock = sim ? createBrowserClock(() => helpers.sendEncoderRequest([], 30000), {
    onReset: () => bridge.resetSimulationReference(),
  }) : undefined;
  let currentGcode = null;

  const encoderResolver = helpers.wss
    ? async ({ axes, timeoutMs }) => {
      const timeout = Number.isFinite(timeoutMs)
        ? Math.max(1, Math.min(timeoutMs, encoderTimeoutMs))
        : encoderTimeoutMs;
      const response = await helpers.sendEncoderRequest(axes, timeout);
      simulationClock?.observe(response.simulationClock);
      if (response && Array.isArray(response.anglesDeg)) {
        return response.anglesDeg;
      }
      if (Array.isArray(response?.angles)) {
        return response.angles;
      }
      return [];
    }
    : null;

  const bridge = new RrfHttpBridge({
    baseUrl: server.replace(/\/$/, ''),
    driverToAxis: driverToAxis || undefined,
    remoteSpoolSystem: {
      addCommand: (command) => {
        if (!command) {
          return;
        }
        helpers.broadcast({ type: 'command', command, gcode: currentGcode });
      },
    },
    encoderResolver,
  });

  const sendGcodeLine = async (line, options = {}) => {
    const trimmed = line?.trim?.();
    if (!trimmed) {
      return null;
    }
    helpers.motionGuard.check();
    currentGcode = trimmed;
    const result = await bridge.sendGCode(trimmed, options);
    helpers.broadcast({ type: 'reply', gcode: trimmed, reply: result.reply });
    currentGcode = null;
    return result;
  };

  return {
    bridge,
    ...helpers,
    sendGcodeLine,
    simulationClock,
  };
}
