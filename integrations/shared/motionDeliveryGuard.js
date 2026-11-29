// The sender's side of a motion session with hp-sim (see hp-sim-3d/app/motionSessions.js).
// Bridges stream motion without per-command acknowledgements. Every payload carries
// the session id and, once known, the simulator page (receiver) the session is bound
// to. When the simulator reports that the session's motion did not run as sent, the
// collection that relies on it must fail rather than measure a different world. Only
// a reset the simulator acknowledges starts a new session and clears that failure.
const FAULT_TYPES = new Set(['commands_rejected', 'motion_session_invalidated', 'reset_rejected']);
const DEFAULT_RESET_TIMEOUT_MS = 30000;

export function isMotionPayload(payload) {
  return payload.type === 'command' || Array.isArray(payload.commands)
    || (typeof payload.type === 'string' && payload.type.startsWith('klipper_api_'));
}

function faultFor(payload) {
  const what = {
    commands_rejected: 'rejected motion',
    motion_session_invalidated: 'invalidated the motion session',
    reset_rejected: 'refused the reset',
  }[payload.type];
  return new Error(`hp-sim ${what} (${payload.reason}); results since then are invalid. Reset hp-sim (HPSIM_RESET in a firmware terminal) to start a new collection.`);
}

export function createMotionDeliveryGuard({ instance = Math.random().toString(36).slice(2, 10) } = {}) {
  let count = 1;
  let fault = null;
  // The simulator page this session runs in, and whether the session relied on it yet.
  let receiver = null;
  let used = false;
  let pendingReset = null;
  const session = () => `${instance}:${count}`;

  function settleReset(error) {
    const reset = pendingReset;
    pendingReset = null;
    clearTimeout(reset?.timer);
    if (error) reset?.reject(error);
    else reset?.resolve();
  }

  return {
    get fault() {
      return fault;
    },
    get session() {
      return session();
    },
    get receiver() {
      return receiver;
    },
    // Tags outgoing payloads with their session. A reset proposes the next session,
    // which starts only once the simulator acknowledges it. Tagged payloads (replayed
    // from a bridge's pending queue) pass through unchanged.
    prepare(payload) {
      if (!payload || payload.session !== undefined) return payload;
      if (payload.type === 'reset') {
        settleReset(new Error('hp-sim reset superseded by a later reset'));
        count += 1;
        receiver = null;
        used = false;
        let resolve;
        let reject;
        const promise = new Promise((res, rej) => { resolve = res; reject = rej; });
        promise.catch(() => {});
        pendingReset = { session: session(), promise, resolve, reject };
        return { ...payload, session: session() };
      }
      // Motion, observations and world settings act within the session; other payloads
      // (replies, pacing, display) do not.
      const observation = payload.type === 'encoder_request';
      if (!isMotionPayload(payload) && !observation && payload.type !== 'simulation_settings') return payload;
      if (!observation || payload.axes?.length) used = true;
      return receiver ? { ...payload, session: session(), receiver } : { ...payload, session: session() };
    },
    // A simulator page connected. While the session has not relied on any page yet it
    // may move to the newest one; once it has, losing its page fails the session.
    hello(id, connectedReceivers) {
      if (!used || receiver == null) {
        receiver = id;
      } else if (id !== receiver && !connectedReceivers.has(receiver)) {
        fault ??= new Error('The hp-sim page running this session was replaced; results since then are invalid. Reset hp-sim (HPSIM_RESET in a firmware terminal) to start a new collection.');
      }
    },
    // Returns true when the payload was a session notice (handled here).
    observe(payload) {
      if (payload?.type === 'reset_ack') {
        if (payload.session === pendingReset?.session) {
          fault = null;
          receiver = payload.receiver ?? null;
          used = true;
          settleReset();
        }
        return true;
      }
      if (FAULT_TYPES.has(payload?.type)) {
        if (payload.session != null && payload.session !== session()) return true;
        const error = faultFor(payload);
        fault ??= error;
        if (payload.type === 'reset_rejected') settleReset(error);
        return true;
      }
      if (payload?.type === 'encoder_response' && payload.sessionError && payload.session === session()) {
        fault ??= faultFor({ type: 'motion_session_invalidated', reason: payload.sessionError });
      }
      return false;
    },
    // Resolves once the simulator acknowledges the reset most recently prepared.
    awaitReset({ timeoutMs = DEFAULT_RESET_TIMEOUT_MS } = {}) {
      const reset = pendingReset;
      if (!reset) return Promise.resolve();
      reset.timer ??= setTimeout(() => {
        if (pendingReset === reset) {
          settleReset(new Error(`hp-sim did not acknowledge the reset within ${timeoutMs} ms; reload the simulator page`));
        }
      }, timeoutMs);
      return reset.promise;
    },
    check() {
      if (fault) throw fault;
    },
  };
}
