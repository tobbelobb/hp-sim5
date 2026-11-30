// The sender's side of a motion session with hp-sim (see hp-sim-3d/app/motionSessions.js).
// Bridges stream motion without per-command acknowledgements. Session payloads carry
// the session id, `${sender}:${n}`, and, once known, the simulator page (receiver)
// the session is bound to. When the simulator reports that the session's motion did
// not run as sent, the collection that relies on it must fail rather than measure a
// different world. Only a reset the simulator acknowledges starts the next session
// and clears that failure.
const FAULT_TYPES = new Set(['commands_rejected', 'motion_session_invalidated', 'reset_rejected']);
const DEFAULT_RESET_TIMEOUT_MS = 30000;
const RECOVERY = 'Reset hp-sim (HPSIM_RESET in a firmware terminal) to start a new collection.';

// Payloads that act within a session; replies, pacing and display do not.
export function isSessionPayload(payload) {
  return isMotionPayload(payload) || ['encoder_request', 'simulation_settings', 'reset'].includes(payload.type);
}

export function isMotionPayload(payload) {
  return payload.type === 'command' || Array.isArray(payload.commands)
    || (typeof payload.type === 'string' && payload.type.startsWith('klipper_api_'));
}

function faultFor(type, reason) {
  const what = {
    commands_rejected: 'rejected motion',
    motion_session_invalidated: 'invalidated the motion session',
    reset_rejected: 'refused the reset',
  }[type];
  return new Error(`hp-sim ${what} (${reason}); results since then are invalid. ${RECOVERY}`);
}

export function createMotionDeliveryGuard({ sender = Math.random().toString(36).slice(2, 10) } = {}) {
  let count = 1;
  let fault = null;
  // The simulator page this session runs in, and whether the session relied on it yet.
  let receiver = null;
  let used = false;
  let pendingReset = null;
  const session = () => `${sender}:${count}`;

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
    // True between sending a reset and its acknowledgement or refusal.
    get resetPending() {
      return pendingReset !== null;
    },
    // Tags a payload with the current session. A reset proposes the next session,
    // which starts only once the simulator acknowledges it. A payload already tagged
    // (firmware output of an earlier command) keeps its session; motion of an
    // earlier session is dropped. Returns null for a payload not to send.
    prepare(payload) {
      if (!payload) return null;
      if (payload.type === 'reset' && payload.session === undefined) {
        settleReset(new Error('hp-sim reset superseded by a later reset'));
        count += 1;
        // The reset goes to the session's page if it is still there; its acknowledgement binds the next session.
        used = false;
        let resolve;
        let reject;
        const promise = new Promise((res, rej) => { resolve = res; reject = rej; });
        promise.catch(() => {});
        pendingReset = { session: session(), promise, resolve, reject };
        return { ...payload, session: session(), expiresInMs: payload.expiresInMs ?? DEFAULT_RESET_TIMEOUT_MS };
      }
      if (!isSessionPayload(payload)) return payload;
      if (payload.session !== undefined && payload.session !== session()) {
        return isMotionPayload(payload) ? null : payload;
      }
      // Any session payload relies on the page it reaches: settings and clock reads too.
      used = true;
      return { ...payload, session: session() };
    },
    // A simulator page connected. While the session has not relied on any page yet it
    // may move to the newest one.
    hello(id) {
      if (!used) receiver = id;
    },
    // The session first relies on this page (the bridge sent it a session payload).
    bind(id) {
      if (receiver == null && id != null) receiver = id;
    },
    // Undoes a binding made only by an observation the page never answered.
    unbind() {
      receiver = null;
    },
    // The session's page disconnected. Nothing proves that all motion sent before
    // that arrived, so a session that relied on the page fails, even if it reconnects.
    pageLost() {
      if (used) fault ??= new Error(`The hp-sim page running this session disconnected; results since then are invalid. ${RECOVERY}`);
    },
    // Fails the session from the sender's side (lost or unacknowledged delivery).
    fail(reason) {
      fault ??= faultFor('commands_rejected', reason);
    },
    // Returns true when the payload was a session notice (handled here).
    observe(payload) {
      if (payload?.type === 'reset_ack') {
        if (pendingReset && payload.session === pendingReset.session) {
          fault = null;
          receiver = payload.receiver ?? null;
          used = true;
          settleReset();
        }
        return true;
      }
      if (FAULT_TYPES.has(payload?.type)) {
        if (payload.session !== session()) return true;
        const error = faultFor(payload.type, payload.reason);
        fault ??= error;
        if (payload.type === 'reset_rejected') settleReset(error);
        return true;
      }
      if (payload?.type === 'encoder_response' && payload.sessionError && payload.session === session()) {
        fault ??= faultFor('motion_session_invalidated', payload.sessionError);
      }
      return false;
    },
    // Resolves once the simulator acknowledges the reset most recently prepared. An
    // unacknowledged reset fails the session.
    awaitReset({ timeoutMs = DEFAULT_RESET_TIMEOUT_MS } = {}) {
      const reset = pendingReset;
      if (!reset) return Promise.resolve();
      reset.timer ??= setTimeout(() => {
        if (pendingReset !== reset) return;
        const error = new Error(`hp-sim did not acknowledge the reset within ${timeoutMs} ms; reload the simulator page. ${RECOVERY}`);
        fault ??= error;
        settleReset(error);
      }, timeoutMs);
      return reset.promise;
    },
    check() {
      if (fault) throw fault;
    },
    // Firmware may run only in a healthy session: waits for an outstanding reset
    // (rejecting when it fails) before checking for a fault.
    async ready() {
      await pendingReset?.promise;
      if (fault) throw fault;
    },
  };
}
