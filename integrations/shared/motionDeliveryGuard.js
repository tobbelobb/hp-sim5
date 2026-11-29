// Bridges stream motion to hp-sim without per-command acknowledgements. When the
// simulator reports that motion of the current session did not run as sent, the
// collection that relies on it must fail rather than measure a different world.
// An hp-sim reset starts a new session; notices from earlier sessions are stale.
const FAULT_TYPES = new Set(['commands_rejected', 'motion_session_invalidated']);

function isMotionPayload(payload) {
  return payload.type === 'command' || Array.isArray(payload.commands)
    || (typeof payload.type === 'string' && payload.type.startsWith('klipper_api_'));
}

export function createMotionDeliveryGuard() {
  let session = 1;
  let fault = null;
  return {
    get fault() {
      return fault;
    },
    // Tags outgoing motion with its session; a reset starts the next session. Tagged
    // payloads (replayed from a bridge's pending queue) pass through unchanged.
    prepare(payload) {
      if (!payload || payload.session !== undefined) return payload;
      if (payload.type === 'reset') {
        session += 1;
        fault = null;
        return { ...payload, session };
      }
      return isMotionPayload(payload) ? { ...payload, session } : payload;
    },
    // Returns true when the payload was a delivery notice (handled here).
    observe(payload) {
      if (!FAULT_TYPES.has(payload?.type)) return false;
      if (payload.session != null && payload.session !== session) return true;
      fault ??= new Error(`hp-sim ${payload.type === 'commands_rejected' ? 'rejected motion' : 'invalidated the motion session'} `
        + `(${payload.reason}); results since then are invalid. Reset hp-sim to start a new collection.`);
      return true;
    },
    check() {
      if (fault) throw fault;
    },
  };
}
