// The simulator's side of a sender's motion session (the sender's side is
// integrations/shared/motionDeliveryGuard.js).
//
// A session binds to the execution context current when it first arrives: the
// remote system, its origin epoch and, while a Klipper API stream runs, the worker
// that plays it. Any later change of that context invalidates the session for good,
// unless the session itself requested the change and the simulator applied it. Only
// an acknowledged reset starts a new session. Every refusal tells the sender once.
//
//   pending --first payload--> active --context change or refused motion--> invalid
//   reset applied --> new active session;  reset refused --> invalid
//   an earlier session id --> refused (superseded)
export function createMotionSessions({ getContext, notify }) {
  // The current identified session, and the per-connection session of senders that
  // send no session ids (in-process harnesses and replays).
  let current = null;
  let anonymous = null;
  const retired = new Set();

  function open(id, { invalid = null, originPending = false } = {}) {
    const session = { id, invalid, context: getContext(), originPending, worker: null };
    if (id == null) {
      anonymous = session;
    } else {
      if (current) retired.add(current.id);
      current = session;
    }
    return session;
  }

  function find(id) {
    return id == null ? anonymous : (current?.id === id ? current : null);
  }

  function contextHolds(session) {
    const now = getContext();
    return session.context.remote === now.remote
      && session.context.epoch === now.epoch
      && (!session.worker || session.worker === now.worker);
  }

  function invalidate(session, reason, payload, type = 'motion_session_invalidated', extra = {}) {
    if (session.invalid) return;
    session.invalid = reason;
    session.worker = null;
    notify({ type, reason, session: payload?.session, ...extra });
  }

  return {
    // The session a payload belongs to, or null when that session may not act.
    admit(payload) {
      const id = payload?.session;
      if (retired.has(id)) {
        notify({ type: 'motion_session_invalidated', reason: 'session_superseded', session: id });
        return null;
      }
      const session = find(id) ?? open(id);
      if (!session.invalid && !contextHolds(session)) {
        invalidate(session, 'world_or_ownership_changed', payload);
      }
      return session.invalid ? null : session;
    },
    invalidate,
    // Why a payload's session may not act, or null.
    refusal(payload) {
      const id = payload?.session;
      return retired.has(id) ? 'session_superseded' : (find(id)?.invalid ?? null);
    },
    // A world change the session requested and the simulator applied: the session
    // continues in the new context, counting motion from a new origin.
    rebind(session) {
      if (session === find(session.id) && !session.invalid) {
        session.context = getContext();
        session.originPending = true;
      }
    },
    // A Klipper API stream holds the worker that plays it for the rest of its session.
    claimWorker(session, worker) {
      session.worker = worker;
    },
    releaseWorker(session) {
      session.worker = null;
    },
    // Starts the session a reset proposed; `applied` is false when the reset was refused.
    reset(payload, { applied, originPending }) {
      return open(payload?.session, { invalid: applied ? null : 'reset_refused', originPending });
    },
    // Anonymous senders get one session per connection.
    connectionOpened() {
      anonymous = null;
    },
  };
}
