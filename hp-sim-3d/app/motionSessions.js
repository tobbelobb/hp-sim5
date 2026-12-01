// The simulator's side of a sender's motion session (the sender's side is
// integrations/shared/motionDeliveryGuard.js).
//
// A session binds to the execution context current when it starts: the remote
// system, its origin epoch and, while a Klipper API stream runs, the worker that plays
// it until that worker drains. Any later change of that context invalidates the
// session for good, unless the session itself requested the change and the simulator
// applied it. Sessions are `${sender}:${n}`. Only an unclaimed simulator lets a
// sender's first session start with its first payload; every other session, including
// another sender's, starts only through a reset the simulator applies.
//
//   sender:1 first payload, no session yet --> active;  reset applied --> new active session
//   active --context change, refused motion or lost connection--> invalid (terminal)
//   reset refused, unknown or earlier session --> refused
//
// In-process callers (headless service, replays) send no ids and share one anonymous
// session, which also ends only through a reset.
const ANONYMOUS = Symbol('anonymous');

function parseSession(id) {
  const match = typeof id === 'string' ? /^(.+):(\d+)$/.exec(id) : null;
  return match ? { sender: match[1], n: Number(match[2]) } : null;
}

export function createMotionSessions({ getContext, notify, newSessionsRebase = () => false }) {
  let current = null;
  let anonymous = null;
  const retired = new Set();
  // The newest session number seen per sender.
  const senders = new Map();

  function open(id, { invalid = null, originPending = newSessionsRebase(), resetApplied } = {}) {
    const { remote, epoch } = getContext();
    const session = { id, invalid, context: { remote, epoch }, originPending, worker: null, workerDraining: false, resetApplied };
    if (id === ANONYMOUS) {
      anonymous = session;
    } else {
      if (current) retired.add(current.id);
      current = session;
      const parsed = parseSession(id);
      if (parsed) senders.set(parsed.sender, Math.max(parsed.n, senders.get(parsed.sender) ?? 0));
    }
    return session;
  }

  function find(id) {
    return id === ANONYMOUS ? anonymous : (current?.id === id ? current : null);
  }

  // Why a session id may not start implicitly, or null when it may.
  function startRefusal(id) {
    if (id === ANONYMOUS) return null;
    if (retired.has(id)) return 'session_superseded';
    const parsed = parseSession(id);
    if (!parsed) return 'session_required';
    return parsed.n === 1 && !senders.has(parsed.sender) && !current ? null : 'session_not_established';
  }

  function contextHolds(session) {
    const now = getContext();
    if (session.context.remote !== now.remote || session.context.epoch !== now.epoch) return false;
    // A claimed worker plays the stream until it drains; only then may it leave.
    return !session.worker || now.worker === session.worker || (session.workerDraining && now.worker == null);
  }

  function invalidate(session, reason, payload, type = 'motion_session_invalidated', extra = {}) {
    if (session.invalid) return;
    session.invalid = reason;
    session.worker = null;
    notify({ type, reason, session: payload?.session, ...extra });
  }

  const idOf = (payload) => payload?.session ?? ANONYMOUS;

  return {
    // The session a payload belongs to, or null (the sender is told) when it may not act.
    admit(payload) {
      const id = idOf(payload);
      let session = find(id);
      if (!session) {
        const refusal = startRefusal(id);
        if (refusal) {
          notify({ type: 'motion_session_invalidated', reason: refusal, session: payload?.session });
          return null;
        }
        session = open(id);
      }
      if (!session.invalid && !contextHolds(session)) {
        invalidate(session, 'world_or_ownership_changed', payload);
      }
      return session.invalid ? null : session;
    },
    invalidate,
    // The bridge connection dropped: motion sent before it may not all have arrived.
    connectionLost() {
      if (current && !current.invalid) {
        current.invalid = 'connection_lost';
        current.worker = null;
      }
    },
    // Why a payload's session may not act, or null.
    refusal(payload) {
      const id = idOf(payload);
      const session = find(id);
      return session ? session.invalid : startRefusal(id);
    },
    // A world change the session requested and the simulator applied: the session
    // continues in the new context. Its sender keeps counting from `angles`, where it
    // had sent the old world's motors, queued motion included (none sent yet: from zero).
    rebind(session, angles) {
      if (session === find(session.id) && !session.invalid) {
        const { remote, epoch } = getContext();
        session.context = { remote, epoch };
        if (!session.originPending) session.origin = angles;
        session.originPending = true;
      }
    },
    // A Klipper API stream holds the worker that plays it until that worker drains.
    claimWorker(session, worker) {
      session.worker = worker;
      session.workerDraining = false;
    },
    workerFinishing(session) {
      session.workerDraining = true;
    },
    // How a reset proposing this payload's session may proceed: 'apply', 'repeat'
    // (already applied; acknowledge again) or a refusal reason.
    resetPlan(payload) {
      const id = idOf(payload);
      if (id !== ANONYMOUS && current?.id === id && current.resetApplied !== undefined) {
        return current.resetApplied ? 'repeat' : 'reset_refused';
      }
      if (retired.has(id) || (id !== ANONYMOUS && current?.id === id)) return 'session_superseded';
      if (id === ANONYMOUS) return 'apply';
      const parsed = parseSession(id);
      if (!parsed) return 'session_required';
      return parsed.n > (senders.get(parsed.sender) ?? 0) ? 'apply' : 'session_superseded';
    },
    // Starts the session a reset proposed; `applied` is false when the reset was refused.
    reset(payload, { applied, originPending }) {
      return open(idOf(payload), {
        invalid: applied ? null : 'reset_refused',
        originPending: originPending || newSessionsRebase(),
        resetApplied: applied,
      });
    },
  };
}
