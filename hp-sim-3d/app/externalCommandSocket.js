import { sampleForceObservation } from './forceObservation.js';
import { setSolverIterations } from './solver-iterations.js';
import { setPhysicsSubsteps } from './physics-substeps.js';
import { EncoderComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { setClosedLoopMotorFeatureFlags } from './closed-loop-flags.js';
import { setLineLayeringFeatureFlags } from './line-layering-flags.js';
import { SCENES, findMachine } from '../../machines/catalog.js';
import { createMotionSessions } from './motionSessions.js';

export function normalizeWsUrl(raw) {
  if (!raw || typeof raw !== 'string') {
    return null;
  }
  const trimmed = raw.trim();
  if (!trimmed) {
    return null;
  }
  if (trimmed.startsWith('ws://') || trimmed.startsWith('wss://')) {
    return trimmed;
  }
  const cleaned = trimmed.replace(/^\/+/, '');
  return `ws://${cleaned}`;
}

export function createExternalCommandSocket({
  url,
  WebSocketCtor = globalThis.WebSocket,
  onPayload,
  onOpen,
  onClose,
  logger = console,
  reconnectDelayMs = 5000,
  logEveryAttempts = 10,
} = {}) {
  let socket = null;
  let connecting = false;
  let reconnectTimer = null;
  let attemptCount = 0;

  function clearReconnectTimer() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
  }

  function scheduleReconnect(reason = '') {
    if (!url || !WebSocketCtor || socket || connecting || reconnectTimer) {
      return;
    }
    const attempts = Math.max(1, attemptCount);
    if (attempts % logEveryAttempts === 0) {
      const suffix = reason ? ` (${reason})` : '';
      logger.log(
        `hp-sim-3d: tried external G-code stream ${attempts} times${suffix}. Continuing to retry every ${Math.round(reconnectDelayMs)}ms`
      );
    }
    reconnectTimer = setTimeout(() => {
      reconnectTimer = null;
      connect();
    }, reconnectDelayMs);
  }

  function send(payload) {
    if (!socket || typeof socket.send !== 'function') {
      return false;
    }
    if (WebSocketCtor && socket.readyState !== WebSocketCtor.OPEN) {
      return false;
    }
    socket.send(typeof payload === 'string' ? payload : JSON.stringify(payload));
    return true;
  }

  function connect() {
    if (!url || socket || connecting || !WebSocketCtor) {
      return;
    }
    clearReconnectTimer();
    connecting = true;
    attemptCount += 1;
    try {
      socket = new WebSocketCtor(url);
    } catch (_err) {
      socket = null;
      connecting = false;
      scheduleReconnect('failed to open');
      return;
    }
    socket.addEventListener('open', () => {
      connecting = false;
      const attemptsBeforeConnect = attemptCount;
      attemptCount = 0;
      if (attemptsBeforeConnect > 1) {
        logger.log(`hp-sim-3d: external G-code stream connected after ${attemptsBeforeConnect} attempts:`, url);
      } else {
        logger.log('hp-sim-3d: external G-code stream connected:', url);
      }
      onOpen?.();
    });
    socket.addEventListener('message', (event) => {
      try {
        const payload = typeof event.data === 'string' ? JSON.parse(event.data) : event.data;
        onPayload?.(payload);
      } catch (err) {
        logger.warn('hp-sim-3d: failed to process external G-code payload.', err);
      }
    });
    socket.addEventListener('close', () => {
      socket = null;
      connecting = false;
      onClose?.();
      scheduleReconnect('connection closed');
    });
    socket.addEventListener('error', () => {
      try {
        socket?.close();
      } catch (_err) {
        // Ignore socket close errors.
      }
    });
  }

  return {
    connect,
    send,
    get socket() {
      return socket;
    },
    get connecting() {
      return connecting;
    },
  };
}

// Applies a bridge's payloads to the simulator. Motion, observations and world
// changes belong to the sender's motion session (see motionSessions.js), which this
// controller validates before acting on any of them.
export function createExternalCommandController({
  world,
  url,
  commands,
  runtime,
  inspectionTools,
  featureFlags,
  machines,
  WebSocketCtor = globalThis.WebSocket,
  logger = console,
} = {}) {
  // Identifies this simulator page, so a bridge can tell when its session's page is replaced.
  const receiver = globalThis.crypto?.randomUUID?.() ?? Math.random().toString(36).slice(2);
  let socketController = null;
  let recordingError = null;
  let settingsError = null;
  // A world transition (machine load, recorder startup) in progress; later payloads
  // wait for it, so each runs in the order sent.
  let transition = null;
  // Replies of the payload being applied, returned to in-process callers.
  let replies = null;
  // Behind a bridge connection, a new session counts motor angles from its own origin.
  let connected = false;

  function recordEvent(type, payload) {
    const recorder = world.getResource('flightRecorder');
    if (!recorder || recorder.error) return;
    try {
      recorder.recordEvent(type, payload);
    } catch (error) {
      logger.warn('hp-sim-3d: flight recorder event failed:', error);
    }
  }

  function getRemoteSystem() {
    return commands?.getRemoteSystem?.() || null;
  }

  function reply(payload) {
    const message = { ...payload, receiver };
    replies?.push(message);
    socketController?.send?.(message);
  }

  function withReplies(out, run) {
    const previous = replies;
    replies = out;
    try {
      return run();
    } finally {
      replies = previous;
    }
  }

  const sessions = createMotionSessions({
    getContext() {
      const remote = getRemoteSystem();
      return { remote, epoch: remote?.originEpoch, worker: remote?.worker ?? null };
    },
    notify: reply,
    newSessionsRebase: () => connected,
  });

  // Runs a payload after any world transition before it; resolves with its replies.
  function inOrder(run) {
    const out = [];
    const step = () => withReplies(out, () => run(out));
    const result = transition ? transition.then(step) : step();
    if (typeof result?.then !== 'function') {
      return Promise.resolve(out);
    }
    const settled = result.catch((error) => logger.warn('hp-sim-3d: external payload failed:', error));
    transition = settled;
    settled.then(() => {
      if (transition === settled) transition = null;
    });
    return settled.then(() => out);
  }

  // pushExternalCommands answers 'rejected' (a file job owns playback), 'not_ready'
  // or anything else (accepted). Refused motion ends the session; the sender is told.
  function pushCommands(batch, payload) {
    if (batch.length === 0) {
      return;
    }
    const session = sessions.admit(payload);
    if (!session) {
      return;
    }
    const outgoing = session.originPending ? [{ type: 'Rebase reference', ...session.origin }].concat(batch) : batch;
    const result = commands?.pushExternalCommands?.(outgoing);
    if (!result || result === 'rejected' || result === 'not_ready') {
      const reason = result === 'rejected' ? 'file_job_owns_playback' : 'simulator_not_ready';
      sessions.invalidate(session, reason, payload, 'commands_rejected', { count: batch.length });
      return;
    }
    session.originPending = false;
    runtime?.resume?.();
  }

  // A Klipper API stream runs whole or not at all, on the worker its start claimed:
  // a batch never acquires a replacement worker. A new stream waits until the
  // previous one's worker has played its tail; the session's later Klipper payloads
  // wait with it, while resets, pacing and reads stay answerable.
  function klipperApi(payload, message, out, queued = false) {
    const session = sessions.admit(payload);
    if (!session) {
      return undefined;
    }
    const remote = getRemoteSystem();
    const draining = payload.type === 'klipper_api_session_start'
      && session.workerDraining && remote?.worker === session.worker;
    const rerun = () => withReplies(out, () => klipperApi(payload, message, out, true));
    if (!queued && (session.klipperWait || draining)) {
      const wait = (session.klipperWait ?? Promise.resolve()).then(rerun)
        .catch((error) => logger.warn('hp-sim-3d: queued Klipper stream failed:', error));
      session.klipperWait = wait;
      wait.then(() => {
        if (session.klipperWait === wait) session.klipperWait = null;
      });
      return undefined;
    }
    if (draining) {
      // Queued behind the previous stream: wait for its worker before starting.
      return remote.workerReleased(session.worker).then(rerun);
    }
    if (payload.type === 'klipper_api_session_start') {
      const bridge = commands?.ensureExternalKlipperApiBridge?.();
      if (!bridge) {
        sessions.invalidate(session, 'file_job_owns_playback', payload, 'commands_rejected', { kind: 'klipper_api_session' });
        return undefined;
      }
      sessions.claimWorker(session, bridge);
      if (session.originPending) {
        // The worker's moves queue behind this, counting from the session's zero.
        getRemoteSystem().addCommand({ type: 'Rebase reference', ...session.origin });
        session.originPending = false;
      }
    } else if (!session.worker || session.workerDraining) {
      sessions.invalidate(session, 'klipper_api_session_not_started', payload, 'commands_rejected', { kind: 'klipper_api_session' });
      return undefined;
    }
    session.worker.postMessage(message);
    if (payload.type === 'klipper_api_session_end') {
      sessions.workerFinishing(session);
    }
    return undefined;
  }

  function resolveEncoderAngles(axes = []) {
    if (!Array.isArray(axes) || axes.length === 0) {
      return [];
    }
    const remoteSystem = getRemoteSystem();
    if (!remoteSystem) {
      return [];
    }
    if (typeof remoteSystem._ensureAxisMapping === 'function') {
      try {
        remoteSystem._ensureAxisMapping(world);
      } catch (_err) {
        // Mapping can be unavailable until a scene is built.
      }
    }
    return axes.map((axis) => {
      const mapping = remoteSystem.axisToEntity ? remoteSystem.axisToEntity[axis] : null;
      const entityIds = Array.isArray(mapping) ? mapping : (mapping != null ? [mapping] : []);
      for (const entityId of entityIds) {
        const encoder = world.getComponent(entityId, EncoderComponent);
        if (encoder && Number.isFinite(encoder.angle)) {
          return encoder.angle * (180 / Math.PI);
        }
      }
      return null;
    });
  }

  // An observation carries the state of the session it was taken in, so a sender
  // cannot mistake an observation of an invalidated session for a valid one.
  function respondToEncoderRequest(payload) {
    const { requestId, axes } = payload;
    const sessionError = sessions.admit(payload) ? null : sessions.refusal(payload);
    const response = {
      type: 'encoder_response',
      requestId,
      axes,
      anglesDeg: resolveEncoderAngles(axes),
      forceObservation: sessionError ? undefined : sampleForceObservation(
        world, getRemoteSystem()?.axisToEntity, axes, world.getResource('researchClock')),
      session: payload.session,
      ...(sessionError ? { sessionError } : {}),
      simulationSettings: {
        closedLoopMotorsEnabled: world.getResource('closedLoopMotorsEnabled') === true,
        physicsSubsteps: world.getResource('physicsSubsteps') ?? 1,
        solverIterations: world.getResource('solverIterations') ?? 1,
        lineLayeringEnabled: world.getResource('enableLayering') === true,
        recording: world.getResource('flightRecorder')?.socket?.readyState === 1,
        recordingError,
        settingsError,
        machineType: machines?.getMachines?.().length === 1
          ? SCENES[`public/usd_scenes/${machines.getMachines()[0].sourceKey}`]?.machine_type
          : undefined,
      },
      simulationClock: {
        time_ms: (world.getResource('researchClock')?.time ?? 0) * 1000,
        generation: world.getResource('sceneGeneration') || 0,
        wall_time_ms: Date.now(), source: world.getResource('researchClock')?.source || 'browser.researchClock',
      },
    };
    if (axes.length) recordEvent('encoder_response_sent', response);
    reply(response);
  }

  // Applies settings that need no scene load. Returns true when they rebuilt the world.
  function applySettings(payload) {
    settingsError = null;
    let rebuilt = false;
    // Scene loading and layering rebakes must finish before motor settings are applied.
    if (typeof payload.lineLayeringEnabled === 'boolean') {
      if (featureFlags) {
        const changed = featureFlags.lineLayeringEnabled !== payload.lineLayeringEnabled;
        if (featureFlags.setLineLayeringEnabledState(payload.lineLayeringEnabled) === false) {
          settingsError = 'Line Layering cannot change while Finish ASAP is active.';
          return rebuilt;
        }
        // Layering changes the baked initial cable lengths, as with the UI toggle.
        if (changed) {
          commands?.handleUserReset?.();
          rebuilt = true;
        }
      } else setLineLayeringFeatureFlags(world, payload.lineLayeringEnabled);
    }
    try {
      if (payload.solverIterations !== undefined) {
        if (featureFlags) featureFlags.setSolverIterationsState(payload.solverIterations);
        else setSolverIterations(world, payload.solverIterations);
      }
      if (payload.physicsSubsteps !== undefined) {
        if (featureFlags) featureFlags.setPhysicsSubstepsState(payload.physicsSubsteps);
        else setPhysicsSubsteps(world, payload.physicsSubsteps);
      }
    } catch (error) {
      settingsError = error.message;
      return rebuilt;
    }
    if (typeof payload.closedLoopMotorsEnabled === 'boolean') {
      if (featureFlags) featureFlags.setClosedLoopMotorsEnabledState(payload.closedLoopMotorsEnabled);
      else setClosedLoopMotorFeatureFlags(world, payload.closedLoopMotorsEnabled);
    }
    recordEvent('simulation_settings_applied', payload);
    return rebuilt;
  }

  async function loadMachine(machineType) {
    const sourceKey = findMachine(machineType)?.scene.split('/').pop();
    if (!sourceKey || !machines) throw new Error(`Unsupported simulator machine: ${machineType}`);
    const current = machines.getMachines();
    if (current.length === 1 && current[0].sourceKey === sourceKey) {
      return false;
    }
    await machines.removeAllMachines();
    if (!await machines.addCatalogMachine(sourceKey, { resetView: true })) {
      throw new Error(`Could not load simulator machine: ${sourceKey}`);
    }
    return true;
  }

  async function startRecording(recordingUrl) {
    try {
      const recorder = world.getResource('flightRecorder');
      if (!recorder) throw new Error('This simulator has no browser flight recorder');
      recorder.extendedReference = true;
      await recorder.ensureConnected(recordingUrl);
      recordingError = null;
    } catch (error) {
      recordingError = error.message;
      logger.warn('hp-sim-3d: recording startup failed:', recordingError);
    }
  }

  // Settings are applied only for a valid session. World changes they cause continue
  // that session in the new world; they never excuse an earlier change it did not request.
  function handleSettings(payload, out) {
    // Clear the failed recording so a new collection can reconnect.
    const recorder = world.getResource('flightRecorder');
    if (recorder?.error) {
      logger.warn('hp-sim-3d: clearing failed recording before simulator configuration:', recorder.error);
      recorder.disconnect();
    }
    const session = sessions.admit(payload);
    if (!session) {
      settingsError = `The motion session is no longer valid (${sessions.refusal(payload)}); reset hp-sim first.`;
      return undefined;
    }
    const remoteBefore = getRemoteSystem();
    const angles = remoteBefore?.sentAngles?.(world);
    const finish = () => (payload.recordingUrl ? startRecording(payload.recordingUrl) : undefined);
    if (!payload.machineType) {
      if (applySettings(payload)) sessions.rebind(session, angles);
      return finish();
    }
    return loadMachine(payload.machineType).then((loaded) => withReplies(out, () => {
      // Anything else that took the new world over during the load is not the session's doing.
      // Machine loads keep the remote system; another one, or a producer in it, came from elsewhere.
      const remote = getRemoteSystem();
      if (remote !== remoteBefore || (loaded && (remote?.hasMotionProducer?.() || remote?.getQueueLength?.() > 0))) {
        sessions.invalidate(session, 'world_or_ownership_changed', payload);
      }
      if (applySettings(payload) || loaded) sessions.rebind(session, angles);
    }), (error) => {
      settingsError = error.message;
    }).then(finish);
  }

  // Only a reset the simulator applied starts the proposed session, and the sender is
  // told either way: it clears its delivery failure only on that acknowledgement.
  function handleReset(payload, receivedAt) {
    if (Number.isFinite(payload.expiresInMs) && performance.now() - receivedAt > payload.expiresInMs) {
      // The bridge has stopped waiting and failed the session; a late reset would surprise it.
      reply({ type: 'reset_rejected', reason: 'reset_expired', session: payload.session });
      return;
    }
    const acknowledge = () => reply({ type: 'reset_ack', session: payload.session, generation: world.getResource('sceneGeneration') || 0 });
    const plan = sessions.resetPlan(payload);
    if (plan === 'repeat') {
      acknowledge();
      return;
    }
    if (plan !== 'apply') {
      reply({ type: 'reset_rejected', reason: plan, session: payload.session });
      return;
    }
    if (!commands?.handleUserReset) {
      sessions.reset(payload, { applied: false });
      reply({ type: 'reset_rejected', reason: 'reset_unsupported', session: payload.session });
      return;
    }
    const remote = getRemoteSystem();
    const epoch = remote?.originEpoch;
    const applied = commands.handleUserReset() !== false;
    const changed = getRemoteSystem() !== remote || getRemoteSystem()?.originEpoch !== epoch;
    sessions.reset(payload, { applied, originPending: changed });
    if (applied) acknowledge();
    else reply({ type: 'reset_rejected', reason: 'finish_asap_active', session: payload.session });
  }

  function dispatch(payload, out, receivedAt) {
    if (payload.type !== 'encoder_request' || payload.axes?.length) {
      recordEvent('external_payload_received', payload);
    }
    switch (payload.type) {
      case 'encoder_request':
        if (payload.requestId != null && Array.isArray(payload.axes)) respondToEncoderRequest(payload);
        return undefined;
      case 'simulation_settings':
        return handleSettings(payload, out);
      case 'reset':
        return handleReset(payload, receivedAt);
      case 'pause':
        runtime?.pause?.();
        return undefined;
      case 'resume':
        runtime?.resume?.();
        return undefined;
      case 'set_speed_scale':
        if (Number.isFinite(payload.value) && payload.value > 0) {
          commands?.applyTimeScaleChange?.(payload.value, { show: true });
        }
        return undefined;
      case 'position_trace_mode': {
        const renderSystem = world.getResource('renderSystem');
        renderSystem?.setPositionTraceEnabled?.(Boolean(payload.enabled));
        renderSystem?.update?.(world, 0);
        inspectionTools?.updatePositionTraceToggleUI?.();
        return undefined;
      }
      case 'klipper_api_session_start':
        return klipperApi(payload, { type: 'api_motion_start', clockHz: payload.clock_hz }, out);
      case 'klipper_api_stepper_batch':
        return payload.batch ? klipperApi(payload, { type: 'api_motion_batch', batch: payload.batch }, out) : undefined;
      case 'klipper_api_trapq_batch':
        return payload.batch ? klipperApi(payload, { type: 'api_motion_trapq_batch', batch: payload.batch }, out) : undefined;
      case 'klipper_api_session_end':
        return klipperApi(payload, { type: 'api_motion_finish' }, out);
      default:
        break;
    }
    const batch = [];
    if (payload.type === 'command' && payload.command) {
      batch.push(payload.command);
    }
    if (Array.isArray(payload.commands)) {
      for (const command of payload.commands) {
        if (command) batch.push(command);
      }
    }
    pushCommands(batch, payload);
    if (typeof payload.reply === 'string' && payload.reply.trim().length > 0) {
      logger.info('hp-sim-3d: gcode reply', payload.reply.trim());
    }
    return undefined;
  }

  // Applies one payload in the order received. Resolves with the replies it caused,
  // so in-process callers (headless service, replays) see the same outcome a bridge does.
  function handlePayload(payload) {
    // Payloads addressed to another simulator page are not for this one.
    if (!payload || (payload.receiver != null && payload.receiver !== receiver)) {
      return Promise.resolve([]);
    }
    const receivedAt = performance.now();
    return inOrder((out) => dispatch(payload, out, receivedAt));
  }

  // Over a bridge connection every session payload must name its session.
  function handleSocketPayload(payload) {
    void handlePayload(payload && payload.session == null ? { ...payload, session: '' } : payload);
  }

  function connect() {
    if (!url) {
      return;
    }
    if (!socketController) {
      socketController = createExternalCommandSocket({
        url,
        WebSocketCtor,
        logger,
        onPayload: handleSocketPayload,
        onOpen() {
          connected = true;
          reply({ type: 'hello' });
        },
        onClose() {
          sessions.connectionLost();
        },
      });
    }
    socketController.connect();
  }

  return {
    connect,
    handlePayload,
  };
}
