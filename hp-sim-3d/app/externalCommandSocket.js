import { setSolverIterations } from './solver-iterations.js';
import { setPhysicsSubsteps } from './physics-substeps.js';
import { EncoderComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { setClosedLoopMotorFeatureFlags } from './closed-loop-flags.js';
import { setLineLayeringFeatureFlags } from './line-layering-flags.js';
import { SCENES, findMachine } from '../../machines/catalog.js';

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
  queueLimit = 5000,
} = {}) {
  const externalCommandQueue = [];
  let socketController = null;
  let recordingReady = null;
  let recordingError = null;
  let settingsError = null;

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

  // Tells the sender its motion did not run as sent, echoing its session id so a
  // bridge can fail the matching collection.
  function notifySender(type, reason, payload, extra = {}) {
    socketController?.send?.({ type, reason, session: payload?.session, ...extra });
  }

  // A live session counts motor angles from its own origin, which holds within
  // one remote system and origin epoch. The origin travels with the session's
  // first batch the simulator takes. Any later epoch change (reset, scene change,
  // file job) needs a new origin; unless the sender requested it, the session is
  // also invalidated and the sender is told.
  let originPending = false;
  let origin = null;
  let senderChangedWorld = false;

  // pushExternalCommands answers 'rejected' (sender is told), falsy/'deferred'
  // (buffered here until the simulator can take it) or anything else (accepted).
  function pushCommands(batch, payload = null) {
    if (!Array.isArray(batch) || batch.length === 0) {
      return;
    }
    const remote = getRemoteSystem();
    if (!originPending && origin && (remote !== origin.remote || remote?.originEpoch !== origin.epoch)) {
      originPending = true;
      if (!senderChangedWorld) {
        notifySender('motion_session_invalidated', 'world_or_ownership_changed', payload);
      }
    }
    const outgoing = originPending ? [{ type: 'Rebase reference' }, ...batch] : batch;
    const result = commands?.pushExternalCommands?.(outgoing);
    if (result === 'rejected') {
      notifySender('commands_rejected', 'file_job_owns_playback', payload, { count: batch.length });
      return;
    }
    senderChangedWorld = false;
    originPending = false;
    origin = null;
    if (!result || result === 'deferred') {
      const overflow = externalCommandQueue.length + outgoing.length - queueLimit;
      if (overflow > 0) {
        externalCommandQueue.splice(0, overflow);
      }
      externalCommandQueue.push(...outgoing);
      return;
    }
    origin = remote ? { remote, epoch: remote.originEpoch } : null;
    runtime?.resume?.();
  }

  // A Klipper API session runs whole or not at all: once refused, joined without its
  // start, or overtaken by an origin-epoch change (a file job, reset or scene change),
  // the rest of it is dropped through its end and the sender is told.
  let klipperApiSession = null;
  function klipperApiBridge(payload, { starting = false, ending = false } = {}) {
    const previous = klipperApiSession;
    klipperApiSession = ending ? null : previous;
    if (previous === 'rejected' && !starting) {
      return null;
    }
    const remote = getRemoteSystem();
    const sameEpoch = previous?.remote === remote && previous?.epoch === remote?.originEpoch;
    const bridge = (starting || sameEpoch) ? commands?.ensureExternalKlipperApiBridge?.() : null;
    if (!bridge) {
      klipperApiSession = ending ? null : 'rejected';
      let reason = 'file_job_owns_playback';
      if (!starting && !previous) reason = 'klipper_api_session_not_started';
      else if (!starting && !sameEpoch) reason = 'world_or_ownership_changed';
      notifySender('commands_rejected', reason, payload, { kind: 'klipper_api_session' });
      return null;
    }
    if (starting) {
      klipperApiSession = { remote, epoch: remote?.originEpoch };
    }
    return bridge;
  }

  function flushQueue() {
    if (externalCommandQueue.length === 0) {
      return;
    }
    const batch = externalCommandQueue.splice(0, externalCommandQueue.length);
    pushCommands(batch);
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

  function respondToEncoderRequest(requestId, axes) {
    const payload = {
      type: 'encoder_response',
      requestId,
      axes,
      anglesDeg: resolveEncoderAngles(axes),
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
    if (axes.length) recordEvent('encoder_response_sent', payload);
    socketController?.send?.(payload);
  }

  function handlePayload(payload) {
    if (!payload) {
      return;
    }
    // Clear the failed recording so a new collection can reconnect.
    const recorder = world.getResource('flightRecorder');
    if (payload.type === 'simulation_settings' && recorder?.error) {
      logger.warn('hp-sim-3d: clearing failed recording before simulator configuration:', recorder.error);
      recorder.disconnect();
    }
    if (payload.type !== 'encoder_request' || payload.axes?.length) {
      recordEvent('external_payload_received', payload);
    }
    if (payload.type === 'encoder_request') {
      if (payload.requestId != null && Array.isArray(payload.axes)) {
        if (recordingReady) recordingReady.then(() => respondToEncoderRequest(payload.requestId, payload.axes));
        else respondToEncoderRequest(payload.requestId, payload.axes);
      }
      return;
    }
    if (payload.type === 'simulation_settings') {
      const applySettings = () => {
        settingsError = null;
        // Scene loading and layering rebakes must finish before motor settings are applied.
        if (typeof payload.lineLayeringEnabled === 'boolean') {
          if (featureFlags) {
            const changed = featureFlags.lineLayeringEnabled !== payload.lineLayeringEnabled;
            if (featureFlags.setLineLayeringEnabledState(payload.lineLayeringEnabled) === false) {
              settingsError = 'Line Layering cannot change while Finish ASAP is active.';
              return;
            }
            // Layering changes the baked initial cable lengths, as with the UI toggle.
            if (changed) {
              senderChangedWorld = true;
              commands?.handleUserReset?.();
            }
          } else setLineLayeringFeatureFlags(world, payload.lineLayeringEnabled);
        }
        if (payload.solverIterations !== undefined) {
          try {
            if (featureFlags) featureFlags.setSolverIterationsState(payload.solverIterations);
            else setSolverIterations(world, payload.solverIterations);
          } catch (error) {
            settingsError = error.message;
            return;
          }
        }
        if (payload.physicsSubsteps !== undefined) {
          try {
            if (featureFlags) featureFlags.setPhysicsSubstepsState(payload.physicsSubsteps);
            else setPhysicsSubsteps(world, payload.physicsSubsteps);
            settingsError = null;
          } catch (error) {
            settingsError = error.message;
            return;
          }
        }
        if (typeof payload.closedLoopMotorsEnabled === 'boolean') {
          if (featureFlags) featureFlags.setClosedLoopMotorsEnabledState(payload.closedLoopMotorsEnabled);
          else setClosedLoopMotorFeatureFlags(world, payload.closedLoopMotorsEnabled);
        }
        recordEvent('simulation_settings_applied', payload);
      };
      if (payload.machineType) {
        recordingReady = Promise.resolve(recordingReady).then(async () => {
          const sourceKey = findMachine(payload.machineType)?.scene.split('/').pop();
          if (!sourceKey || !machines) throw new Error(`Unsupported simulator machine: ${payload.machineType}`);
          const current = machines.getMachines();
          if (current.length !== 1 || current[0].sourceKey !== sourceKey) {
            senderChangedWorld = true;
            await machines.removeAllMachines();
            if (!await machines.addCatalogMachine(sourceKey, { resetView: true })) {
              throw new Error(`Could not load simulator machine: ${sourceKey}`);
            }
          }
          applySettings();
        }).catch(error => { settingsError = error.message; });
      } else if (recordingReady) {
        recordingReady = recordingReady.then(applySettings);
      } else {
        applySettings();
      }
      if (payload.recordingUrl) {
        const recorder = world.getResource('flightRecorder');
        recordingReady = Promise.resolve(recordingReady).then(() => {
          if (!recorder) throw new Error('This simulator has no browser flight recorder');
          recorder.extendedReference = true;
          return recorder.ensureConnected(payload.recordingUrl);
        }).then(() => { recordingError = null; }).catch(error => {
          recordingError = error.message;
          logger.warn('hp-sim-3d: recording startup failed:', recordingError);
        });
      }
      return;
    }
    if (payload.type === 'reset') {
      const remote = getRemoteSystem();
      const epoch = remote?.originEpoch;
      commands?.handleUserReset?.();
      senderChangedWorld ||= getRemoteSystem() !== remote || getRemoteSystem()?.originEpoch !== epoch;
      return;
    }
    if (payload.type === 'pause') {
      runtime?.pause?.();
      return;
    }
    if (payload.type === 'resume') {
      runtime?.resume?.();
      return;
    }
    if (payload.type === 'set_speed_scale' && Number.isFinite(payload.value) && payload.value > 0) {
      commands?.applyTimeScaleChange?.(payload.value, { show: true });
      return;
    }
    if (payload.type === 'position_trace_mode') {
      const renderSystem = world.getResource('renderSystem');
      renderSystem?.setPositionTraceEnabled?.(Boolean(payload.enabled));
      renderSystem?.update?.(world, 0);
      inspectionTools?.updatePositionTraceToggleUI?.();
      return;
    }
    if (payload.type === 'klipper_api_session_start') {
      klipperApiBridge(payload, { starting: true })?.postMessage({
        type: 'api_motion_start',
        clockHz: payload.clock_hz,
      });
      return;
    }
    if (payload.type === 'klipper_api_stepper_batch' && payload.batch) {
      klipperApiBridge(payload)?.postMessage({
        type: 'api_motion_batch',
        batch: payload.batch,
      });
      return;
    }
    if (payload.type === 'klipper_api_trapq_batch' && payload.batch) {
      klipperApiBridge(payload)?.postMessage({
        type: 'api_motion_trapq_batch',
        batch: payload.batch,
      });
      return;
    }
    if (payload.type === 'klipper_api_session_end') {
      klipperApiBridge(payload, { ending: true })?.postMessage({ type: 'api_motion_finish' });
      return;
    }
    const batch = [];
    if (payload.type === 'command' && payload.command) {
      batch.push(payload.command);
    }
    if (Array.isArray(payload.commands)) {
      for (const command of payload.commands) {
        if (command) {
          batch.push(command);
        }
      }
    }
    pushCommands(batch, payload);
    if (typeof payload.reply === 'string' && payload.reply.trim().length > 0) {
      logger.info('hp-sim-3d: gcode reply', payload.reply.trim());
    }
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
        onPayload: handlePayload,
        onOpen() {
          flushQueue();
          originPending = true;
          klipperApiSession = null;
        },
      });
    }
    socketController.connect();
  }

  return {
    connect,
    flushQueue,
    handlePayload,
  };
}
