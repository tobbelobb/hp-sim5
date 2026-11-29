import { dumpWorldState } from '../../src/js/cable_joints_3d/debugUtils.js';
import { RemoteSpoolSystem } from './remoteSpoolSystem.js';
import { InputSystem } from './hangprinter_input.js';
import { startSimulationClock } from './workerController.js';

const LINEAR_TICK_BUDGET_MS = 30;
const LINEAR_MAX_LAG_S = 0.25;
const ASAP_RENDER_STRIDE = 10;
const ASAP_SLICE_BUDGET_MS = 28;
const ASAP_MIN_STEPS_PER_SLICE = 64;
const ASAP_INPUT_CHECK_MASK = 0x3f;
const ASAP_PAUSED_DELAY_MS = 12;
const PAUSED_POLL_DELAY_MS = 100;
const SPEED_UPDATE_PERIOD = 10;
// Below this fraction of the target, the target is out of reach and the UI shows "Max".
const MAX_SPEED_RATIO = 0.7;
const SIMULATION_PLAYBACK_RESOURCE = 'simulationPlayback';

export function runGame(world, internalSetupScene, options = {}) {
  const pauseBtn = document.getElementById('pauseBtn');
  const resetBtn = document.getElementById('resetBtn');
  const stepBtn = document.getElementById('stepBtn');
  const dumpBtn = document.getElementById('dumpBtn');
  const dtEl = document.getElementById('dt');
  const speedEl = document.getElementById('speed');

  const {
    initialTimeScale = 1.0,
    onTimeScaleChange,
    startClock = startSimulationClock,
  } = options;

  function sanitizeTimeScale(value, fallback) {
    if (!Number.isFinite(value) || value <= 0) {
      return fallback;
    }
    return value;
  }

  function sanitizeRenderOverride(value) {
    if (value == null) {
      return null;
    }
    if (!Number.isFinite(value)) {
      return Number.POSITIVE_INFINITY;
    }
    return Math.max(1, Math.floor(value));
  }

  const getPauseState = () => world.getResource('pauseState');
  const getRenderSystem = () => world.getResource('renderSystem') || null;
  const measurePerfBlock = (name, fn) => {
    const perf = world.getResource('performanceMonitor');
    if (perf?.enabled && typeof perf.measureBlock === 'function') {
      return perf.measureBlock(name, fn);
    }
    return fn();
  };

  const updatePauseButtonLabel = () => {
    const pauseState = getPauseState();
    if (!pauseBtn || !pauseState) {
      return;
    }
    if (!pauseState.paused) {
      pauseBtn.textContent = 'Pause';
    } else {
      pauseBtn.textContent = hasStarted ? 'Resume' : 'Start';
    }
  };

  const updatePlaybackResource = () => {
    world.setResource(SIMULATION_PLAYBACK_RESOURCE, {
      mode: playbackMode,
      renderEveryNth: renderStride,
    });
  };

  const recomputeRenderStride = () => {
    const base = renderStrideBase;
    const next = renderStrideOverride != null ? renderStrideOverride : base;
    const normalized = Number.isFinite(next) ? Math.max(1, Math.floor(next)) : Number.POSITIVE_INFINITY;
    if (renderStride !== normalized) {
      renderStride = normalized;
      renderCounter = 0;
    }
    updatePlaybackResource();
  };

  const stopLoops = () => {
    stopClock?.();
    stopClock = null;
    const renderSystem = getRenderSystem();
    if (renderSystem && typeof renderSystem.clearAnimationLoop === 'function') {
      renderSystem.clearAnimationLoop();
    }
    if (rafHandle != null) {
      cancelAnimationFrame(rafHandle);
      rafHandle = null;
    }
    if (asapTimer != null) {
      clearTimeout(asapTimer);
      asapTimer = null;
    }
    if (idleTimer != null) {
      clearTimeout(idleTimer);
      idleTimer = null;
    }
    loopToken += 1;
  };

  const shouldRunContinuously = () => {
    const pauseState = getPauseState();
    return !pauseState || !pauseState.paused || doStep;
  };

  const renderOnce = () => {
    const renderSystem = getRenderSystem();
    if (document.hidden || !renderSystem || renderSystem.drawingSuspended) {
      return;
    }

    if (typeof renderSystem.requestRender === 'function') {
      measurePerfBlock('RenderSystem3D.requestRender', () => {
        renderSystem.requestRender(world);
      });
      return;
    }

    measurePerfBlock('RenderSystem3D.update', () => {
      renderSystem.update?.(world, 0);
    });
  };

  const scheduleIdleCheck = () => {
    if (idleTimer != null) {
      return;
    }
    idleTimer = setTimeout(() => {
      idleTimer = null;
      updatePauseButtonLabel();
      if (shouldRunContinuously()) {
        startActiveLoop();
        return;
      }
      scheduleIdleCheck();
    }, PAUSED_POLL_DELAY_MS);
  };

  const enterIdleMode = () => {
    renderOnce();
    scheduleIdleCheck();
  };

  const setPlaybackMode = (mode) => {
    const normalized = mode === 'asap' ? 'asap' : 'linear';
    if (normalized === playbackMode) {
      return false;
    }
    playbackMode = normalized;
    renderStrideBase = playbackMode === 'asap' ? ASAP_RENDER_STRIDE : 1;
    lastTime = 0;
    accumulator = 0;
    renderCounter = 0;
    recomputeRenderStride();
    stopLoops();
    updatePlaybackResource();
    getRemoteSystem()?.syncPlaybackMode(world);
    return true;
  };

  const maybeRender = () => {
    const renderSystem = getRenderSystem();
    if (document.hidden) {
      renderSystem?.samplePositionTrace?.(world);
      return;
    }
    if (!renderSystem || renderSystem.drawingSuspended) {
      return;
    }
    if (renderStride === Number.POSITIVE_INFINITY) {
      return;
    }
    renderCounter += 1;
    if (renderStride > 1 && renderCounter < renderStride) {
      return;
    }
    renderCounter = 0;
    measurePerfBlock('RenderSystem3D.update', () => {
      renderSystem.update?.(world, 0);
    });
  };

  // Achieved speed next to the target speed it is trying to reach.
  const showSpeed = (achieved) => {
    const target = atMaxSpeed ? 'Max' : `${+targetTimeScale.toPrecision(3)}x`;
    if (speedEl) speedEl.textContent = `${achieved} / ${target}`;
  };

  const setAtMaxSpeed = (value) => {
    if (atMaxSpeed === value) return;
    atMaxSpeed = value;
    onTimeScaleChange?.(targetTimeScale);
  };

  const updateSpeedMeter = () => {
    if (!speedEl) {
      return;
    }
    if (!hasStarted || startTime <= 0) {
      showSpeed('–');
      return;
    }
    // Achieved speed over roughly the last second, so it follows speed changes.
    const now = performance.now();
    const elapsed = (now - startTime) / 1000;
    if (elapsed >= 1) {
      achievedTimeScale = totalSim / elapsed;
      // Command queues are sized from this, so an unreachable target cannot flood them.
      world.setResource('achievedTimeScale', achievedTimeScale);
      setAtMaxSpeed(achievedTimeScale < MAX_SPEED_RATIO * targetTimeScale);
      showSpeed(`${achievedTimeScale.toFixed(1)}x`);
      startTime = now;
      totalSim = 0;
    }
  };

  let cachedRemoteSystem = null;
  const getRemoteSystem = () => {
    if (cachedRemoteSystem && world.systems.includes(cachedRemoteSystem)) {
      return cachedRemoteSystem;
    }
    cachedRemoteSystem = world.systems.find((system) => system instanceof RemoteSpoolSystem) || null;
    return cachedRemoteSystem;
  };

  const advancePhysics = (dt) => {
    const generation = world.getResource('sceneGeneration');
    let clock = world.getResource('researchClock');
    if (!clock || clock.generation !== generation) clock = { generation, step: 0, time: 0 };
    world.update(dt);
    clock.step += 1;
    clock.time += dt;
    world.setResource('researchClock', clock);
    // The spool system dequeues commands before physics and its diagnostics run.
    getRemoteSystem()?.afterPhysicsStep();
  };

  const advanceFixedSteps = async (steps) => {
    if (!Number.isInteger(steps) || steps < 1 || steps > 10000) throw new Error('steps must be in [1, 10000]');
    if (!getPauseState()?.paused) throw new Error('Pause before bounded stepping');
    if (getRemoteSystem()?.hasMotionProducer()) throw new Error('Finish the active worker before bounded stepping');
    stopLoops();
    doStep = false;
    let executed = 0;
    try {
      while (executed < steps) {
        const recorder = world.getResource('flightRecorder');
        if (recorder?.readyForStep() === false) {
          const deadline = performance.now() + 5000;
          while (recorder.readyForStep() === false) {
            if (performance.now() > deadline) throw new Error('Flight recorder did not acknowledge samples');
            await new Promise((resolve) => setTimeout(resolve, 5));
          }
        }
        const pauseState = getPauseState();
        if (!pauseState?.paused || getRemoteSystem()?.hasMotionProducer()) throw new Error(`Human intervention stopped bounded stepping after ${executed} steps`);
        pauseState.paused = false;
        try { advancePhysics(world.getResource('dt')); } finally { pauseState.paused = true; }
        executed += 1;
      }
      return { steps_executed: executed };
    } finally {
      stopLoops();
      if (getPauseState()) getPauseState().paused = true;
      enterIdleMode();
    }
  };

  // File-job workers supply every step (including intentional idle intervals)
  // until they finish, so physics waits for missing data instead of treating a
  // late worker as an idle machine. Live external and interactive sources have
  // no file-job worker gate and keep stepping with an empty queue.
  // Both checks always run: the remote check also applies worker backpressure.
  const stepReady = () => {
    const recorderReady = world.getResource('flightRecorder')?.readyForStep() !== false;
    const remoteReady = getRemoteSystem()?.readyForStep(world) !== false;
    return recorderReady && remoteReady;
  };

  const runLinearTick = (currentTime) => {
    updatePauseButtonLabel();
    const dt = world.getResource('dt');
    if (dtEl && dtEl.textContent === 'N/A') {
      dtEl.textContent = `${(dt * 1000).toFixed(2)}ms`;
    }
    const pauseState = getPauseState();
    if (!pauseState) {
      return;
    }
    if (lastTime === 0) {
      lastTime = currentTime;
    }
    const speedScale = targetTimeScale;
    const frameSec = speedScale * (currentTime - lastTime) / 1000;
    let simTimeProcessed = 0;

    if (frameSec >= dt) {
      lastTime = currentTime;
      // Catch up on at most LINEAR_MAX_LAG_S of wall time, and stop stepping
      // when the tick's time budget is spent so frames keep coming.
      accumulator = Math.min(accumulator + frameSec, Math.max(dt, speedScale * LINEAR_MAX_LAG_S));
      const deadline = performance.now() + LINEAR_TICK_BUDGET_MS;
      let steps = 0;
      while (accumulator >= dt) {
        if (pauseState.paused && !doStep) {
          accumulator = 0;
          break;
        }
        if (!stepReady()) {
          break;
        }
        if (steps++ > 0 && performance.now() >= deadline) {
          break;
        }
        if (doStep) {
          pauseState.paused = false;
        }
        advancePhysics(dt);
        simTimeProcessed += dt;
        if (doStep) {
          pauseState.paused = true;
          doStep = false;
          break;
        }
        if (pauseState.paused) {
          accumulator = 0;
          break;
        }
        accumulator -= dt;
      }
    }

    totalSim += simTimeProcessed;
    frameCounter += 1;
    if (frameCounter % SPEED_UPDATE_PERIOD === 0) {
      updateSpeedMeter();
    }
  };

  const runAsapBatch = () => {
    updatePauseButtonLabel();
    const dt = world.getResource('dt');
    if (dtEl && dtEl.textContent === 'N/A') {
      dtEl.textContent = `${(dt * 1000).toFixed(2)}ms`;
    }
    const pauseState = getPauseState();
    if (!pauseState) {
      maybeRender();
      return ASAP_PAUSED_DELAY_MS;
    }

    let stepsRun = 0;
    const sliceDeadline = performance.now() + ASAP_SLICE_BUDGET_MS;
    const checkInput = typeof navigator !== 'undefined'
      && navigator !== null
      && navigator.scheduling
      && typeof navigator.scheduling.isInputPending === 'function'
      ? () => navigator.scheduling.isInputPending()
      : null;

    while (true) {
      if (pauseState.paused && !doStep) {
        break;
      }
      if (asapFinished()) {
        break;
      }
      if (!stepReady()) {
        if (stepsRun > 0) {
          break;
        }
        // Poll again right after pending recorder acknowledgements or worker commands arrive.
        return 0;
      }
      if (doStep) {
        pauseState.paused = false;
      }
      advancePhysics(dt);
      totalSim += dt;
      stepsRun += 1;
      if (doStep) {
        pauseState.paused = true;
        doStep = false;
        break;
      }
      if (asapFinished()) {
        break;
      }
      if (pauseState.paused) {
        break;
      }
      if (stepsRun >= ASAP_MIN_STEPS_PER_SLICE) {
        if (performance.now() >= sliceDeadline) {
          break;
        }
        if (checkInput && (stepsRun & ASAP_INPUT_CHECK_MASK) === 0 && checkInput()) {
          break;
        }
      }
    }

    frameCounter += 1;
    if (frameCounter % SPEED_UPDATE_PERIOD === 0) {
      updateSpeedMeter();
    }
    maybeRender();

    if (asapFinished()) {
      return null;
    }
    if (pauseState.paused && !doStep) {
      return ASAP_PAUSED_DELAY_MS;
    }
    return 0;
  };

  // Visible tabs step physics inside animation frames, so every drawn frame
  // shows the same amount of motion. Hidden tabs get no frames; the worker
  // clock steps physics there instead.
  const startLinearLoop = (token) => {
    const tick = (time) => {
      runLinearTick(time);
      if (token !== loopToken) return;
      maybeRender();
      if (!shouldRunContinuously()) {
        stopLoops();
        enterIdleMode();
      }
    };

    // A failed step pauses playback, so Resume starts a fresh loop.
    const fail = (error) => {
      if (token !== loopToken) return;
      console.error('hp-sim-3d: simulation step failed.', error);
      pauseSimulation();
    };

    stopClock = startClock((time) => {
      if (token === loopToken && document.hidden) tick(time);
    }, fail);

    const step = (time) => {
      if (token !== loopToken) {
        return;
      }
      try {
        tick(time);
      } catch (error) {
        fail(error);
        return;
      }
      if (token !== loopToken) {
        return;
      }
      const renderSystem = getRenderSystem();
      if (!renderSystem || typeof renderSystem.setAnimationLoop === 'function') {
        return;
      }
      rafHandle = requestAnimationFrame(step);
    };

    const renderSystem = getRenderSystem();
    if (renderSystem && typeof renderSystem.setAnimationLoop === 'function') {
      renderSystem.setAnimationLoop(step);
      return;
    }
    rafHandle = requestAnimationFrame(step);
  };

  // Posted messages yield to input and workers without the window timer clamp.
  // They continue in hidden tabs, but cannot prevent browser freezing/discarding.
  const asapChannel = new MessageChannel();
  const startAsapLoop = (token) => {
    const iterate = () => {
      asapTimer = null;
      if (token !== loopToken) {
        return;
      }
      let delay;
      try {
        delay = runAsapBatch();
      } catch (error) {
        asapError = error;
        stopLoops();
        enterIdleMode();
        return;
      }
      if (token !== loopToken) {
        return;
      }
      if (!shouldRunContinuously()) {
        stopLoops();
        enterIdleMode();
        return;
      }
      if (delay == null) {
        return;
      }
      if (delay > 0) {
        asapTimer = setTimeout(iterate, delay);
      } else {
        asapChannel.port2.postMessage(token);
      }
    };
    asapChannel.port1.onmessage = (event) => {
      if (event.data === token) {
        iterate();
      }
    };
    iterate();
  };

  const startActiveLoop = () => {
    if (!shouldRunContinuously()) {
      enterIdleMode();
      return;
    }
    const currentToken = loopToken;
    if (playbackMode === 'asap') {
      startAsapLoop(currentToken);
    } else {
      startLinearLoop(currentToken);
    }
  };

  const resetGame = ({ autoPause = true } = {}) => {
    getRemoteSystem()?.streams.forEach((stream) => stream.cancelWorkerDrain());
    internalSetupScene();
    world.setResource('researchClock', { generation: world.getResource('sceneGeneration'), step: 0, time: 0 });
    for (const system of world.systems) {
      if (system instanceof InputSystem && typeof system.reset === 'function') {
        system.reset();
      }
    }
    lastTime = 0;
    accumulator = 0;
    frameCounter = 0;
    renderCounter = 0;
    setAtMaxSpeed(false);
    showSpeed('–');
    totalSim = 0;
    const pauseState = getPauseState();
    if (autoPause) {
      startTime = 0;
      hasStarted = false;
      if (pauseState) {
        pauseState.paused = true;
      }
    } else {
      startTime = performance.now();
      hasStarted = true;
      if (pauseState) {
        pauseState.paused = false;
      }
      lastTime = performance.now();
    }
    doStep = false;
    updatePauseButtonLabel();
    stopLoops();
    if (shouldRunContinuously()) {
      startActiveLoop();
    } else {
      enterIdleMode();
    }
  };

  const setRenderEveryNth = (value) => {
    const sanitized = sanitizeRenderOverride(value);
    if (renderStrideOverride === sanitized) {
      return;
    }
    renderStrideOverride = sanitized;
    renderCounter = 0;
    recomputeRenderStride();
  };

  const setTimeScale = (scale) => {
    const clamped = sanitizeTimeScale(scale, targetTimeScale);
    if (Math.abs(clamped - targetTimeScale) < 1e-6) {
      return;
    }
    targetTimeScale = clamped;
    atMaxSpeed = false;
    world.setResource('timeScale', targetTimeScale);
    lastTime = 0;
    accumulator = 0;
    frameCounter = 0;
    renderCounter = 0;
    totalSim = 0;
    showSpeed('–');
    const pauseState = getPauseState();
    startTime = pauseState && !pauseState.paused ? performance.now() : 0;
    if (typeof onTimeScaleChange === 'function') {
      onTimeScaleChange(targetTimeScale);
    }
  };

  // ASAP playback steps in time-budgeted batches, independent of frames.
  // A batch that throws stops the loop; takeAsapError() reports it once.
  // `until` latches the end of the job ASAP finishes, so ASAP stops on that
  // job's final step even if a new source queues motion right after it.
  const setAsapPlayback = (enabled, { until = null } = {}) => {
    asapError = null;
    asapUntil = enabled ? until : null;
    if (setPlaybackMode(enabled ? 'asap' : 'linear')) {
      startActiveLoop();
    }
  };
  const takeAsapError = () => {
    const error = asapError;
    asapError = null;
    return error;
  };

  const getTimeScale = () => targetTimeScale;
  const isAtMaxSpeed = () => atMaxSpeed;
  const getAchievedTimeScale = () => achievedTimeScale;

  const resumeSimulation = () => {
    const pauseState = getPauseState();
    if (!pauseState || !pauseState.paused) {
      return;
    }
    pauseState.paused = false;
    startTime = performance.now();
    totalSim = 0;
    hasStarted = true;
    lastTime = performance.now();
    updatePauseButtonLabel();
    stopLoops();
    startActiveLoop();
  };

  const pauseSimulation = () => {
    const pauseState = getPauseState();
    if (!pauseState || pauseState.paused) {
      return;
    }
    pauseState.paused = true;
    updatePauseButtonLabel();
    stopLoops();
    enterIdleMode();
  };

  if (pauseBtn) {
    pauseBtn.addEventListener('click', (event) => {
      event.preventDefault();
      const pauseState = getPauseState();
      if (!pauseState) {
        return;
      }
      if (pauseState.paused) {
        resumeSimulation();
        return;
      }
      pauseSimulation();
    });
  }

  if (resetBtn) {
    resetBtn.addEventListener('click', (event) => {
      event.preventDefault();
      resetGame({ autoPause: true });
    });
  }

  if (stepBtn) {
    stepBtn.addEventListener('click', (event) => {
      event.preventDefault();
      const pauseState = getPauseState();
      if (pauseState && pauseState.paused) {
        doStep = true;
        stopLoops();
        startActiveLoop();
      }
    });
  }

  if (dumpBtn) {
    dumpBtn.addEventListener('click', (event) => {
      event.preventDefault();
      console.log(dumpWorldState(world));
    });
  }

  let targetTimeScale = sanitizeTimeScale(initialTimeScale, 1.0);
  world.setResource('timeScale', targetTimeScale);

  let lastTime = 0;
  let accumulator = 0.0;
  let doStep = false;
  let frameCounter = 0;
  let renderCounter = 0;
  let startTime = 0;
  let totalSim = 0;
  let achievedTimeScale = null;
  let atMaxSpeed = false;
  let hasStarted = false;
  let playbackMode = 'linear';
  let asapUntil = null;
  const asapFinished = () => playbackMode !== 'asap' || Boolean(asapUntil?.());
  let renderStrideBase = 1;
  let renderStrideOverride = null;
  let renderStride = 1;
  let rafHandle = null;
  let stopClock = null;
  let asapTimer = null;
  let idleTimer = null;
  let loopToken = 0;
  let asapError = null;

  document.addEventListener('visibilitychange', () => {
    if (!document.hidden && !shouldRunContinuously()) renderOnce();
  });

  recomputeRenderStride();
  resetGame({ autoPause: false });
  if (typeof onTimeScaleChange === 'function') {
    onTimeScaleChange(targetTimeScale);
  }

  return {
    reset: resetGame,
    setTimeScale,
    getTimeScale,
    isAtMaxSpeed,
    getAchievedTimeScale,
    setRenderEveryNth,
    setAsapPlayback,
    takeAsapError,
    resume: resumeSimulation,
    pause: pauseSimulation,
    advanceFixedSteps,
  };
}
