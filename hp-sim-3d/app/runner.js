import { RemoteSpoolSystem } from './remoteSpoolSystem.js';
import { InputSystem } from './hangprinter_input.js';
import { startSimulationClock } from './workerController.js';

const LINEAR_TICK_BUDGET_MS = 30;
const LINEAR_MAX_LAG_S = 0.25;
const ASAP_RENDER_STRIDE = 10;
const ASAP_SLICE_BUDGET_MS = 28;
const ASAP_INPUT_CHECK_MASK = 0x3f;
const ASAP_PAUSED_DELAY_MS = 12;
const PAUSED_POLL_DELAY_MS = 100;
const SPEED_UPDATE_PERIOD = 10;
// Below this fraction of the target, the target is out of reach and the UI shows "Max".
const MAX_SPEED_RATIO = 0.7;
const SIMULATION_PLAYBACK_RESOURCE = 'simulationPlayback';

const sanitizeTimeScale = (value, fallback) => (Number.isFinite(value) && value > 0 ? value : fallback);
const sanitizeRenderOverride = (value) =>
  value == null ? null : (!Number.isFinite(value) ? Number.POSITIVE_INFINITY : Math.max(1, Math.floor(value)));

export function runGame(world, internalSetupScene, options = {}) {
  const pauseBtn = document.getElementById('pauseBtn');
  const resetBtn = document.getElementById('resetBtn');
  const stepBtn = document.getElementById('stepBtn');
  const dtEl = document.getElementById('dt');
  const speedEl = document.getElementById('speed');
  const { initialTimeScale = 1.0, onTimeScaleChange, startClock = startSimulationClock } = options;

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
  let renderStrideBase = 1;
  let renderStrideOverride = null;
  let renderStride = 1;
  let rafHandle = null;
  let stopClock = null;
  let asapTimer = null;
  let idleTimer = null;
  let loopToken = 0;
  let asapError = null;
  let cachedRemoteSystem = null;

  const asapFinished = () => playbackMode !== 'asap' || Boolean(asapUntil?.());
  const getPauseState = () => world.getResource('pauseState');
  const getRenderSystem = () => world.getResource('renderSystem') || null;
  const shouldRunContinuously = () => !getPauseState()?.paused || doStep;
  const getRemoteSystem = () => {
    if (cachedRemoteSystem && world.systems.includes(cachedRemoteSystem)) return cachedRemoteSystem;
    cachedRemoteSystem = world.systems.find((system) => system instanceof RemoteSpoolSystem) || null;
    return cachedRemoteSystem;
  };
  const measurePerfBlock = (name, fn) => {
    const perf = world.getResource('performanceMonitor');
    return perf?.enabled && typeof perf.measureBlock === 'function' ? perf.measureBlock(name, fn) : fn();
  };

  const updatePauseButtonLabel = () => {
    const pauseState = getPauseState();
    if (pauseBtn && pauseState) {
      pauseBtn.textContent = !pauseState.paused ? 'Pause' : (hasStarted ? 'Resume' : 'Start');
    }
  };

  const updatePlaybackResource = () => {
    world.setResource(SIMULATION_PLAYBACK_RESOURCE, { mode: playbackMode, renderEveryNth: renderStride });
  };

  const recomputeRenderStride = () => {
    const next = renderStrideOverride ?? renderStrideBase;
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
    getRenderSystem()?.clearAnimationLoop?.();
    if (rafHandle != null) { cancelAnimationFrame(rafHandle); rafHandle = null; }
    if (asapTimer != null) { clearTimeout(asapTimer); asapTimer = null; }
    if (idleTimer != null) { clearTimeout(idleTimer); idleTimer = null; }
    loopToken += 1;
  };

  const renderOnce = () => {
    const renderSystem = getRenderSystem();
    if (document.hidden || !renderSystem || renderSystem.drawingSuspended) return;
    if (typeof renderSystem.requestRender === 'function') {
      measurePerfBlock('RenderSystem3D.requestRender', () => renderSystem.requestRender(world));
    } else {
      measurePerfBlock('RenderSystem3D.update', () => renderSystem.update?.(world, 0));
    }
  };

  const scheduleIdleCheck = () => {
    if (idleTimer != null) return;
    idleTimer = setTimeout(() => {
      idleTimer = null;
      updatePauseButtonLabel();
      if (shouldRunContinuously()) startActiveLoop();
      else scheduleIdleCheck();
    }, PAUSED_POLL_DELAY_MS);
  };

  const enterIdleMode = () => {
    renderOnce();
    scheduleIdleCheck();
  };

  const maybeRender = () => {
    const renderSystem = getRenderSystem();
    if (document.hidden) {
      renderSystem?.samplePositionTrace?.(world);
      return;
    }
    if (!renderSystem || renderSystem.drawingSuspended || renderStride === Number.POSITIVE_INFINITY) return;
    renderCounter += 1;
    if (renderStride > 1 && renderCounter < renderStride) return;
    renderCounter = 0;
    measurePerfBlock('RenderSystem3D.update', () => renderSystem.update?.(world, 0));
  };

  const showSpeed = (achieved) => {
    if (speedEl) speedEl.textContent = `${achieved} / ${atMaxSpeed ? 'Max' : `${+targetTimeScale.toPrecision(3)}x`}`;
  };

  const setAtMaxSpeed = (value) => {
    if (atMaxSpeed === value) return;
    atMaxSpeed = value;
    onTimeScaleChange?.(targetTimeScale);
  };

  const updateSpeedMeter = () => {
    if (!speedEl) return;
    if (!hasStarted || startTime <= 0) { showSpeed('–'); return; }
    const now = performance.now();
    const elapsed = (now - startTime) / 1000;
    if (elapsed >= 1) {
      achievedTimeScale = totalSim / elapsed;
      world.setResource('achievedTimeScale', achievedTimeScale);
      setAtMaxSpeed(achievedTimeScale < MAX_SPEED_RATIO * targetTimeScale);
      showSpeed(`${achievedTimeScale.toFixed(1)}x`);
      startTime = now;
      totalSim = 0;
    }
  };

  const advancePhysics = (dt) => {
    const generation = world.getResource('sceneGeneration');
    let clock = world.getResource('researchClock');
    if (!clock || clock.generation !== generation) clock = { generation, step: 0, time: 0 };
    world.update(dt);
    clock.step += 1;
    clock.time += dt;
    world.setResource('researchClock', clock);
    world.getResource('activePrintTrack')?.capture(clock.time);
    world.getResource('motorSound')?.sample(world, dt, { hum: playbackMode !== 'asap' });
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
        if (!pauseState?.paused || getRemoteSystem()?.hasMotionProducer()) {
          throw new Error(`Human intervention stopped bounded stepping after ${executed} steps`);
        }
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

  // Both checks always run: the remote check also applies worker backpressure.
  const stepReady = () => {
    const recorderReady = world.getResource('flightRecorder')?.readyForStep() !== false;
    const remoteReady = getRemoteSystem()?.readyForStep(world) !== false;
    return recorderReady && remoteReady;
  };

  const prepareTick = () => {
    updatePauseButtonLabel();
    const dt = world.getResource('dt');
    if (dtEl && dtEl.textContent === 'N/A') dtEl.textContent = `${(dt * 1000).toFixed(2)}ms`;
    return { dt, pauseState: getPauseState() };
  };

  const runLinearTick = (currentTime) => {
    const { dt, pauseState } = prepareTick();
    if (!pauseState) return;
    if (lastTime === 0) lastTime = currentTime;
    const frameSec = targetTimeScale * (currentTime - lastTime) / 1000;
    let simTimeProcessed = 0;

    if (frameSec >= dt) {
      lastTime = currentTime;
      accumulator = Math.min(accumulator + frameSec, Math.max(dt, targetTimeScale * LINEAR_MAX_LAG_S));
      const deadline = performance.now() + LINEAR_TICK_BUDGET_MS;
      let steps = 0;
      while (accumulator >= dt) {
        if (pauseState.paused && !doStep) { accumulator = 0; break; }
        if (!stepReady() || (steps++ > 0 && performance.now() >= deadline)) break;
        if (doStep) pauseState.paused = false;
        advancePhysics(dt);
        simTimeProcessed += dt;
        if (doStep) { pauseState.paused = true; doStep = false; break; }
        if (pauseState.paused) { accumulator = 0; break; }
        accumulator -= dt;
      }
    }

    totalSim += simTimeProcessed;
    if (++frameCounter % SPEED_UPDATE_PERIOD === 0) updateSpeedMeter();
  };

  const runAsapBatch = () => {
    const { dt, pauseState } = prepareTick();
    if (!pauseState) { maybeRender(); return ASAP_PAUSED_DELAY_MS; }

    let stepsRun = 0;
    const sliceDeadline = performance.now() + ASAP_SLICE_BUDGET_MS;
    const checkInput = typeof navigator?.scheduling?.isInputPending === 'function'
      ? () => navigator.scheduling.isInputPending()
      : null;

    while (true) {
      if ((pauseState.paused && !doStep) || asapFinished()) break;
      if (!stepReady()) {
        if (stepsRun > 0) break;
        return 0;
      }
      if (doStep) pauseState.paused = false;
      advancePhysics(dt);
      totalSim += dt;
      stepsRun += 1;
      if (doStep) { pauseState.paused = true; doStep = false; break; }
      if (asapFinished() || pauseState.paused) break;
      // Multiple machines can exhaust the time budget in just a few steps.
      if (performance.now() >= sliceDeadline || (checkInput && (stepsRun & ASAP_INPUT_CHECK_MASK) === 0 && checkInput())) {
        break;
      }
    }

    if (++frameCounter % SPEED_UPDATE_PERIOD === 0) updateSpeedMeter();
    maybeRender();
    if (asapFinished()) return null;
    return pauseState.paused && !doStep ? ASAP_PAUSED_DELAY_MS : 0;
  };

  const startLinearLoop = (token) => {
    const tick = (time) => {
      runLinearTick(time);
      if (token !== loopToken) return;
      maybeRender();
      if (!shouldRunContinuously()) { stopLoops(); enterIdleMode(); }
    };
    const fail = (error) => {
      if (token !== loopToken) return;
      console.error('hp-sim-3d: simulation step failed.', error);
      pauseSimulation();
    };
    stopClock = startClock((time) => { if (token === loopToken && document.hidden) tick(time); }, fail);

    const step = () => {
      if (token !== loopToken) return;
      // Use the same clock as reset, resume and background ticks. A renderer
      // timestamp behind lastTime would leave a running print stuck at zero.
      try { tick(performance.now()); } catch (error) { fail(error); return; }
      if (token !== loopToken) return;
      const renderSystem = getRenderSystem();
      if (!renderSystem || typeof renderSystem.setAnimationLoop === 'function') return;
      rafHandle = requestAnimationFrame(step);
    };

    const renderSystem = getRenderSystem();
    if (typeof renderSystem?.setAnimationLoop === 'function') renderSystem.setAnimationLoop(step);
    else rafHandle = requestAnimationFrame(step);
  };

  const asapChannel = new MessageChannel();
  const startAsapLoop = (token) => {
    const iterate = () => {
      asapTimer = null;
      if (token !== loopToken) return;
      let delay;
      try {
        delay = runAsapBatch();
      } catch (error) {
        asapError = error;
        stopLoops();
        enterIdleMode();
        return;
      }
      if (token !== loopToken) return;
      if (!shouldRunContinuously()) { stopLoops(); enterIdleMode(); return; }
      if (delay == null) return;
      if (delay > 0) asapTimer = setTimeout(iterate, delay);
      else asapChannel.port2.postMessage(token);
    };
    asapChannel.port1.onmessage = (event) => { if (event.data === token) iterate(); };
    iterate();
  };

  const startActiveLoop = () => {
    if (!shouldRunContinuously()) { enterIdleMode(); return; }
    if (playbackMode === 'asap') startAsapLoop(loopToken);
    else startLinearLoop(loopToken);
  };

  const resetGame = ({ autoPause = true, keepFollow = false } = {}) => {
    getRemoteSystem()?.streams.forEach((stream) => stream.cancelWorkerDrain());
    world.getResource('printReview')?.reset({ keepFollow });
    internalSetupScene();
    world.setResource('researchClock', { generation: world.getResource('sceneGeneration'), step: 0, time: 0 });
    for (const system of world.systems) {
      if (system instanceof InputSystem) system.reset?.();
    }
    lastTime = autoPause ? 0 : performance.now();
    startTime = lastTime;
    hasStarted = !autoPause;
    accumulator = 0;
    frameCounter = 0;
    renderCounter = 0;
    totalSim = 0;
    doStep = false;
    setAtMaxSpeed(false);
    showSpeed('–');
    const pauseState = getPauseState();
    if (pauseState) pauseState.paused = autoPause;
    updatePauseButtonLabel();
    stopLoops();
    if (shouldRunContinuously()) startActiveLoop();
    else enterIdleMode();
  };

  const setRenderEveryNth = (value) => {
    const sanitized = sanitizeRenderOverride(value);
    if (renderStrideOverride === sanitized) return;
    renderStrideOverride = sanitized;
    renderCounter = 0;
    recomputeRenderStride();
  };

  const setTimeScale = (scale) => {
    const clamped = sanitizeTimeScale(scale, targetTimeScale);
    if (Math.abs(clamped - targetTimeScale) < 1e-6) return;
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
    onTimeScaleChange?.(targetTimeScale);
  };

  const setAsapPlayback = (enabled, { until = null } = {}) => {
    asapError = null;
    asapUntil = enabled ? until : null;
    const normalized = enabled ? 'asap' : 'linear';
    if (normalized === playbackMode) return;
    playbackMode = normalized;
    renderStrideBase = enabled ? ASAP_RENDER_STRIDE : 1;
    lastTime = 0;
    accumulator = 0;
    renderCounter = 0;
    recomputeRenderStride();
    stopLoops();
    updatePlaybackResource();
    getRemoteSystem()?.syncPlaybackMode(world);
    startActiveLoop();
  };

  const takeAsapError = () => {
    const error = asapError;
    asapError = null;
    return error;
  };

  const resumeSimulation = () => {
    const pauseState = getPauseState();
    if (!pauseState?.paused) return;
    pauseState.paused = false;
    startTime = performance.now();
    lastTime = startTime;
    totalSim = 0;
    hasStarted = true;
    updatePauseButtonLabel();
    stopLoops();
    startActiveLoop();
  };

  const pauseSimulation = () => {
    const pauseState = getPauseState();
    if (!pauseState || pauseState.paused) return;
    pauseState.paused = true;
    updatePauseButtonLabel();
    stopLoops();
    enterIdleMode();
  };

  pauseBtn?.addEventListener('click', (e) => {
    e.preventDefault();
    const pauseState = getPauseState();
    if (!pauseState) return;
    if (pauseState.paused) resumeSimulation();
    else pauseSimulation();
  });
  resetBtn?.addEventListener('click', (e) => { e.preventDefault(); resetGame({ autoPause: true }); });
  stepBtn?.addEventListener('click', (e) => {
    e.preventDefault();
    if (getPauseState()?.paused) { doStep = true; stopLoops(); startActiveLoop(); }
  });
  document.addEventListener('visibilitychange', () => {
    if (!document.hidden && !shouldRunContinuously()) renderOnce();
  });

  recomputeRenderStride();
  resetGame({ autoPause: false });
  onTimeScaleChange?.(targetTimeScale);

  return {
    reset: resetGame,
    setTimeScale,
    getTimeScale: () => targetTimeScale,
    isAtMaxSpeed: () => atMaxSpeed,
    getAchievedTimeScale: () => achievedTimeScale,
    setRenderEveryNth,
    setAsapPlayback,
    takeAsapError,
    resume: resumeSimulation,
    pause: pauseSimulation,
    advanceFixedSteps,
  };
}
