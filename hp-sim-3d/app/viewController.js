import { DEFAULT_VIEW_SCALE } from './appState.js';
import { InputSystem, getViewPlaneMetrics, computeViewPlaneShift } from './hangprinter_input.js';
import {
  OPENING_AZIMUTH, OPENING_POLAR, WORK_POLAR, fitCamera, installationPoints, interpolateCamera, moveDuration, workPoints,
} from './cameraShots.js';

export const MIN_VIEW_SCALE = 0.01;
export const MAX_VIEW_SCALE = 200;
export const ZOOM_FACTOR = 1.2;
export const ZOOM_EPSILON = 1e-3;
const ZOOM_STEP_MS = 130;
// Trackpads already deliver a smooth stream of small steps.
const SMOOTH_WHEEL_PX = 40;

export function clampViewScale(value, min = MIN_VIEW_SCALE, max = MAX_VIEW_SCALE) {
  return Math.min(Math.max(value, min), max);
}

const WELCOME_DISMISSED_KEY = 'hp-sim-3d.welcomeDismissed';
const DOUBLE_TAP_MAX_DELAY_MS = 320;
const DOUBLE_TAP_MAX_DURATION_MS = 280;
const DOUBLE_TAP_MAX_DISTANCE_PX = 24;
const DOUBLE_TAP_MAX_MOVEMENT_PX = 18;

function matchesTapSequence(previousTap, clientX, clientY, nowMs, maxDelayMs, maxDistancePx) {
  return Boolean(previousTap)
    && nowMs - previousTap.timeMs <= maxDelayMs
    && Math.hypot(clientX - previousTap.clientX, clientY - previousTap.clientY) <= maxDistancePx;
}

export function createTapRecord(clientX, clientY, timeMs) {
  return { clientX, clientY, timeMs };
}

export function resolveNavigationCursorZoomAnchor(anchor, navigationCursorActive) {
  return navigationCursorActive ? null : anchor;
}

export function shouldHideNavigationCursorOnClick({ navigationCursorActive, clickDetail }) {
  return Boolean(navigationCursorActive) && Number.isFinite(clickDetail) && clickDetail >= 3;
}

export function resolveTouchNavigationCursorTapAction({
  navigationCursorActive,
  lastCanvasTap,
  lastNavigationCursorTap,
  clientX,
  clientY,
  nowMs,
  movementPx,
  durationMs,
  maxDelayMs,
  maxDistancePx,
  maxMovementPx,
  maxDurationMs,
}) {
  if (![clientX, clientY, nowMs, movementPx, durationMs].every(Number.isFinite)) return 'ignore';
  if (movementPx > maxMovementPx || durationMs > maxDurationMs) return 'ignore';
  if (navigationCursorActive && matchesTapSequence(lastNavigationCursorTap, clientX, clientY, nowMs, maxDelayMs, maxDistancePx)) {
    return 'hide';
  }
  return matchesTapSequence(lastCanvasTap, clientX, clientY, nowMs, maxDelayMs, maxDistancePx) ? 'focus' : 'remember';
}

export function createViewController({
  document,
  window,
  world,
  state,
  dom,
  runtime,
  machines,
  machineMenu,
  inspectionTools,
} = {}) {
  const supportsMatchMedia = typeof window.matchMedia === 'function';
  const mobileLayoutQuery = supportsMatchMedia ? window.matchMedia('(max-width: 600px)') : null;
  const smallScreenQuery = supportsMatchMedia ? window.matchMedia('(max-width: 600px), (max-height: 500px)') : null;
  const reducedMotion = supportsMatchMedia ? window.matchMedia('(prefers-reduced-motion: reduce)') : null;
  const isMobileLayout = () => (mobileLayoutQuery ? mobileLayoutQuery.matches : window.innerWidth <= 600);
  const isSmallScreen = () => (smallScreenQuery ? smallScreenQuery.matches : isMobileLayout());

  let secondaryControlsUserPreference = null;
  let secondaryControlsAutoActive = false;
  let secondaryControlsPreferenceBeforeSuppression;
  let qualityDetailsExpanded = false;
  let viewListenerSystem = null;
  // Once the user frames something, the app leaves the camera alone until
  // they ask for the whole installation again or load another machine.
  let userFramed = false;
  let cameraMove = null;
  // What the app framed last, to compose again when the window changes shape.
  let recompose = null;
  let composedSize = '';
  const touchTapStarts = new Map();
  const activeCanvasTouchPointers = new Set();
  let touchGestureHadMultiplePointers = false;
  let lastCanvasTap = null;
  let lastNavigationCursorTouchTap = null;
  let lastTouchNavigationCursorFocusMs = Number.NEGATIVE_INFINITY;

  const getInputSystem = () => world.systems.find((sys) => sys instanceof InputSystem) || null;
  const currentViewTransform = () => ({
    scaleMultiplier: state.view.scale,
    offsetX: state.view.offsetX,
    offsetY: state.view.offsetY,
    offsetZ: state.view.offsetZ,
  });

  function setButtonDisabled(button, disabled) {
    if (!button) return;
    button.disabled = Boolean(disabled);
    button.toggleAttribute('aria-disabled', button.disabled);
  }

  const computeSecondaryControlsDesired = () => secondaryControlsUserPreference ?? secondaryControlsAutoActive;

  function applySecondaryControlsVisibility() {
    const shouldShow = computeSecondaryControlsDesired();
    dom.secondaryControls?.classList.toggle('sim-hidden', !shouldShow);
    if (dom.secondaryToggleBtn) {
      dom.secondaryToggleBtn.setAttribute('aria-expanded', String(shouldShow));
      const baseTitle = shouldShow ? 'Hide simulation controls' : 'Show simulation controls';
      dom.secondaryToggleBtn.title = secondaryControlsUserPreference !== null ? `${baseTitle} (Alt-click to reset)` : baseTitle;
    }
  }

  function syncSecondaryControlsSuppression() {
    if (qualityDetailsExpanded && isMobileLayout()) {
      if (secondaryControlsPreferenceBeforeSuppression === undefined) {
        secondaryControlsPreferenceBeforeSuppression = secondaryControlsUserPreference;
      }
      secondaryControlsUserPreference = false;
    } else if (secondaryControlsPreferenceBeforeSuppression !== undefined) {
      secondaryControlsUserPreference = secondaryControlsPreferenceBeforeSuppression;
      secondaryControlsPreferenceBeforeSuppression = undefined;
    } else {
      return;
    }
    applySecondaryControlsVisibility();
  }

  function setQualityDetailsExpanded(expanded) {
    qualityDetailsExpanded = Boolean(expanded);
    syncSecondaryControlsSuppression();
  }

  function dismissWelcomeHint() {
    dom.welcomeHint?.classList.add('sim-hidden');
    try { window.localStorage.setItem(WELCOME_DISMISSED_KEY, '1'); } catch {}
  }

  function updatePrintingState() {
    dom.simButtons?.classList.toggle('is-printing', Boolean(state.printActive));
    if (dom.printBtn) dom.printBtn.disabled = state.printActive;
    if (dom.printToggle) dom.printToggle.disabled = state.printActive;
    secondaryControlsAutoActive = machines.getMachines().length > 0 && !isSmallScreen();
    applySecondaryControlsVisibility();
    if (state.printActive) dismissWelcomeHint();
  }

  function updateQualityToggleLabel() {
    if (dom.qualityToggleLabel) {
      dom.qualityToggleLabel.textContent = isMobileLayout() ? 'Live QC' : 'Live Quality Checks';
    }
  }

  function setSpeedButtonsEnabled(enabled) {
    setButtonDisabled(dom.speedSlowerBtn, !enabled);
    setButtonDisabled(dom.speedFasterBtn, !enabled);
  }

  function updateZoomButtonState() {
    const allowZoom = runtime.isStageReady() && machines.getMachines().length > 0;
    setButtonDisabled(dom.zoomInBtn, !allowZoom || state.view.scale >= MAX_VIEW_SCALE - ZOOM_EPSILON);
    setButtonDisabled(dom.zoomOutBtn, !allowZoom || state.view.scale <= MIN_VIEW_SCALE + ZOOM_EPSILON);
  }

  function syncRenderSystem(viewState, { clearExtrusions = false } = {}) {
    const renderSystem = world.getResource('renderSystem');
    if (typeof renderSystem?.setViewTransform !== 'function') return;
    renderSystem.setViewTransform(viewState);
    renderSystem.setNavigationCursorVisible?.(state.navigationCursorActive);
    inspectionTools?.syncToRenderSystem?.({ force: true });
    if (clearExtrusions) {
      // Camera changes do not invalidate world-space deposits.
      if (!renderSystem.workshop && !renderSystem.replayWorld) renderSystem.clearExtrusions?.();
    }
  }

  function applyViewStateFromController(partial = {}, options = {}) {
    if (machines.getMachines().length === 0) {
      updateZoomButtonState();
      return;
    }
    if (typeof partial.scale === 'number') state.view.scale = clampViewScale(partial.scale);
    if (typeof partial.offsetX === 'number') state.view.offsetX = partial.offsetX;
    if (typeof partial.offsetY === 'number') state.view.offsetY = partial.offsetY;
    if (typeof partial.offsetZ === 'number') state.view.offsetZ = partial.offsetZ;
    const transform = currentViewTransform();
    getInputSystem()?.setViewTransform?.(transform);
    syncRenderSystem(transform, options);
    updateZoomButtonState();
  }

  function currentCamera() {
    const r = world.getResource('renderSystem');
    return {
      scale: state.view.scale, offsetX: state.view.offsetX, offsetY: state.view.offsetY, offsetZ: state.view.offsetZ,
      azimuth: r?.orbitAzimuth ?? OPENING_AZIMUTH, polar: r?.orbitPolar ?? WORK_POLAR,
    };
  }

  function placeCamera(camera) {
    const r = world.getResource('renderSystem');
    if (r) {
      r.orbitAzimuth = camera.azimuth;
      r.orbitPolar = camera.polar;
    }
    applyViewStateFromController(camera);
  }

  function stopCameraMove() {
    cameraMove = null;
    const r = world.getResource('renderSystem');
    if (r) r.cameraMove = null;
  }

  // Travel to a framing so the viewer keeps their bearings. Any camera input
  // takes over at once from wherever the move has got to.
  function moveCamera(goal, { duration = null, ease = t => t * t * (3 - 2 * t) } = {}) {
    if (machines.getMachines().length === 0) return;
    const r = world.getResource('renderSystem');
    const from = currentCamera();
    const to = { ...from, ...goal };
    to.scale = clampViewScale(to.scale);
    stopCameraMove();
    if (!r || r.drawingSuspended || document.hidden || reducedMotion?.matches) {
      placeCamera(to);
      return;
    }
    const move = { from, to, start: performance.now(), duration: duration ?? moveDuration(from, to, r._baseCameraDistance) };
    cameraMove = move;
    r.cameraMove = () => {
      const t = Math.min(1, (performance.now() - move.start) / move.duration);
      placeCamera(t < 1 ? interpolateCamera(move.from, move.to, ease(t)) : move.to);
      if (t >= 1) stopCameraMove();
    };
    r.requestRender();
  }

  function takeCamera() {
    userFramed = true;
    stopCameraMove();
  }

  function frame(points, heading, margin, pivot) {
    const r = world.getResource('renderSystem');
    if (!r?.camera || !points.length) return null;
    // Compose around the control panel, not underneath it.
    const width = Math.max(1, dom.canvas?.clientWidth || 1);
    composedSize = `${width}x${Math.max(1, dom.canvas?.clientHeight || 1)}`;
    const panel = dom.secondaryControls && !dom.secondaryControls.classList.contains('sim-hidden')
      ? 2 * (dom.secondaryControls.offsetWidth || 0) / width : 0;
    const shot = fitCamera(points, {
      ...heading, pivot, fov: r.camera.fov, aspect: r.camera.aspect,
      margins: { left: margin, right: margin + Math.min(.4, panel), top: margin, bottom: margin },
    });
    return {
      ...heading, scale: r._baseCameraDistance / shot.distance,
      offsetX: shot.target.x, offsetY: shot.target.y, offsetZ: shot.target.z,
    };
  }

  // The whole machine, and everything it hangs from.
  function frameInstallation({ cut = false } = {}) {
    userFramed = false;
    recompose = () => frameInstallation({ cut: true });
    const shot = frame(installationPoints(world), { azimuth: OPENING_AZIMUTH, polar: OPENING_POLAR }, .08);
    if (!shot) return false;
    if (cut) { stopCameraMove(); placeCamera(shot); } else moveCamera(shot);
    return true;
  }

  // The story moves to the bed when a print starts. Go there too, unless the
  // user has framed something else.
  function frameWork(bounds = null, { cut = false } = {}) {
    if (userFramed) return;
    recompose = () => frameWork(bounds, { cut: true });
    const shot = frame(workPoints(world, bounds), { azimuth: OPENING_AZIMUTH, polar: WORK_POLAR }, .22);
    if (!shot) return;
    if (cut) { stopCameraMove(); placeCamera(shot); } else moveCamera(shot);
  }

  function handleInputViewChange(viewState = {}) {
    takeCamera();
    if (typeof viewState.scale === 'number') state.view.scale = clampViewScale(viewState.scale);
    if (typeof viewState.offsetX === 'number') state.view.offsetX = viewState.offsetX;
    if (typeof viewState.offsetY === 'number') state.view.offsetY = viewState.offsetY;
    if (typeof viewState.offsetZ === 'number') state.view.offsetZ = viewState.offsetZ;
    syncRenderSystem(currentViewTransform());
    updateZoomButtonState();
  }

  function attachInputViewListener() {
    const renderSystem = world.getResource('renderSystem');
    if (renderSystem) renderSystem.onUserOrbit = takeCamera;
    const inputSystem = getInputSystem();
    if (!inputSystem || typeof inputSystem.setViewChangeListener !== 'function' || viewListenerSystem === inputSystem) {
      return;
    }
    viewListenerSystem?.setViewChangeListener?.(null);
    inputSystem.setViewChangeListener(handleInputViewChange);
    viewListenerSystem = inputSystem;
  }

  function syncCanvasDimensions() {
    const canvas = dom.canvas;
    if (!canvas) return;
    const width = Math.max(1, Math.floor(canvas.clientWidth));
    const height = Math.max(1, Math.floor(canvas.clientHeight));
    const resized = canvas.width !== width || canvas.height !== height;
    if (resized) {
      canvas.width = width;
      canvas.height = height;
    }
    world.getResource('renderSystem')?.setCanvasSize?.(canvas.width, canvas.height);
    if (resized) reapplyViewState();
    // The renderer may have resized the canvas already.
    if (composedSize !== `${width}x${height}`) {
      if (userFramed) composedSize = `${width}x${height}`;
      else recompose?.();
    }
  }

  function reapplyViewState(options = {}) {
    if (machines.getMachines().length === 0) return;
    attachInputViewListener();
    applyViewStateFromController(state.view, options);
    getInputSystem()?.setInteractionMode?.(state.panModeActive ? 'pan' : 'select');
  }

  function resetViewStateDefaults() {
    state.view.scale = DEFAULT_VIEW_SCALE;
    state.view.offsetX = 0;
    state.view.offsetY = 0;
    state.view.offsetZ = 0;
    frameInstallation({ cut: true });
  }

  // Reset clears the print. It leaves a camera the user placed where it is.
  function restoreFraming() {
    if (!userFramed) frameInstallation();
  }

  function setNavigationCursorActive(active) {
    state.navigationCursorActive = Boolean(active);
    world.getResource('renderSystem')?.setNavigationCursorVisible?.(state.navigationCursorActive);
    if (!state.navigationCursorActive) lastNavigationCursorTouchTap = null;
  }

  function setPanMode(active) {
    state.panModeActive = Boolean(active);
    dom.panModeBtn?.setAttribute('aria-pressed', String(state.panModeActive));
    dom.panModeBtn?.classList.toggle('is-active', state.panModeActive);
    if (dom.simApp) dom.simApp.style.cursor = state.panModeActive ? 'grab' : '';
    getInputSystem()?.setInteractionMode?.(state.panModeActive ? 'pan' : 'select');
  }

  function handleLayoutChange() {
    syncSecondaryControlsSuppression();
    updateQualityToggleLabel();
    inspectionTools?.updateReferenceToggleUI?.();
    setPanMode(state.panModeActive);
    updatePrintingState();
    machineMenu?.syncPlacement?.();
  }

  function isPointOnPrintSurface(renderSystem, point) {
    if (!point || !Number.isFinite(point.x) || !Number.isFinite(point.y)) return false;
    const board = renderSystem?.board;
    if (!board?.scale) return true;
    const cx = Number.isFinite(board.position?.x) ? board.position.x : 0;
    const cy = Number.isFinite(board.position?.y) ? board.position.y : 0;
    return Math.abs(point.x - cx) <= Math.abs(board.scale.x || 0) * 0.5 + 1e-6
      && Math.abs(point.y - cy) <= Math.abs(board.scale.y || 0) * 0.5 + 1e-6;
  }

  function focusNavigationCursorAtClientPoint(clientX, clientY) {
    if (!runtime.isStageReady() || machines.getMachines().length === 0) return false;
    const renderSystem = world.getResource('renderSystem');
    // A part under the pointer is a better subject than the bed behind it.
    const part = renderSystem?.resolvePositionTracePoint?.(renderSystem.replayWorld ?? world, clientX, clientY);
    const point = part?.snapped ? part.point : renderSystem?.projectClientToSim?.(clientX, clientY);
    if (!part?.snapped && !isPointOnPrintSurface(renderSystem, point)) return false;
    if (!Number.isFinite(point?.z)) return false;
    const target = getViewPlaneMetrics(dom.canvas, world, state.view.scale)?.target;
    const current = target && Number.isFinite(target.x) && Number.isFinite(target.y) && Number.isFinite(target.z)
      ? target
      : { x: state.view.offsetX, y: state.view.offsetY, z: state.view.offsetZ };
    userFramed = true;
    moveCamera({
      offsetX: state.view.offsetX + point.x - current.x,
      offsetY: state.view.offsetY + point.y - current.y,
      offsetZ: state.view.offsetZ + point.z - current.z,
    });
    setNavigationCursorActive(true);
    return true;
  }

  function resetCanvasTapTracking() {
    touchTapStarts.clear();
    activeCanvasTouchPointers.clear();
    touchGestureHadMultiplePointers = false;
    lastCanvasTap = null;
    lastNavigationCursorTouchTap = null;
  }

  function finalizeCanvasTouchPointer(pointerId) {
    activeCanvasTouchPointers.delete(pointerId);
    touchTapStarts.delete(pointerId);
    if (activeCanvasTouchPointers.size === 0) touchGestureHadMultiplePointers = false;
  }

  function handleCanvasTouchPointerDown(event) {
    if (event.pointerType !== 'touch') return;
    activeCanvasTouchPointers.add(event.pointerId);
    touchTapStarts.set(event.pointerId, { clientX: event.clientX, clientY: event.clientY, timeMs: performance.now() });
    if (activeCanvasTouchPointers.size > 1) {
      touchGestureHadMultiplePointers = true;
      lastCanvasTap = null;
    }
  }

  function handleCanvasTouchPointerUp(event) {
    if (event.pointerType !== 'touch') return;
    const tapStart = touchTapStarts.get(event.pointerId);
    const hadMultiple = touchGestureHadMultiplePointers;
    finalizeCanvasTouchPointer(event.pointerId);
    if (!tapStart) return;
    if (hadMultiple) {
      if (activeCanvasTouchPointers.size === 0) lastCanvasTap = null;
      return;
    }
    const nowMs = performance.now();
    const action = resolveTouchNavigationCursorTapAction({
      navigationCursorActive: state.navigationCursorActive,
      lastCanvasTap,
      lastNavigationCursorTap: lastNavigationCursorTouchTap,
      clientX: event.clientX,
      clientY: event.clientY,
      nowMs,
      movementPx: Math.hypot(event.clientX - tapStart.clientX, event.clientY - tapStart.clientY),
      durationMs: nowMs - tapStart.timeMs,
      maxDelayMs: DOUBLE_TAP_MAX_DELAY_MS,
      maxDistancePx: DOUBLE_TAP_MAX_DISTANCE_PX,
      maxMovementPx: DOUBLE_TAP_MAX_MOVEMENT_PX,
      maxDurationMs: DOUBLE_TAP_MAX_DURATION_MS,
    });
    if (action === 'hide') {
      setNavigationCursorActive(false);
      event.preventDefault();
      lastTouchNavigationCursorFocusMs = nowMs;
      lastCanvasTap = null;
    } else if (action === 'focus') {
      if (focusNavigationCursorAtClientPoint(event.clientX, event.clientY)) {
        event.preventDefault();
        lastTouchNavigationCursorFocusMs = nowMs;
        lastNavigationCursorTouchTap = createTapRecord(event.clientX, event.clientY, nowMs);
      } else {
        lastNavigationCursorTouchTap = null;
      }
      lastCanvasTap = null;
    } else if (action === 'remember') {
      lastCanvasTap = createTapRecord(event.clientX, event.clientY, nowMs);
    } else if (activeCanvasTouchPointers.size === 0) {
      lastCanvasTap = null;
    }
  }

  function applyZoomAtScale(targetScale, anchor = null, { smooth = false } = {}) {
    if (!runtime.isStageReady() || machines.getMachines().length === 0) return;
    // Steps that arrive during a zoom continue from where it was going.
    const from = cameraMove?.zoom ? cameraMove.to : state.view;
    const clampedScale = clampViewScale(targetScale);
    if (Math.abs(clampedScale - from.scale) < ZOOM_EPSILON) return;
    const shift = anchor && dom.canvas
      ? computeViewPlaneShift(dom.canvas, world, from.scale, anchor.x, anchor.y, anchor.x, anchor.y, clampedScale)
      : null;
    const goal = {
      scale: clampedScale,
      offsetX: from.offsetX + (shift?.x ?? 0),
      offsetY: from.offsetY + (shift?.y ?? 0),
      offsetZ: from.offsetZ + (shift?.z ?? 0),
    };
    takeCamera();
    if (!smooth) { applyViewStateFromController(goal); return; }
    moveCamera(goal, { duration: ZOOM_STEP_MS, ease: t => 1 - (1 - t) ** 2 });
    if (cameraMove) cameraMove.zoom = true;
  }

  const zoomGoalScale = () => (cameraMove?.zoom ? cameraMove.to.scale : state.view.scale);

  function handleCanvasWheel(event) {
    if (!runtime.isStageReady() || machines.getMachines().length === 0) return;
    event.preventDefault();
    const scale = event.deltaMode === 1 ? 40 : event.deltaMode === 2 ? 800 : 1;
    const normalized = Number.isFinite(event.deltaY) ? event.deltaY * scale : 0;
    if (normalized === 0) return;
    const factor = Math.pow(ZOOM_FACTOR, Math.min(4, Math.max(0.05, Math.abs(normalized) / 240)));
    applyZoomAtScale(
      zoomGoalScale() * (normalized < 0 ? factor : 1 / factor),
      resolveNavigationCursorZoomAnchor({ x: event.clientX, y: event.clientY }, state.navigationCursorActive),
      { smooth: Math.abs(normalized) >= SMOOTH_WHEEL_PX },
    );
  }

  const getFullscreenElement = () =>
    document.fullscreenElement || document.webkitFullscreenElement || document.msFullscreenElement || null;

  function handleFullscreenChange() {
    const isActive = getFullscreenElement() === dom.simApp;
    state.fullscreenActive = isActive;
    dom.simApp?.classList.toggle('is-fullscreen', isActive);
    if (dom.fullscreenBtn) {
      dom.fullscreenBtn.textContent = isActive ? 'Exit Fullscreen' : 'Fullscreen';
      dom.fullscreenBtn.setAttribute('aria-pressed', String(isActive));
      setButtonDisabled(dom.fullscreenBtn, false);
    }
    requestAnimationFrame(() => syncCanvasDimensions());
  }

  function toggleFullscreen() {
    if (!dom.simApp) return;
    const isActive = getFullscreenElement() === dom.simApp;
    const fn = isActive
      ? (document.exitFullscreen || document.webkitExitFullscreen || document.msExitFullscreen)?.bind(document)
      : (dom.simApp.requestFullscreen || dom.simApp.webkitRequestFullscreen || dom.simApp.msRequestFullscreen)?.bind(dom.simApp);
    try {
      fn?.()?.catch?.((error) => console.warn('Slideprinter demo: fullscreen request failed.', error));
    } catch (error) {
      console.warn('Slideprinter demo: fullscreen request failed.', error);
    }
  }

  function showSpeedStatus(scale) {
    if (!dom.speedStatusEl) return;
    const atMax = runtime.getGameControls?.()?.isAtMaxSpeed?.();
    const label = !Number.isFinite(scale) || scale <= 0
      ? '1'
      : scale >= 100 ? scale.toFixed(0)
      : String(parseFloat(scale.toFixed(scale >= 10 ? 1 : 2)));
    dom.speedStatusEl.textContent = atMax ? 'target speed: Max' : `target speed: ${label}x realtime`;
    dom.speedStatusEl.classList.remove('sim-hidden');
  }

  function resetForEmptyScene() {
    world.clear();
    const renderSystem = world.getResource('renderSystem');
    renderSystem?.resetVisuals?.();
    renderSystem?.update?.(world, 0);
    resetViewStateDefaults();
    setNavigationCursorActive(false);
    resetCanvasTapTracking();
    setPanMode(false);
    setButtonDisabled(dom.panModeBtn, true);
    updateZoomButtonState();
  }

  function setSceneControlsEnabled(enabled) {
    setSpeedButtonsEnabled(enabled);
    setButtonDisabled(dom.panModeBtn, !enabled);
    updateZoomButtonState();
    updatePrintingState();
  }

  function bindUi() {
    let dismissed = false;
    try { dismissed = window.localStorage.getItem(WELCOME_DISMISSED_KEY) === '1'; } catch {}
    dom.welcomeHint?.classList.toggle('sim-hidden', dismissed);

    dom.welcomeHintDismissBtn?.addEventListener('click', dismissWelcomeHint);
    dom.zoomInBtn?.addEventListener('click', (e) => { e.preventDefault(); applyZoomAtScale(zoomGoalScale() * ZOOM_FACTOR, null, { smooth: true }); });
    dom.zoomOutBtn?.addEventListener('click', (e) => { e.preventDefault(); applyZoomAtScale(zoomGoalScale() / ZOOM_FACTOR, null, { smooth: true }); });
    dom.panModeBtn?.addEventListener('click', (e) => { e.preventDefault(); setPanMode(!state.panModeActive); });
    dom.fullscreenBtn?.addEventListener('click', (e) => { e.preventDefault(); toggleFullscreen(); });
    dom.secondaryToggleBtn?.addEventListener('click', (e) => {
      e.preventDefault();
      secondaryControlsUserPreference = (e.altKey || e.metaKey) ? null : !computeSecondaryControlsDesired();
      applySecondaryControlsVisibility();
    });

    dom.canvas?.addEventListener('pointerdown', (e) => {
      // Canvas input handlers preventDefault, which also blocks the browser from clearing text selections.
      window.getSelection()?.removeAllRanges();
      if (cameraMove) stopCameraMove(); // Hold still for whatever is being pointed at.
      inspectionTools?.handleMeasurePointerDown?.(e);
      handleCanvasTouchPointerDown(e);
    });
    dom.canvas?.addEventListener('pointerup', (e) => {
      inspectionTools?.handleMeasurePointerUp?.(e);
      handleCanvasTouchPointerUp(e);
    });
    dom.canvas?.addEventListener('pointercancel', (e) => {
      inspectionTools?.clearMeasurePointer?.();
      if (e.pointerType === 'touch') finalizeCanvasTouchPointer(e.pointerId);
    });
    dom.canvas?.addEventListener('click', (e) => {
      if (performance.now() - lastTouchNavigationCursorFocusMs <= DOUBLE_TAP_MAX_DELAY_MS) return;
      if (!shouldHideNavigationCursorOnClick({ navigationCursorActive: state.navigationCursorActive, clickDetail: e.detail })) return;
      setNavigationCursorActive(false);
      e.preventDefault();
    });
    dom.canvas?.addEventListener('dblclick', (e) => {
      if (performance.now() - lastTouchNavigationCursorFocusMs <= DOUBLE_TAP_MAX_DELAY_MS) return;
      if (focusNavigationCursorAtClientPoint(e.clientX, e.clientY)) e.preventDefault();
    });
    dom.canvas?.addEventListener('wheel', handleCanvasWheel, { passive: false });
    dom.canvas?.addEventListener('pointermove', (e) => {
      inspectionTools?.handleMeasurePointerMove?.(e);
      inspectionTools?.updatePositionTracePreviewFromPointer?.(e);
    });
    dom.canvas?.addEventListener('pointerleave', () => inspectionTools?.clearMeasurePointer?.());

    for (const evt of ['fullscreenchange', 'webkitfullscreenchange', 'msfullscreenchange']) {
      document.addEventListener(evt, handleFullscreenChange);
    }
    window.addEventListener('resize', () => {
      syncCanvasDimensions();
      handleLayoutChange();
    });
    if (typeof mobileLayoutQuery?.addEventListener === 'function') {
      mobileLayoutQuery.addEventListener('change', handleLayoutChange);
    } else if (typeof mobileLayoutQuery?.addListener === 'function') {
      mobileLayoutQuery.addListener(handleLayoutChange);
    }
    document.addEventListener('keydown', (e) => {
      if (e.defaultPrevented || e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
      const target = e.target;
      const tag = target?.tagName?.toUpperCase() || '';
      if (target?.isContentEditable || ['INPUT', 'TEXTAREA', 'SELECT'].includes(tag) || target?.closest?.('dialog[open]')) return;
      const keyMap = {
        r: dom.resetBtn, R: dom.resetBtn,
        ' ': dom.pauseBtn, Spacebar: dom.pauseBtn,
        '>': dom.speedFasterBtn, '<': dom.speedSlowerBtn,
        s: dom.referenceToggle, S: dom.referenceToggle,
        q: dom.qualityToggle, Q: dom.qualityToggle,
      };
      const button = keyMap[e.key];
      if (button && !button.disabled) {
        button.click();
        e.preventDefault();
      }
    });
    updateQualityToggleLabel();
    setSpeedButtonsEnabled(false);
    applySecondaryControlsVisibility();
    updateZoomButtonState();
  }

  return {
    bindUi,
    isMobileLayout,
    setQualityDetailsExpanded,
    setButtonDisabled,
    updatePrintingState,
    setSpeedButtonsEnabled,
    setSceneControlsEnabled,
    updateZoomButtonState,
    showSpeedStatus,
    handleLayoutChange,
    syncCanvasDimensions,
    applyViewStateFromController,
    shiftView(dx,dy,dz) {
      state.view.offsetX += dx;
      state.view.offsetY += dy;
      state.view.offsetZ += dz;
      // A subject that moves during a camera move takes both ends along.
      for (const end of cameraMove ? [cameraMove.from, cameraMove.to] : []) {
        end.offsetX += dx;
        end.offsetY += dy;
        end.offsetZ += dz;
      }
      const transform = currentViewTransform();
      getInputSystem()?.setViewTransform?.(transform);
      world.getResource('renderSystem')?.setViewTransform(transform);
    },
    reapplyViewState,
    moveCamera(goal) {
      userFramed = true;
      moveCamera(goal);
    },
    takeCamera,
    frameInstallation,
    frameWork,
    restoreFraming,
    resetViewStateDefaults,
    setNavigationCursorActive,
    resetCanvasTapTracking,
    setPanMode,
    resetForEmptyScene,
  };
}
