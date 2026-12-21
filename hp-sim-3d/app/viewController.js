import { DEFAULT_VIEW_SCALE } from './appState.js';
import { InputSystem, getViewPlaneMetrics, computeViewPlaneShift } from './hangprinter_input.js';

export const MIN_VIEW_SCALE = 0.01;
export const MAX_VIEW_SCALE = 200;
export const ZOOM_FACTOR = 1.2;
export const ZOOM_EPSILON = 1e-3;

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
  const isMobileLayout = () => (mobileLayoutQuery ? mobileLayoutQuery.matches : window.innerWidth <= 600);
  const isSmallScreen = () => (smallScreenQuery ? smallScreenQuery.matches : isMobileLayout());

  let secondaryControlsUserPreference = null;
  let secondaryControlsAutoActive = false;
  let secondaryControlsPreferenceBeforeSuppression;
  let qualityDetailsExpanded = false;
  let viewListenerSystem = null;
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
      renderSystem.clearPositionTrace?.({ keepMarkers: true });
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

  function handleInputViewChange(viewState = {}) {
    if (typeof viewState.scale === 'number') state.view.scale = clampViewScale(viewState.scale);
    if (typeof viewState.offsetX === 'number') state.view.offsetX = viewState.offsetX;
    if (typeof viewState.offsetY === 'number') state.view.offsetY = viewState.offsetY;
    if (typeof viewState.offsetZ === 'number') state.view.offsetZ = viewState.offsetZ;
    syncRenderSystem(currentViewTransform(), { clearExtrusions: true });
    updateZoomButtonState();
  }

  function attachInputViewListener() {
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
    if (resized) reapplyViewState({ clearExtrusions: true });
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
    const point = renderSystem?.projectClientToSim?.(clientX, clientY);
    if (!isPointOnPrintSurface(renderSystem, point) || !Number.isFinite(point.z)) return false;
    const target = getViewPlaneMetrics(dom.canvas, world, state.view.scale)?.target;
    const current = target && Number.isFinite(target.x) && Number.isFinite(target.y) && Number.isFinite(target.z)
      ? target
      : { x: state.view.offsetX, y: state.view.offsetY, z: state.view.offsetZ };
    applyViewStateFromController({
      offsetX: state.view.offsetX + point.x - current.x,
      offsetY: state.view.offsetY + point.y - current.y,
      offsetZ: state.view.offsetZ + point.z - current.z,
    }, { clearExtrusions: true });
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

  function applyZoomAtScale(targetScale, anchor = null) {
    if (!runtime.isStageReady() || machines.getMachines().length === 0) return;
    const clampedScale = clampViewScale(targetScale);
    if (Math.abs(clampedScale - state.view.scale) < ZOOM_EPSILON) return;
    const shift = anchor && dom.canvas
      ? computeViewPlaneShift(dom.canvas, world, state.view.scale, anchor.x, anchor.y, anchor.x, anchor.y, clampedScale)
      : null;
    applyViewStateFromController({
      scale: clampedScale,
      offsetX: state.view.offsetX + (shift?.x ?? 0),
      offsetY: state.view.offsetY + (shift?.y ?? 0),
      offsetZ: state.view.offsetZ + (shift?.z ?? 0),
    }, { clearExtrusions: true });
  }

  function handleCanvasWheel(event) {
    if (!runtime.isStageReady() || machines.getMachines().length === 0) return;
    event.preventDefault();
    const scale = event.deltaMode === 1 ? 40 : event.deltaMode === 2 ? 800 : 1;
    const normalized = Number.isFinite(event.deltaY) ? event.deltaY * scale : 0;
    if (normalized === 0) return;
    const factor = Math.pow(ZOOM_FACTOR, Math.min(4, Math.max(0.05, Math.abs(normalized) / 240)));
    applyZoomAtScale(
      state.view.scale * (normalized < 0 ? factor : 1 / factor),
      resolveNavigationCursorZoomAnchor({ x: event.clientX, y: event.clientY }, state.navigationCursorActive)
    );
  }

  const getFullscreenElement = () =>
    document.fullscreenElement || document.webkitFullscreenElement || document.msFullscreenElement || null;

  function handleFullscreenChange() {
    const isActive = getFullscreenElement() === dom.simApp;
    const wasActive = state.fullscreenActive;
    state.fullscreenActive = isActive;
    dom.simApp?.classList.toggle('is-fullscreen', isActive);
    if (dom.fullscreenBtn) {
      dom.fullscreenBtn.textContent = isActive ? 'Exit Fullscreen' : 'Fullscreen';
      dom.fullscreenBtn.setAttribute('aria-pressed', String(isActive));
      setButtonDisabled(dom.fullscreenBtn, false);
    }
    if (wasActive !== isActive) applyZoomAtScale(state.view.scale * (isActive ? 0.5 : 2.0));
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
    dom.zoomInBtn?.addEventListener('click', (e) => { e.preventDefault(); applyZoomAtScale(state.view.scale * ZOOM_FACTOR); });
    dom.zoomOutBtn?.addEventListener('click', (e) => { e.preventDefault(); applyZoomAtScale(state.view.scale / ZOOM_FACTOR); });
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
      if (e.defaultPrevented || e.repeat) return;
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
      const transform = currentViewTransform();
      getInputSystem()?.setViewTransform?.(transform);
      world.getResource('renderSystem')?.setViewTransform(transform);
    },
    reapplyViewState,
    resetViewStateDefaults,
    setNavigationCursorActive,
    resetCanvasTapTracking,
    setPanMode,
    resetForEmptyScene,
  };
}
