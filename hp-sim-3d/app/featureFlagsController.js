import { StepperMotorComponent } from './hangprinter_stepper_motor.js';
import { setPhysicsSubsteps } from './physics-substeps.js';
import { setClosedLoopMotorFeatureFlags } from './closed-loop-flags.js';
import { setMotorStrength, syncMotorStrength, motorHoldingTorqueLabel } from './motor-strength.js';
import { setClosedLoopServoSpeedup, closedLoopServoSpeedupOf, servoTrackingLabel, servoSpeedupFromSlider,
  sliderFromServoSpeedup, readStoredServoSpeedup, storeServoSpeedup } from './servo-tracking.js';
import { setLineLayeringFeatureFlags } from './line-layering-flags.js';
import { COLOR_THEMES, DEFAULT_COLOR_THEME } from '../../src/js/cable_joints_3d/color_themes.js';

const COLOR_THEME_STORAGE_KEY = 'hp-sim-3d.colorTheme';

function readStoredColorTheme() {
  try {
    return globalThis.localStorage?.getItem(COLOR_THEME_STORAGE_KEY) ?? null;
  } catch {
    return null;
  }
}

function storeColorTheme(id) {
  try {
    globalThis.localStorage?.setItem(COLOR_THEME_STORAGE_KEY, id);
  } catch {
    // Private windows may refuse storage; the theme still applies.
  }
}

export function createFeatureFlagsController({
  world, state, toggles = {}, onColorThemeChanged = null,
  onLineLayeringChanged = null, canChangeLineLayering = () => true,
}) {
  if (state) {
    state.lineLayeringEnabled = toggles.lineLayeringToggle ? Boolean(toggles.lineLayeringToggle.checked) : true;
    state.closedLoopMotorsEnabled = toggles.closedLoopMotorsToggle ? Boolean(toggles.closedLoopMotorsToggle.checked) : false;
    state.showConstraintForces = toggles.showForcesToggle ? Boolean(toggles.showForcesToggle.checked) : false;
  }

  function setShowConstraintForcesState(enabled, { fromToggle = false } = {}) {
    const next = Boolean(enabled);
    if (state) {
      state.showConstraintForces = next;
    }
    world.setResource('showConstraintForces', next);
    if (!fromToggle && toggles.showForcesToggle) {
      toggles.showForcesToggle.checked = next;
    }
    const renderSystem = world.getResource('renderSystem');
    if (renderSystem && typeof renderSystem.requestRender === 'function') {
      renderSystem.requestRender(world);
    }
  }

  function setColorTheme(id) {
    const themeId = Object.hasOwn(COLOR_THEMES, id) ? id : DEFAULT_COLOR_THEME;
    world.setResource('colorTheme', themeId);
    onColorThemeChanged?.();
    if (globalThis.document?.documentElement) {
      globalThis.document.documentElement.dataset.theme = themeId;
    }
    if (toggles.colorThemeSelect) {
      toggles.colorThemeSelect.value = themeId;
    }
    world.getResource('renderSystem')?.requestRender?.(world);
  }

  function setHighlightSlackLines(enabled) {
    world.setResource('highlightSlackLines', Boolean(enabled));
    world.getResource('renderSystem')?.requestRender?.(world);
  }

  function setLineLayeringEnabledState(enabled, { fromToggle = false } = {}) {
    const next = Boolean(enabled);
    const changed = (state?.lineLayeringEnabled ?? true) !== next;
    if (changed && !canChangeLineLayering()) {
      if (toggles.lineLayeringToggle) {
        toggles.lineLayeringToggle.checked = state?.lineLayeringEnabled ?? true;
      }
      return false;
    }
    if (state) {
      state.lineLayeringEnabled = next;
    }
    setLineLayeringFeatureFlags(world, next);
    world.getResource('cableSolverBackend')?.invalidate?.();
    if (!fromToggle && toggles.lineLayeringToggle) {
      toggles.lineLayeringToggle.checked = next;
    }
    if (changed && fromToggle && typeof onLineLayeringChanged === 'function') {
      onLineLayeringChanged();
    }
    return true;
  }

  function setClosedLoopMotorsEnabledState(enabled, { fromToggle = false } = {}) {
    const next = Boolean(enabled);
    if (state) {
      state.closedLoopMotorsEnabled = next;
    }
    setClosedLoopMotorFeatureFlags(world, next);
    if (!fromToggle && toggles.closedLoopMotorsToggle) {
      toggles.closedLoopMotorsToggle.checked = next;
    }
  }

  function setMotorStrengthState(factor) {
    setMotorStrength(world, factor);
    if (toggles.motorStrength) toggles.motorStrength.value = String(factor);
    syncMotorStrengthState();
  }

  function syncMotorStrengthState() {
    syncMotorStrength(world);
    const label = motorHoldingTorqueLabel(world);
    if (toggles.motorStrengthValue) toggles.motorStrengthValue.textContent = label;
    if (toggles.motorStrength) {
      toggles.motorStrength.disabled = world.query([StepperMotorComponent]).length === 0;
      toggles.motorStrength.setAttribute?.('aria-valuetext', label);
    }
  }

  function setServoTrackingState(speedup, { remember = false } = {}) {
    const next = setClosedLoopServoSpeedup(world, speedup);
    const label = servoTrackingLabel(next);
    if (toggles.servoTracking) {
      toggles.servoTracking.value = String(sliderFromServoSpeedup(next));
      toggles.servoTracking.setAttribute?.('aria-valuetext', label);
    }
    if (toggles.servoTrackingValue) toggles.servoTrackingValue.textContent = label;
    if (remember) storeServoSpeedup(next);
    return next;
  }

  function setPhysicsSubstepsState(count, options) {
    const next = setPhysicsSubsteps(world, count, options);
    if (state) state.physicsSubsteps = next;
    if (toggles.physicsSubsteps) {
      // Remote settings also accept counts between the standard menu choices.
      const select = toggles.physicsSubsteps;
      if (![...select.options].some(option => Number(option.value) === next)) {
        const option = select.ownerDocument.createElement('option');
        option.value = option.textContent = String(next);
        select.add(option);
      }
      select.value = String(next);
    }
  }

  function bindUi() {
    toggles.motorStrength?.addEventListener('input', () => {
      setMotorStrengthState(Number(toggles.motorStrength.value));
    });
    toggles.servoTracking?.addEventListener('input', () => {
      setServoTrackingState(servoSpeedupFromSlider(toggles.servoTracking.value), { remember: true });
    });
    if (toggles.servoTracking) {
      const stored = readStoredServoSpeedup();
      if (stored !== null) setServoTrackingState(stored);
    }
    toggles.physicsSubsteps?.addEventListener('change', () => {
      setPhysicsSubstepsState(Number(toggles.physicsSubsteps.value));
    });
    if (toggles.showForcesToggle) {
      toggles.showForcesToggle.addEventListener('change', () => {
        setShowConstraintForcesState(toggles.showForcesToggle.checked, { fromToggle: true });
      });
      setShowConstraintForcesState(toggles.showForcesToggle.checked, { fromToggle: true });
    } else {
      setShowConstraintForcesState(false);
    }
    if (toggles.visualStyle) {
      const input = toggles.visualStyle;
      const key = 'hp-sim-3d.visualStyle';
      const applyStyle = async ({ remember = true } = {}) => {
        let Workshop = null;
        if (input.value === 'realistic') {
          try {
            ({ Workshop3D: Workshop } = await import('../../src/js/cable_joints_3d/workshop_3d.js'));
          } catch (error) {
            input.value = 'simple';
            console.warn('Could not load realistic rendering', error);
          }
          if (input.value !== 'realistic' && Workshop) return;
        }
        world.getResource('renderSystem')?.setWorkshop?.(Workshop);
        if (remember) try { globalThis.localStorage?.setItem(key, input.value); } catch {}
      };
      const reportStyleError = error => console.error('Failed to apply visual style', error);
      input.addEventListener('change', () => applyStyle().catch(reportStyleError));
      // A stored choice wins. Otherwise an embedding page may choose the start style.
      let start = null;
      try { start = globalThis.localStorage?.getItem(key); } catch {}
      if (!start) {
        try { start = globalThis.window?.frameElement?.dataset?.visualStyle; } catch {}
      }
      if (start === 'realistic') {
        input.value = 'realistic';
        applyStyle({ remember: false }).catch(reportStyleError);
      }
    }
    if (toggles.colorThemeSelect) {
      for (const [id, theme] of Object.entries(COLOR_THEMES)) {
        const option = toggles.colorThemeSelect.ownerDocument.createElement('option');
        option.value = id;
        option.textContent = theme.label;
        toggles.colorThemeSelect.append(option);
      }
      // A site theme belongs to this frame only. Keep the standalone preference intact.
      const frame = globalThis.window?.frameElement;
      const followsSite = frame?.hasAttribute('data-site-theme');
      toggles.colorThemeSelect.addEventListener('change', () => {
        setColorTheme(toggles.colorThemeSelect.value);
        if (!followsSite) storeColorTheme(toggles.colorThemeSelect.value);
      });
      if (followsSite) {
        const syncTheme = () => setColorTheme(frame.dataset.siteTheme);
        syncTheme();
        const observer = new MutationObserver(syncTheme);
        observer.observe(frame, { attributeFilter: ['data-site-theme'] });
      } else {
        setColorTheme(readStoredColorTheme() ?? DEFAULT_COLOR_THEME);
      }
    }
    if (toggles.highlightSlackToggle) {
      toggles.highlightSlackToggle.addEventListener('change', () => {
        setHighlightSlackLines(toggles.highlightSlackToggle.checked);
      });
      setHighlightSlackLines(toggles.highlightSlackToggle.checked);
    }
    if (toggles.collisionsToggle) {
      const syncContact = () => world.setResource('collisionsEnabled', toggles.collisionsToggle.checked);
      toggles.collisionsToggle.addEventListener('change', syncContact);
      syncContact();
    }
    if (toggles.lineLayeringToggle) {
      toggles.lineLayeringToggle.addEventListener('change', () => {
        setLineLayeringEnabledState(toggles.lineLayeringToggle.checked, { fromToggle: true });
      });
      setLineLayeringEnabledState(toggles.lineLayeringToggle.checked, { fromToggle: true });
    } else {
      setLineLayeringEnabledState(true);
    }
    if (toggles.closedLoopMotorsToggle) {
      toggles.closedLoopMotorsToggle.addEventListener('change', () => {
        setClosedLoopMotorsEnabledState(toggles.closedLoopMotorsToggle.checked, { fromToggle: true });
      });
      setClosedLoopMotorsEnabledState(toggles.closedLoopMotorsToggle.checked, { fromToggle: true });
    } else {
      setClosedLoopMotorsEnabledState(false);
    }
  }

  setPhysicsSubstepsState(state?.physicsSubsteps ?? world.getResource('physicsSubsteps') ?? 1,
    { override: state?.physicsSubsteps !== undefined });
  setShowConstraintForcesState(state?.showConstraintForces ?? false);
  setLineLayeringEnabledState(state?.lineLayeringEnabled ?? true);
  setClosedLoopMotorsEnabledState(state?.closedLoopMotorsEnabled ?? false);
  setMotorStrengthState(world.getResource('motorStrength') ?? 1);
  setServoTrackingState(closedLoopServoSpeedupOf(world));

  return {
    get lineLayeringEnabled() {
      return state?.lineLayeringEnabled ?? true;
    },
    get closedLoopMotorsEnabled() {
      return state?.closedLoopMotorsEnabled ?? false;
    },
    get showConstraintForces() {
      return state?.showConstraintForces ?? false;
    },
    setPhysicsSubstepsState,
    setShowConstraintForcesState,
    setLineLayeringEnabledState,
    setClosedLoopMotorsEnabledState,
    syncMotorStrengthState,
    setServoTrackingState,
    bindUi,
  };
}
