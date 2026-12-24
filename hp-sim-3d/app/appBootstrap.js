import { World } from '../../src/js/cable_joints_3d/ecs.js';
import { loadDefaultCableSolverBackend } from './cableSolverBackend.js';
import { PerformanceMonitor } from './performance-monitor.js';
import { createAppState } from './appState.js';
import { HP4_USDA_KEY, createUsdaCatalog } from './machineCatalog.js';
import { buildUploadPresetConfig } from './uploadPresetConfig.js';
import { createSceneChangeQueue, createSimulationRuntime } from './sceneController.js';
import { createFeatureFlagsController } from './featureFlagsController.js';
import { createQualityController } from './qualityController.js';
import { createInspectionToolsController } from './inspectionToolsController.js';
import { createViewController } from './viewController.js';
import { createWorkerController, startSimulationClock } from './workerController.js';
import { createMachineMenuController } from './machineMenuController.js';
import { createMachineSceneController } from './machineSceneController.js';
import { createCommandJobController } from './commandJobController.js';
import { createExternalCommandController, normalizeWsUrl } from './externalCommandSocket.js';
import { PrintContact } from './printContact.js';
import { RustPhysicsEngine } from '../../src/js/cable_joints_3d/rust_physics_engine.js';
import { bindPrintReview } from './printReview.js';
import { bindPartLabel } from './partLabel.js';
import { createMotorSound } from './sound/motorSound.js';
import { FlightRecorder } from './flightRecorder.js';
import { createResearchControls, attachResearchControls } from './researchControls.js';

function collectDomRefs(ownerDocument, canvasArg, controlsRootArg) {
  const canvas = canvasArg || ownerDocument.getElementById('myCanvas');
  const controlsRoot = controlsRootArg || ownerDocument.getElementById('controls');
  const simApp = canvas?.closest('.sim-app') || null;
  const simButtons = controlsRoot?.querySelector('.sim-buttons') || null;
  const machinesContainer = simButtons?.querySelector('.sim-machines') || null;
  const settingsContainer = simButtons?.querySelector('.sim-settings') || null;
  const qualityToggleWrapper = ownerDocument.getElementById('qualityToggleWrapper');
  return {
    canvas,
    controlsRoot,
    simApp,
    simButtons,
    printBtn: ownerDocument.getElementById('printBtn'),
    printToggle: ownerDocument.getElementById('printToggle'),
    printMenu: ownerDocument.getElementById('printMenu'),
    encoderReplayBtn: ownerDocument.getElementById('encoderReplayBtn'),
    referenceReplayBtn: ownerDocument.getElementById('referenceReplayBtn'),
    uploadBtn: ownerDocument.getElementById('uploadBtn'),
    gcodeInput: ownerDocument.getElementById('gcodeFile'),
    uploadGuide: ownerDocument.getElementById('uploadGuide'),
    resetBtn: ownerDocument.getElementById('resetBtn'),
    pauseBtn: ownerDocument.getElementById('pauseBtn'),
    finishAsapBtn: ownerDocument.getElementById('finishAsapBtn'),
    positionTraceBtn: ownerDocument.getElementById('positionTraceBtn'),
    positionTraceClearBtn: ownerDocument.getElementById('positionTraceClearBtn'),
    measureBtn: ownerDocument.getElementById('measureBtn'),
    rerunBtn: ownerDocument.getElementById('rerunBtn'),
    measureClearBtn: ownerDocument.getElementById('measureClearBtn'),
    zoomInBtn: ownerDocument.getElementById('zoomInBtn'),
    zoomOutBtn: ownerDocument.getElementById('zoomOutBtn'),
    panModeBtn: ownerDocument.getElementById('panModeBtn'),
    speedSlowerBtn: ownerDocument.getElementById('speedSlowerBtn'),
    motorVolume: ownerDocument.getElementById('motorVolume'),
    motorVolumeValue: ownerDocument.getElementById('motorVolumeValue'),
    speedFasterBtn: ownerDocument.getElementById('speedFasterBtn'),
    secondaryControls: ownerDocument.getElementById('simSecondaryControls'),
    fullscreenBtn: ownerDocument.getElementById('fullscreenBtn'),
    referenceToggle: ownerDocument.getElementById('referenceToggle'),
    speedStatusEl: ownerDocument.getElementById('speedStatus'),
    machinesContainer,
    machinesToggle: ownerDocument.getElementById('machinesToggle'),
    machinesCurrent: ownerDocument.getElementById('machinesCurrent'),
    machinesMenu: ownerDocument.getElementById('machinesMenu'),
    settingsContainer,
    settingsToggle: ownerDocument.getElementById('settingsToggle'),
    settingsMenu: ownerDocument.getElementById('settingsMenu'),
    presetMachinesList: ownerDocument.getElementById('presetMachinesList'),
    customMachinesSection: ownerDocument.getElementById('customMachinesSection'),
    customMachinesList: ownerDocument.getElementById('customMachinesList'),
    machinesRemoveAllBtn: ownerDocument.getElementById('machinesRemoveAllBtn'),
    printStatusEl: ownerDocument.getElementById('printStatus'),
    asapStatusEl: ownerDocument.getElementById('asapStatus'),
    asapProgress: ownerDocument.getElementById('asapProgress'),
    asapDetail: ownerDocument.getElementById('asapDetail'),
    cancelAsapBtn: ownerDocument.getElementById('cancelAsapBtn'),
    qualityHudEl: ownerDocument.getElementById('qualityHud'),
    qualityHistoryHud: ownerDocument.getElementById('qualityHistoryHud'),
    qualityHistoryToggleBtn: ownerDocument.getElementById('qualityHistoryToggle'),
    qualityHistoryList: ownerDocument.getElementById('qualityHistoryList'),
    secondaryToggleBtn: ownerDocument.getElementById('secondaryToggleBtn'),
    welcomeHint: ownerDocument.getElementById('welcomeHint'),
    welcomeHintDismissBtn: ownerDocument.getElementById('welcomeHintDismiss'),
    qualityToggle: ownerDocument.getElementById('qualityToggle'),
    showForcesToggle: ownerDocument.getElementById('showForcesToggle'),
    highlightSlackToggle: ownerDocument.getElementById('highlightSlackToggle'),
    visualStyle: ownerDocument.getElementById('visualStyle'),
    colorThemeSelect: ownerDocument.getElementById('colorTheme'),
    collisionsToggle: ownerDocument.getElementById('collisionsToggle'),
    lineLayeringToggle: ownerDocument.getElementById('lineLayeringToggle'),
    closedLoopMotorsToggle: ownerDocument.getElementById('closedLoopMotorsToggle'),
    motorStrength: ownerDocument.getElementById('motorStrength'),
    servoTracking: ownerDocument.getElementById('servoTracking'),
    servoTrackingValue: ownerDocument.getElementById('servoTrackingValue'),
    motorStrengthValue: ownerDocument.getElementById('motorStrengthValue'),
    physicsSubsteps: ownerDocument.getElementById('physicsSubsteps'),
    qualityToggleLabel: qualityToggleWrapper?.querySelector('span') || null,
  };
}

function parseBooleanParam(params, key) {
  return ['1', 'true', 'yes'].includes((params?.get(key) || '').toLowerCase());
}

function createNoopLifecycle() {
  return {
    async loadDefaultScene() {},
    bindUi() {},
    start() {},
  };
}

export function createHpSimApp({
  document: ownerDocument = globalThis.document,
  window: ownerWindow = globalThis.window,
  canvas = null,
  controlsRoot = null,
} = {}) {
  if (!ownerDocument) {
    return createNoopLifecycle();
  }
  const dom = collectDomRefs(ownerDocument, canvas, controlsRoot);
  if (!dom.canvas || !dom.controlsRoot) {
    return createNoopLifecycle();
  }

  const urlParams = ownerWindow?.location ? new URLSearchParams(ownerWindow.location.search) : null;
  const state = createAppState({
    qualityEnabled: Boolean(dom.qualityToggle?.checked),
    showConstraintForces: Boolean(dom.showForcesToggle?.checked),
    lineLayeringEnabled: dom.lineLayeringToggle ? Boolean(dom.lineLayeringToggle.checked) : true,
    closedLoopMotorsEnabled: Boolean(dom.closedLoopMotorsToggle?.checked),
  });
  const world = new World();
  const flightRecorder = new FlightRecorder({
    world,
    button: dom.rerunBtn,
    url: urlParams?.get('rerun_ws') || 'ws://127.0.0.1:9877',
    WebSocketClass: ownerWindow?.WebSocket,
    nonFatal: true,
  });
  flightRecorder.extendedReference = parseBooleanParam(urlParams, 'extended_autocal');
  const interactive = !['research_ws', 'gcode_ws', 'rrf_ws'].some(key => urlParams?.get(key))
    && !flightRecorder.extendedReference;
  world.setResource('flightRecorder', flightRecorder);
  ownerWindow?.addEventListener?.('pagehide', () => flightRecorder.disconnect());
  world.setResource('performanceMonitor', new PerformanceMonitor({
    enabled: parseBooleanParam(urlParams, 'perf'),
    logEverySteps: 3000,
    slowStepMs: 8.0,
  }));

  const catalog = createUsdaCatalog();
  const sceneQueue = createSceneChangeQueue();
  const runtime = createSimulationRuntime({ world, state });
  const controllers = {
    machineMenu: null,
    settingsMenu: null,
    machines: null,
    commands: null,
    external: null,
  };
  let inspectionTools = null;
  let view = null;

  const quality = createQualityController({
    document: ownerDocument,
    world,
    state,
    hudElement: dom.qualityHudEl,
    historyHud: dom.qualityHistoryHud,
    historyToggle: dom.qualityHistoryToggleBtn,
    historyList: dom.qualityHistoryList,
    qualityToggle: dom.qualityToggle,
    getMachines: () => controllers.machines.getMachines(),
    getMachineDisplayName: (machineOrId) => controllers.machines.getMachineDisplayName(machineOrId),
    getReferenceOverlayState: () => inspectionTools?.getState?.() || state.referenceOverlay,
    onDetailsExpandedChange: (expanded) => view?.setQualityDetailsExpanded(expanded),
  });
  inspectionTools = createInspectionToolsController({
    world,
    state,
    dom,
    quality,
  });
  const featureFlags = createFeatureFlagsController({
    world,
    state,
    toggles: dom,
    onColorThemeChanged: () => controllers.machines.updatePrintColors(),
    onLineLayeringChanged: () => controllers.commands?.handleUserReset?.(),
    canChangeLineLayering: () => !controllers.commands?.isFinishAsapActive(),
  });
  view = createViewController({
    document: ownerDocument,
    window: ownerWindow,
    world,
    state,
    dom,
    runtime,
    machines: {
      getMachines: () => controllers.machines.getMachines(),
    },
    machineMenu: {
      syncPlacement: () => {
        controllers.machineMenu?.syncPlacement?.();
        controllers.settingsMenu?.syncPlacement?.();
      },
    },
    inspectionTools,
    getCommands: () => controllers.commands,
  });
  const workers = createWorkerController({
    state,
    getDtSec: () => world.getResource('dt') ?? state.simDtSec,
    getRemoteSystem: () => controllers.commands?.getRemoteSystem?.() || null,
    onWorkerDrained: () => controllers.commands?.finishJob?.(),
    onWorkerError: () => controllers.commands?.handleWorkerError?.(),
  });
  controllers.machineMenu = createMachineMenuController({
    document: ownerDocument,
    window: ownerWindow,
    dom,
    isMobileLayout: () => view.isMobileLayout(),
  });
  // The settings popover behaves exactly like the machines popover.
  controllers.settingsMenu = createMachineMenuController({
    document: ownerDocument,
    window: ownerWindow,
    dom: {
      machinesContainer: dom.settingsContainer,
      machinesToggle: dom.settingsToggle,
      machinesMenu: dom.settingsMenu,
    },
    isMobileLayout: () => view.isMobileLayout(),
  });
  controllers.machines = createMachineSceneController({
    document: ownerDocument,
    world,
    state,
    dom,
    catalog,
    defaultSourceKey: HP4_USDA_KEY,
    printInstallationEnabled: interactive && urlParams?.get('installation') !== 'original',
    sceneQueue,
    featureFlags,
    quality,
    runtime,
    view,
    getCommands: () => controllers.commands,
  });
  controllers.commands = createCommandJobController({
    window: ownerWindow,
    world,
    state,
    dom,
    machines: controllers.machines,
    inspectionTools,
    workers,
    quality,
    runtime,
    view,
    uploadPresetConfig: buildUploadPresetConfig(dom.gcodeInput),
  });
  controllers.external = createExternalCommandController({
    world,
    machines: controllers.machines,
    featureFlags,
    url: normalizeWsUrl(urlParams?.get('gcode_ws') || urlParams?.get('rrf_ws') || null),
    commands: controllers.commands,
    runtime,
    inspectionTools,
  });

  const research = createResearchControls({ world, runtime, machines: controllers.machines,
    commands: controllers.commands, recorder: flightRecorder, inspection: inspectionTools, scenes: [...catalog.keys()] });
  flightRecorder.contextProvider = () => ({
    url: ownerWindow?.location?.href,
    machines: controllers.machines.getMachines().map(({ id, sourceKey, sourceUrl, sourceText }) =>
      ({ id, sourceKey, sourceUrl, sourceText })),
    settings: Object.fromEntries(['gravity', 'dt', 'timeScale', 'enableLayering', 'layeringFrictionEffectiveRadius',
      'closedLoopMotorsEnabled', 'closedLoopServoSpeedup', 'collisionsEnabled', 'motorStrength', 'physicsSubsteps', 'pauseState']
      .map(key => [key, world.getResource(key)])),
    inspection: inspectionTools.getState(),
  });
  let defaultScenePromise = null;
  let bound = false;
  let started = false;
  function loadDefaultScene() {
    defaultScenePromise ||= (async () => {
      if (!world.getResource('cableSolverBackend')) {
        world.setResource('cableSolverBackend', await loadDefaultCableSolverBackend(
          ownerWindow?.fetch ?? globalThis.fetch, ownerWindow ?? globalThis));
      }
      return controllers.machines.loadDefaultMachine();
    })();
    return defaultScenePromise;
  }
  let partLabel = null;
  return {
    research,
    loadDefaultScene,
    bindUi() {
      if (bound) {
        return;
      }
      bound = true;
      quality.bindUi();
      bindPrintReview({ document: ownerDocument, world, runtime, view, startClock: startSimulationClock });
      featureFlags.bindUi();
      inspectionTools.bindUi();
      view.bindUi();
      controllers.machineMenu.bindUi();
      controllers.settingsMenu.bindUi();
      controllers.machines.bindUi();
      controllers.commands.bindUi();
      partLabel = bindPartLabel({ document: ownerDocument, world, dom });
      const motorSound = createMotorSound({ document: ownerDocument, window: ownerWindow, world, slider: dom.motorVolume, readout: dom.motorVolumeValue });
      world.setResource('motorSound', motorSound);
      motorSound.bindUi();
    },
    async start() {
      if (started) {
        return;
      }
      started = true;
      await loadDefaultScene();
      // A manual grab can start the solver without ever starting a job.
      // Keep externally driven experiments on their own contact policy.
      runtime.start(() => {
        controllers.machines.rebuildScene();
        if (interactive) {
          const backend = world.getResource('cableSolverBackend');
          if (!backend || backend instanceof RustPhysicsEngine) {
            world.setResource('printContact', new PrintContact(world));
          } else {
            console.warn('hp-sim-3d: printContact requires RustPhysicsEngine; skipping contact installation.');
          }
        }
      }, {
        onTimeScaleChange: (scale) => controllers.commands.handleRuntimeTimeScaleChange(scale),
      });
      runtime.reset({ autoPause: true });
      // Only hosts that explicitly opt in control playback. Standalone runs
      // and other embeds keep their normal background clock.
      const frame = ownerWindow?.frameElement;
      if (frame?.hasAttribute('data-pause-when-inert')) {
        const syncPlayback = () => controllers.commands.setSuspended(frame.inert || ownerDocument.hidden);
        new MutationObserver(syncPlayback).observe(frame, { attributeFilter: ['inert'] });
        ownerDocument.addEventListener('visibilitychange', syncPlayback);
        syncPlayback();
      }
      view.resetViewStateDefaults();
      view.setNavigationCursorActive(false);
      view.resetCanvasTapTracking();
      view.reapplyViewState({ clearExtrusions: true });
      view.setPanMode(false);
      const renderSystem = world.getResource('renderSystem');
      if (renderSystem && partLabel) renderSystem.onFrame = partLabel.update;
      view.syncCanvasDimensions();
      view.setSceneControlsEnabled(controllers.machines.getMachines().length > 0);
      controllers.external.connect();
      await attachResearchControls({ api: research, document: ownerDocument, window: ownerWindow, url: urlParams?.get('research_ws') });
      if (parseBooleanParam(urlParams, 'rerun') || urlParams?.has('rerun_ws')) {
        flightRecorder.connect();
      }
    },
  };
}
