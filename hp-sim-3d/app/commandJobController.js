import { PrintContact } from './printContact.js';
import { RustPhysicsEngine } from '../../src/js/cable_joints_3d/rust_physics_engine.js';
import { SceneEntityInfoComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { detectFileFormat, FileFormat, isKlipperFormat, isRrfFormat } from '../../integrations/shared/fileFormatUtils.js';
import {
  parseRrfDriverDirectionsFromConfigText,
  parseRrfMotorAxisMapFromConfigText,
} from '../../integrations/rrf/rrfFirmwareModel.js';
import { DEFAULT_PRESET_KEY } from './appState.js';
import { createMachineMenuController } from './machineMenuController.js';
import {
  PRESET_GCODE_MAP,
  describeSelectedPresetFile,
  getPresetActionLabel,
  machineForSourceKey,
  resolvePresetStreams,
} from './commandPresetResolver.js';
import { buildRepositoryFileUrl } from './machineCatalog.js';
import { setKinematicMotorMode } from './hangprinter_runtime.js';
import { RemoteSpoolSystem } from './remoteSpoolSystem.js';
import { classifyGuidedUpload, createUploadGuideController, describeGuideMachine } from './uploadGuide.js';
import { findUploadedReference } from './uploadPresetConfig.js';

// Highest target speed reachable with the 2x button (and its '>' shortcut).
const MAX_UI_TIME_SCALE = 10000;

function getJobLabel(descriptor) {
  if (!descriptor) {
    return 'Unknown Job';
  }
  if (typeof descriptor.label === 'string' && descriptor.label.trim().length > 0) {
    return descriptor.label;
  }
  if (typeof descriptor.name === 'string' && descriptor.name.trim().length > 0) {
    return descriptor.name;
  }
  if (typeof descriptor.key === 'string' && descriptor.key.trim().length > 0) {
    return descriptor.key;
  }
  return 'Program';
}

export function createCommandJobController({
  window,
  world,
  state,
  dom,
  machines,
  inspectionTools,
  workers,
  quality,
  runtime,
  view,
  uploadPresetConfig,
} = {}) {
  // Bumped by every reset and new job, so a job still preparing can tell it was replaced.
  let jobRequest = 0;
  let asapState = null;
  let suspendedAt = null;
  let pausedByHost = null;

  function getRemoteSystem() {
    return world.systems.find((sys) => sys instanceof RemoteSpoolSystem) || null;
  }

  function showPrintStatus(message) {
    if (!dom.printStatusEl) {
      return;
    }
    dom.printStatusEl.textContent = message;
    dom.printStatusEl.classList.remove('sim-hidden');
  }

  function hidePrintStatus() {
    if (!dom.printStatusEl) {
      return;
    }
    dom.printStatusEl.textContent = '';
    dom.printStatusEl.classList.add('sim-hidden');
  }

  function updateAsapProgress() {
    if (!dom.asapProgress) return;
    const seconds = world.getResource('researchClock')?.time ?? 0;
    const progress = state.activeJobId != null ? quality?.getPrintProgress?.() : null;
    let detail = `${seconds.toFixed(1)} s simulated`;
    if (Number.isFinite(progress)) {
      // Travel moves can continue after the last extrusion. Only EOF finishes the job.
      const percent = Math.min(99, Math.floor(progress * 100));
      dom.asapProgress.value = percent;
      detail = `${percent}% · ${detail}`;
    } else {
      dom.asapProgress.removeAttribute('value');
    }
    dom.asapDetail.textContent = detail;
  }

  function updateFinishAsapButtonState() {
    view?.setButtonDisabled?.(dom.finishAsapBtn, !state.printActive || Boolean(asapState));
  }

  function setPrintActive(active) {
    state.printActive = Boolean(active);
    view?.updatePrintingState?.();
    if (!state.printActive) {
      hidePrintStatus();
    }
    updateFinishAsapButtonState();
  }

  function isPrintActive() {
    return Boolean(state.printActive);
  }

  function beginJob(descriptor = null) {
    state.jobSequenceCounter += 1;
    state.activeJobId = state.jobSequenceCounter;
    state.currentJobDescriptor = descriptor ? { ...descriptor } : null;
  }

  function resetJobTracking() {
    state.activeJobId = null;
    state.currentJobDescriptor = null;
  }

  function recordFinalQualityAndResetJob() {
    const recorded = quality?.runFinalQualityChecks?.({
      activeJobId: state.activeJobId,
      lastRecordedJobId: state.lastRecordedJobId,
      currentJobDescriptor: state.currentJobDescriptor,
    });
    if (state.activeJobId != null) {
      state.lastRecordedJobId = state.activeJobId;
    }
    resetJobTracking();
    return recorded;
  }

  function finishJob() {
    getRemoteSystem()?.setStreams();
    setPrintActive(false);
    recordFinalQualityAndResetJob();
    world.getResource('printReview')?.finish();
  }

  // Also cancels a job still preparing, which would otherwise start on a cleared world.
  function stopAndClearWorkers() {
    finalizeAsapMode();
    jobRequest++;
    workers.stopAndClearWorkers();
  }

  // A failed worker fails the whole job, so no machine keeps printing a partial job.
  function handleWorkerError() {
    world.getResource('printReview')?.reset();
    stopAndClearWorkers();
    setPrintActive(false);
    resetJobTracking();
  }

  function pauseForHost() {
    const pauseState = world.getResource('pauseState');
    if (pauseState && !pauseState.paused) {
      pausedByHost = pauseState;
      runtime.getGameControls().pause();
    }
    getRemoteSystem()?.pauseWorkers();
  }

  function setSuspended(suspended) {
    if (suspended === (suspendedAt !== null)) return;
    if (suspended) {
      suspendedAt = performance.now();
      pauseForHost();
      return;
    }
    if (asapState) {
      asapState.deadline += performance.now() - suspendedAt;
      if (asapState.pollStopped) {
        asapState.pollStopped = false;
        asapState.channel.port2.postMessage(null);
      }
    }
    suspendedAt = null;
    // Never start an untouched, manually paused or replaced scene.
    if (pausedByHost && pausedByHost === world.getResource('pauseState')) runtime.resume();
    pausedByHost = null;
  }

  function setReferenceVisibilityForReset() {
    inspectionTools?.setVisibility?.(false);
  }

  function handleUserReset() {
    pausedByHost = null;
    jobRequest++;
    if (!runtime.getGameControls() || machines.getMachines().length === 0) {
      return true;
    }
    setPrintActive(false);
    stopAndClearWorkers();
    resetJobTracking();
    machines.setReferenceReplay?.(false);
    runtime.reset({ autoPause: true });
    setKinematicMotorMode(world, false);
    runtime.setTimeScale(1.0);
    view?.resetViewStateDefaults?.();
    view?.setNavigationCursorActive?.(false);
    view?.resetCanvasTapTracking?.();
    view?.setPanMode?.(false);
    view?.reapplyViewState?.({ clearExtrusions: true });
    quality?.resetQualityMonitors?.({ keepReference: true });
    inspectionTools?.setVisibility?.(false);
    state.currentPresetKey = DEFAULT_PRESET_KEY;
    return true;
  }

  function ensureReadyForNewJob() {
    if (state.printActive) {
      handleUserReset();
    }
  }

  // streams: [{ worker, machineIds }], machineIds null drives every machine.
  function startSimulation(streams, jobDescriptor = null) {
    const remoteSystem = getRemoteSystem();
    if (!remoteSystem) {
      return false;
    }
    const activeWorkers = streams.map((stream) => stream.worker);
    workers.stopInactiveWorkers(activeWorkers);
    workers.resetRemoteQueue(streams);
    for (const worker of activeWorkers) {
      try {
        worker.postMessage({ type: 'resume' });
      } catch (err) {
        console.warn('hp-sim-3d: unable to resume worker before starting job.', err);
      }
      worker.postMessage({ type: 'set_speed_scale', value: state.currentTimeScale });
    }
    if (runtime.getGameControls()) {
      machines.setReferenceReplay?.(Boolean(jobDescriptor?.referenceReplay));
      runtime.reset({ autoPause: false, keepFollow: true });
      view?.reapplyViewState?.({ clearExtrusions: true });
    }
    setKinematicMotorMode(world, Boolean(jobDescriptor?.kinematicMotors));
    if (world.query) {
      const backend = world.getResource?.('cableSolverBackend');
      const supportsContact = !backend || backend instanceof RustPhysicsEngine;
      if (!supportsContact && !jobDescriptor?.kinematicMotors) {
        console.warn('hp-sim-3d: printContact requires RustPhysicsEngine; skipping contact installation.');
      }
      world.setResource('printContact', jobDescriptor?.kinematicMotors || !supportsContact ? null
        : new PrintContact(world, inspectionTools?.getState?.()?.metadata?.bead));
    }
    const renderer = world.getResource('renderSystem');
    if (renderer) renderer.positionTraceEntity = null;
    quality?.resetQualityMonitors?.({ keepReference: true });
    setPrintActive(true);
    hidePrintStatus();
    resetJobTracking();
    beginJob(jobDescriptor);
    world.getResource('printReview')?.start();
    // File and reference preparation may have finished after deactivation.
    if (suspendedAt !== null) pauseForHost();
    return true;
  }

  function resolveActiveRrfConfigPath() {
    for (const sourceKey of machines.getActiveSourceKeys()) {
      const machine = machineForSourceKey(sourceKey, state.lineLayeringEnabled === true);
      if (machine) {
        return machine.rrf_config;
      }
    }
    return null;
  }

  // The firmware config's motor-driver-to-axis map and driver directions (M569 S) for a
  // worker, or null when it could not be loaded: a reused worker would otherwise keep the
  // previous machine's axis mapping.
  async function loadDriverToAxis(configPath) {
    try {
      const response = await fetch(buildRepositoryFileUrl(configPath));
      if (!response.ok) {
        throw new Error(`HTTP ${response.status}`);
      }
      const configText = await response.text();
      const driverToAxis = parseRrfMotorAxisMapFromConfigText(configText);
      if (driverToAxis.size === 0) {
        throw new Error('config maps no motor drivers');
      }
      return {
        driverToAxis: Array.from(driverToAxis.entries()),
        driverDirections: Array.from(parseRrfDriverDirectionsFromConfigText(configText).entries()),
      };
    } catch (error) {
      console.error(`hp-sim-3d: unable to load firmware config ${configPath}; stopping the job.`, error);
      return null;
    }
  }

  // Resets the previous job and makes this one the current one. The returned check turns false
  // once a newer job, a reset or a scene change replaces it.
  function claimJob() {
    ensureReadyForNewJob();
    const request = ++jobRequest;
    return () => request === jobRequest;
  }

  // The request of the last job that loaded its reference path and firmware configs; while it
  // equals jobRequest, the current job is still loading them.
  let preparingRequest = null;

  // Every print job, preset or upload, goes through these steps:
  // 1. Reset the previous job and drop its reference path, so this job is never drawn or
  //    measured against an unrelated path, also when its own reference is missing or fails.
  // 2. Load this job's reference path and every stream's firmware config together.
  // 3. Stop if anything replaced the job meanwhile, and fail it if a firmware config is missing.
  // 4. Start playback in one synchronous step. No step awaits after playback starts, so a
  //    replaced job never resumes, and a reference never arrives mid-print, where it would
  //    restart the quality measurements already collected.
  // job: {
  //   descriptor,                         beginJob's job descriptor
  //   streams: [{ machineIds, rrfConfig }], one firmware stream each, rrfConfig null for none
  //   loadReference(),                    sets the active reference path, if there is one
  //   createWorkers(count),               the workers that play the streams, in order
  //   onStart(),                          optional, runs once the simulation has started
  //   playMessage(stream),                the message that makes a stream's worker play
  // }
  async function runJob(job, isCurrent = claimJob()) {
    inspectionTools?.setSegments?.(null);
    preparingRequest = jobRequest;
    const [, driverToAxisMaps] = await Promise.all([
      (async () => job.loadReference())().catch((error) => {
        console.warn(`hp-sim-3d: unable to load the reference path for ${job.descriptor.label}.`, error);
      }),
      Promise.all(job.streams.map(({ rrfConfig }) => (rrfConfig ? loadDriverToAxis(rrfConfig) : undefined))),
    ]);
    if (!isCurrent()) {
      return false;
    }
    preparingRequest = null;
    if (driverToAxisMaps.includes(null)) {
      handleWorkerError();
      return false;
    }
    const jobWorkers = job.createWorkers(job.streams.length);
    const streams = job.streams.map((stream, index) => ({ ...stream, worker: jobWorkers[index] }));
    if (!startSimulation(streams, job.descriptor)) {
      return false;
    }
    job.onStart?.();
    const simDtSec = workers.getSimDtSec();
    streams.forEach((stream, index) => {
      const { worker } = stream;
      if (simDtSec != null) {
        worker.postMessage({ type: 'set_dt', dt: simDtSec });
      }
      if (driverToAxisMaps[index]) {
        worker.postMessage({ type: 'set_driver_to_axis', ...driverToAxisMaps[index] });
      }
      worker.postMessage(job.playMessage(stream));
    });
    return true;
  }

  async function runPreset(presetKey) {
    if (!runtime.isStageReady()) {
      return;
    }
    // Presets are RRF CAN compilations; machines needing different files get separate streams.
    const presets = resolvePresetStreams(presetKey, state.lineLayeringEnabled, machines.getMachines());
    if (presets.length === 0) {
      console.warn('hp-sim-3d: unknown preset', presetKey);
      return;
    }
    const [{ referencePresetKey, preserveTiming, kinematicMotors, traceEntity }] = presets;
    await runJob({
      descriptor: {
        type: 'preset',
        key: presetKey,
        label: PRESET_GCODE_MAP[referencePresetKey]?.label || presetKey,
        kinematicMotors: Boolean(kinematicMotors),
        referenceReplay: Boolean(traceEntity),
      },
      streams: presets,
      loadReference: () => inspectionTools?.loadForPreset?.(referencePresetKey, { setActive: true, makeVisible: preserveTiming }),
      createWorkers: (count) => workers.ensureRrfWorkers(count),
      onStart: () => {
        state.currentPresetKey = referencePresetKey;
        if (traceEntity) {
          tracePositionOf(traceEntity);
        }
      },
      playMessage: (stream) => {
        const presetUrl = buildRepositoryFileUrl(stream.path);
        console.info(`hp-sim-3d: ${getPresetActionLabel(presetKey)} selected file`, describeSelectedPresetFile(presetUrl));
        return { type: 'filename_fetch', filename: presetUrl, preserveTiming: stream.preserveTiming };
      },
    });
  }

  function tracePositionOf(entityName) {
    const renderer = world.getResource('renderSystem');
    const entity = world.query([SceneEntityInfoComponent]).find(id =>
      world.getComponent(id, SceneEntityInfoComponent).name === entityName);
    if (renderer && entity != null) {
      renderer.positionTraceEntity = entity;
      renderer.clearPositionTracePoints();
      renderer.setPositionTraceEnabled(true);
      inspectionTools?.updatePositionTraceToggleUI?.();
    }
  }

  async function queueCommandFile(file, detectedFormat = null) {
    if (!file) {
      return;
    }
    const format = detectedFormat ?? detectFileFormat(file.name);
    if (format === FileFormat.USD_STAGE) {
      claimJob();
      await machines.addUploadedMachine(file);
      return;
    }
    if (!runtime.isStageReady()) {
      console.warn('hp-sim-3d: unable to queue print job because no scene is loaded.');
      return;
    }
    if (!isKlipperFormat(format) && !isRrfFormat(format)) {
      console.warn('hp-sim-3d: unsupported upload format', file?.name || 'unknown');
      return;
    }
    await runJob({
      descriptor: {
        type: 'upload',
        name: file?.name || 'Uploaded File',
        label: file?.name || 'Uploaded File',
        format,
      },
      streams: [{ machineIds: null, rrfConfig: isRrfFormat(format) ? resolveActiveRrfConfigPath() : null }],
      loadReference: () => loadReferenceForUpload(file),
      createWorkers: () => (isKlipperFormat(format)
        ? [workers.ensureKlipperMcuCommandPlayerWorker()]
        : workers.ensureRrfWorkers(1)),
      playMessage: () => ({ type: 'filename_upload', filename: file, format }),
    });
  }

  function getPresetKeyForUploadFile(file) {
    if (!file?.name) {
      return null;
    }
    const name = file.name.trim();
    const extension = name.includes('.') ? name.slice(name.lastIndexOf('.')).toLowerCase() : '';
    if (!uploadPresetConfig.extensionSet.has(extension)) {
      return null;
    }
    const normalized = name.toLowerCase();
    for (const entry of uploadPresetConfig.presets) {
      if (entry?.substring && entry?.presetKey && normalized.includes(entry.substring.toLowerCase())) {
        return entry.presetKey;
      }
    }
    return null;
  }

  // The catalogue machine whose firmware configs the upload guide's commands use: the first
  // selected one, as for the uploaded print itself. An upload drives every selected machine,
  // so conflicts names the selected machines whose firmware configs differ from it.
  function resolveGuideMachines() {
    const lineLayering = state.lineLayeringEnabled === true;
    const selected = machines.getMachines?.() ?? machines.getActiveSourceKeys().map((sourceKey) => ({ sourceKey }));
    const entries = selected.map((machine) => ({
      machine,
      entry: machine.sourceKey ? machineForSourceKey(machine.sourceKey, lineLayering) : null,
    }));
    const primary = entries.find(({ entry }) => entry)?.entry;
    if (!primary) {
      return { machine: null, conflicts: [] };
    }
    const conflicts = new Set();
    for (const { machine, entry } of entries) {
      if (entry?.rrf_config === primary.rrf_config && entry?.klipper_config === primary.klipper_config) continue;
      const name = machines.getMachineDisplayName?.(machine) ?? machine.name;
      conflicts.add(entry ? describeGuideMachine(entry).sceneName : name || 'an uploaded scene');
    }
    return { machine: describeGuideMachine(primary), conflicts: [...conflicts] };
  }

  // Draws a G-code file's path in the scene without simulating a print.
  async function previewToolpath(file) {
    claimJob();
    await inspectionTools?.loadFromFile?.(file, { setActive: true, makeVisible: true });
  }

  // Uploaded G-code, by file name, waiting for its compiled .can or .serial. Kept for this page load.
  const uploadedReferences = new Map();

  // Keeps G-code as a reference path. It becomes the active one at once unless a print is
  // running or preparing, so Show Reference Path can draw it before the compiled print arrives.
  function rememberReference(file) {
    uploadedReferences.delete(file.name);
    uploadedReferences.set(file.name, file);
    inspectionTools?.loadFromFile?.(file, { setActive: !state.printActive && preparingRequest !== jobRequest }).catch((error) => {
      console.warn('hp-sim-3d: unable to keep the G-code as a reference path.', error);
    });
  }

  // Reference path for a firmware upload: uploaded G-code with a matching name first, then a
  // preset. Remembered G-code files stay available for later uploads.
  async function loadReferenceForUpload(file) {
    if (!uploadPresetConfig) {
      return;
    }
    const gcodeName = findUploadedReference(file.name, uploadedReferences.keys(), uploadPresetConfig.extensionSet);
    if (gcodeName) {
      console.log(`hp-sim-3d: upload "${file.name}" matched uploaded G-code "${gcodeName}".`);
      await inspectionTools?.loadFromFile?.(uploadedReferences.get(gcodeName), { setActive: true });
      return;
    }
    const matchedPresetKey = getPresetKeyForUploadFile(file);
    if (matchedPresetKey) {
      const descriptor = PRESET_GCODE_MAP[matchedPresetKey];
      const label = descriptor?.label || matchedPresetKey;
      console.log(`hp-sim-3d: upload "${file.name}" matched preset "${matchedPresetKey}" (${label}).`);
      await inspectionTools?.loadForPreset?.(matchedPresetKey, { setActive: true });
    }
  }

  const uploadGuide = dom.uploadGuide ? createUploadGuideController({
    document: dom.uploadGuide.ownerDocument,
    window,
    dialog: dom.uploadGuide,
    onChooseFile: () => dom.gcodeInput?.click(),
    onPreviewToolpath: (file) => previewToolpath(file).catch((error) => {
      console.error('hp-sim-3d: unable to draw the G-code toolpath.', error);
    }),
  }) : null;

  // G-code and 3D models need real firmware first; the guide explains how to compile them.
  async function handleUpload(file) {
    if (!file) {
      return;
    }
    if (/\.(rrd|hp5\.json)$/i.test(file.name)) {
      try {
        const { inspectRecording } = await import('./recordingPreview.js');
        await inspectRecording(file);
      } catch (error) {
        console.error('hp-sim-3d: unable to open recording preview.', error);
      }
      return;
    }
    const guidedKind = classifyGuidedUpload(file.name);
    if (guidedKind) {
      if (guidedKind === 'gcode') {
        rememberReference(file);
      }
      if (uploadGuide) {
        uploadGuide.show({ kind: guidedKind, file, ...resolveGuideMachines() });
      } else {
        console.warn(`hp-sim-3d: ${file.name} must be compiled with scripts/compile_gcode.py before upload.`);
      }
      return;
    }
    await queueCommandFile(file, detectFileFormat(file.name));
  }

  function applyTimeScaleChange(scale, { show = false } = {}) {
    state.speedStatusArmed = show || state.speedStatusArmed;
    const applied = runtime.setTimeScale(scale);
    workers.applyTimeScale(applied);
    if (state.speedStatusArmed) {
      view?.showSpeedStatus?.(applied);
    }
    return applied;
  }

  function handleRuntimeTimeScaleChange(scale) {
    workers.applyTimeScale(scale);
    if (state.speedStatusArmed) {
      view?.showSpeedStatus?.(scale);
    }
  }

  function finalizeAsapMode() {
    if (!asapState) return;
    asapState.channel.port1.close();
    asapState.channel.port2.close();
    const renderSystem = world.getResource('renderSystem');
    const pauseState = world.getResource('pauseState');
    if (pauseState != null && typeof asapState.previousPauseState === 'boolean') {
      pauseState.paused = asapState.previousPauseState;
    }
    runtime.setRenderEveryNth(null);
    runtime.setAsapPlayback(false);
    if (asapState.renderSuspended) {
      renderSystem?.setDrawingSuspended?.(false);
      renderSystem?.update?.(world, 0);
    }
    if (asapState.prevPauseDisabled !== null) {
      view?.setButtonDisabled?.(dom.pauseBtn, asapState.prevPauseDisabled);
    }
    if (dom.qualityToggle) {
      dom.qualityToggle.disabled = Boolean(asapState.previousQualityToggleDisabled);
      dom.qualityToggle.toggleAttribute('aria-disabled', dom.qualityToggle.disabled);
      if (asapState.previousQualityToggleChecked != null) {
        dom.qualityToggle.checked = asapState.previousQualityToggleChecked;
      }
    }
    if (asapState.previousQualityEnabled !== null) {
      quality?.setQualityEnabledState?.(asapState.previousQualityEnabled);
      if (asapState.previousQualityEnabled) {
        quality?.refreshAllQualityMonitors?.(true);
      } else {
        quality?.updateQualityHudVisibility?.();
      }
    }
    if (asapState.previousTimeScale != null) {
      state.speedStatusArmed = false;
      applyTimeScaleChange(asapState.previousTimeScale);
    }
    dom.asapStatusEl?.classList.add('sim-hidden');
    asapState = null;
    updateFinishAsapButtonState();
  }

  function triggerFinishAsap() {
    if (asapState || !state.printActive) return;
    const remoteSystem = getRemoteSystem();
    if (!remoteSystem) {
      console.warn('hp-sim-3d: Finish ASAP requested but remote system is unavailable.');
      return null;
    }
    const pauseState = world.getResource('pauseState');
    const run = {
      channel: new MessageChannel(),
      deadline: performance.now() + 10 * 60 * 1000,
      pollStopped: false,
      previousTimeScale: runtime.getTimeScale(),
      previousQualityEnabled: quality?.enabled ?? false,
      previousQualityToggleDisabled: dom.qualityToggle?.disabled,
      previousQualityToggleChecked: dom.qualityToggle?.checked,
      previousPauseState: pauseState?.paused,
      prevPauseDisabled: dom.pauseBtn?.disabled ?? null,
    };
    asapState = run;
    if (pauseState) {
      pauseState.paused = false;
    }
    view?.setButtonDisabled?.(dom.pauseBtn, true);
    updateAsapProgress();
    dom.asapStatusEl?.classList.remove('sim-hidden');
    quality?.setQualityEnabledState?.(false);
    if (dom.qualityToggle) {
      dom.qualityToggle.checked = false;
      dom.qualityToggle.disabled = true;
      dom.qualityToggle.setAttribute('aria-disabled', 'true');
    }
    const renderSystem = world.getResource('renderSystem');
    if (renderSystem?.setDrawingSuspended) {
      renderSystem.setDrawingSuspended(true);
      asapState.renderSuspended = true;
    }
    const asapScale = Math.min(512, Math.max(256, Math.max(1, asapState.previousTimeScale || 1) * 8));
    state.speedStatusArmed = false;
    applyTimeScaleChange(asapScale);
    runtime.setRenderEveryNth(Number.POSITIVE_INFINITY);
    updateFinishAsapButtonState();
    const jobId = state.activeJobId;
    const jobEnded = jobId == null ? null : () => state.activeJobId !== jobId;
    let nextUpdate = 0;
    // Posted messages also run in hidden tabs. Each run owns its channel so a
    // cancelled run can never restore its settings over a new job.
    run.channel.port1.onmessage = () => {
      if (asapState !== run) return;
      if (suspendedAt !== null) {
        run.pollStopped = true;
        return;
      }
      const error = runtime.takeAsapError();
      const now = performance.now();
      if (error) {
        console.error('hp-sim-3d: Finish ASAP failed.', error);
      } else if (now >= run.deadline) {
        console.warn('hp-sim-3d: Finish ASAP exceeded expected duration; returning to linear playback.');
      } else if (getRemoteSystem() === remoteSystem && !(jobEnded ? jobEnded() : remoteSystem.isDrained())) {
        if (now >= nextUpdate) {
          updateAsapProgress();
          nextUpdate = now + 100;
        }
        run.channel.port2.postMessage(null);
        return;
      }
      finalizeAsapMode();
    };
    try {
      runtime.setAsapPlayback(true, { until: jobEnded });
      run.channel.port2.postMessage(null);
    } catch (error) {
      console.error('hp-sim-3d: Finish ASAP failed.', error);
      finalizeAsapMode();
    }
  }

  // Returns 'accepted', 'not_ready' (no simulator yet) or 'rejected': file jobs
  // own their streams (single- or multi-stream) until they drain.
  function pushExternalCommands(commands) {
    const remoteSystem = getRemoteSystem();
    if (!remoteSystem || !Array.isArray(commands) || commands.length === 0) {
      return 'not_ready';
    }
    if (remoteSystem.hasActiveFileJob()) {
      console.warn('hp-sim-3d: external commands rejected while a file job owns playback.');
      return 'rejected';
    }
    for (const command of commands) {
      remoteSystem.addCommand(command);
    }
    setPrintActive(true);
    return 'accepted';
  }

  function bindUi() {
    dom.referenceReplayBtn?.addEventListener('click', () => runPreset('planeATargets'));
    dom.encoderReplayBtn?.addEventListener('click', () => runPreset('planeAEncoders'));
    dom.printBtn?.addEventListener('click', () => runPreset('straightMoves'));
    if (dom.printMenu) {
      const menu = createMachineMenuController({
        document: dom.printMenu.ownerDocument,
        window,
        dom: {
          machinesContainer: dom.printMenu.parentElement,
          machinesToggle: dom.printToggle,
          machinesMenu: dom.printMenu,
        },
      });
      menu.bindUi();
      for (const button of dom.printMenu.querySelectorAll('[data-preset]')) {
        button.addEventListener('click', () => {
          menu.close({ focusToggle: true });
          runPreset(button.dataset.preset);
        });
      }
    }
    if (dom.uploadBtn && dom.gcodeInput) {
      const localHttp = typeof location !== 'undefined' && location.protocol === 'http:'
        && ['localhost', '127.0.0.1', '[::1]'].includes(location.hostname);
      if (!localHttp) {
        if (typeof dom.gcodeInput.accept === 'string') {
          dom.gcodeInput.accept = dom.gcodeInput.accept.split(',').filter(ext => ext.trim() !== '.rrd').join(',');
        }
        if (typeof dom.uploadBtn.title === 'string') {
          dom.uploadBtn.title = dom.uploadBtn.title.replace('.rrd or .hp5.json', '.hp5.json');
        }
      }
      dom.uploadBtn.addEventListener('click', () => dom.gcodeInput.click());
      dom.gcodeInput.addEventListener('change', (event) => {
        const file = event.target.files?.[0];
        if (!file) {
          return;
        }
        handleUpload(file).catch((error) => {
          console.error('hp-sim-3d: upload handling failed.', error);
        });
        dom.gcodeInput.value = '';
      });
    }
    dom.resetBtn?.addEventListener('click', (event) => {
      event.preventDefault();
      event.stopImmediatePropagation();
      handleUserReset();
    }, { capture: true });
    dom.finishAsapBtn?.addEventListener('click', (event) => {
      event.preventDefault();
      triggerFinishAsap();
    });
    dom.cancelAsapBtn?.addEventListener('click', finalizeAsapMode);
    dom.speedSlowerBtn?.addEventListener('click', (event) => {
      event.preventDefault();
      if (!runtime.isStageReady() || !runtime.getGameControls()?.setTimeScale) {
        return;
      }
      state.speedStatusArmed = true;
      // From Max, drop to the fastest power of two the machine actually reached.
      const controls = runtime.getGameControls();
      const achieved = controls.getAchievedTimeScale?.();
      const next = controls.isAtMaxSpeed?.() && achieved > 0
        ? 2 ** Math.floor(Math.log2(achieved))
        : runtime.getTimeScale() / 2;
      applyTimeScaleChange(next, { show: true });
    });
    dom.speedFasterBtn?.addEventListener('click', (event) => {
      event.preventDefault();
      if (!runtime.isStageReady() || !runtime.getGameControls()?.setTimeScale) {
        return;
      }
      state.speedStatusArmed = true;
      const atMax = runtime.getGameControls().isAtMaxSpeed?.();
      applyTimeScaleChange(atMax ? runtime.getTimeScale() : Math.min(MAX_UI_TIME_SCALE, runtime.getTimeScale() * 2), { show: true });
    });
    setPrintActive(false);
    updateFinishAsapButtonState();
    quality?.updateQualityHistoryUI?.();
    dom.qualityHistoryToggleBtn?.addEventListener('click', (event) => {
      event.preventDefault();
      quality?.toggleQualityHistory?.();
    });
  }

  return {
    bindUi,
    runPreset,
    handleUpload,
    previewToolpath,
    queueCommandFile,
    resolveGuideMachines,
    stopAndClearWorkers,
    beginJob,
    finishJob,
    resetJobTracking,
    setPrintActive,
    isPrintActive,
    isFinishAsapActive: () => Boolean(asapState),
    setSuspended,
    handleUserReset,
    hidePrintStatus,
    showPrintStatus,
    updateFinishAsapButtonState,
    handleWorkerError,
    handleRuntimeTimeScaleChange,
    applyTimeScaleChange,
    getRemoteSystem,
    pushExternalCommands,
    setReferenceVisibilityForReset,
    getJobLabel: () => getJobLabel(state.currentJobDescriptor),
  };
}
