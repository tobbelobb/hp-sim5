import { resolvePresetCommand } from './commandPresetResolver.js';
import { OpenText as UsdOpenText, getAttribute } from '../../src/js/usd/stage.js';
import { bakeCableSceneUsdaSource } from '../../src/js/usd/cable_scene_baker.js';
import { buildScenePlan, setupScene } from './setupScene.js';
import { machineForScene } from '../../machines/catalog.js';

async function fetchUsdaText(url) {
  const response = await fetch(url, { cache: 'no-cache' });
  if (!response.ok) throw new Error(`Failed to fetch USDA from ${url}: ${response.status}`);
  const text = await response.text();
  if (text.trim().startsWith('<')) throw new Error(`Fetch for ${url} returned HTML, not a USDA file.`);
  return text;
}

const byteToHex = (n) => Math.min(255, Math.max(0, Math.round(n))).toString(16).padStart(2, '0');

function colorArrayToHex(colorArr) {
  if (!Array.isArray(colorArr) || colorArr.length < 3) return null;
  const nums = colorArr.slice(0, 3).map(Number);
  if (!nums.every(Number.isFinite)) return null;
  const scale = Math.max(...nums.map(Math.abs)) > 1 ? 1 : 255;
  return `#${nums.map((v) => byteToHex(v * scale)).join('')}`;
}

function mixColors(baseHex, tintHex, amount = 0.5) {
  const parse = (hex) => {
    const m = typeof hex === 'string' && hex.trim().toLowerCase().match(/^#?([0-9a-f]{6})$/);
    if (!m) return null;
    const n = parseInt(m[1], 16);
    return [(n >> 16) & 0xff, (n >> 8) & 0xff, n & 0xff];
  };
  const a = parse(baseHex);
  const b = parse(tintHex);
  if (!a || !b) return baseHex;
  const t = Math.min(Math.max(Number.isFinite(amount) ? amount : 0.5, 0), 1);
  return `#${a.map((ch, i) => byteToHex(ch * (1 - t) + b[i] * t)).join('')}`;
}

function createTintPalette(tintHex) {
  if (!tintHex) return null;
  return {
    spool: mixColors('#a0a0a0', tintHex, 0.65),
    anchor: mixColors('#aaaaaa', tintHex, 0.55),
    pinhole: mixColors('#cccccc', tintHex, 0.5),
    cable: mixColors('#ffff00', tintHex, 0.6),
    rigidGroup: mixColors('#55ff88', tintHex, 0.55),
  };
}

function findScenePrimPath(stage) {
  if (!stage) return '/World/SlideprinterScene';
  const defaultPrimName = stage?.ast?.descriptor?.defaultPrim;
  if (typeof defaultPrimName === 'string' && defaultPrimName.length > 0) {
    for (const candidate of [`/${defaultPrimName}`, `/World/${defaultPrimName}`]) {
      if (stage.GetPrimAtPath(candidate)) return candidate;
    }
  }
  try {
    for (const [path, prim] of stage.Traverse()) {
      if (!path || prim?.type !== 'definition') continue;
      const tags = getAttribute(prim, 'ecs:tags');
      if ((Array.isArray(tags) && tags.includes('Spool')) || prim.defType === 'CableJoint') {
        const trimmed = path.trim();
        const sep = trimmed.lastIndexOf('/');
        const parent = sep > 0 ? trimmed.slice(0, sep) : (trimmed !== '/' ? '/' : null);
        if (parent && stage.GetPrimAtPath(parent)) return parent;
      }
    }
  } catch (error) {
    console.warn('hp-sim-3d: failed to derive scene root, falling back to default.', error);
  }
  return '/World/SlideprinterScene';
}

function extractMachineColors(stage, scenePrimPath) {
  const prim = scenePrimPath ? stage?.GetPrimAtPath(scenePrimPath) : null;
  if (!prim) return { tintColor: null, extrusionColor: null };
  const tintValue = getAttribute(prim, 'machine:tintColor') ?? getAttribute(prim, 'machine:tint');
  const extrusionValue = getAttribute(prim, 'machine:extrusionColor');
  return {
    tintColor: tintValue ? colorArrayToHex(tintValue) : null,
    extrusionColor: extrusionValue ? colorArrayToHex(extrusionValue) : null,
  };
}

function extractTimeCodesPerSecond(stage) {
  const assignments = stage?.ast?.descriptor?.assignments;
  if (!Array.isArray(assignments)) return null;
  return assignments.find((e) => e?.type === 'assignment' && e?.identifier === 'timeCodesPerSecond')?.value ?? null;
}

export function createMachineSceneController({
  document,
  world,
  state,
  dom,
  catalog,
  defaultSourceKey,
  sceneQueue,
  featureFlags,
  quality,
  runtime,
  view,
  getCommands = () => null,
} = {}) {
  const presetOptionInputs = new Map();
  const presetOptionLabels = new Map();
  const presetOptionColorChips = new Map();

  const getMachines = () => state.machines;
  const getActiveSourceKeys = () => state.machines.map((m) => m.sourceKey).filter(Boolean);
  const getMachineDisplayName = (machineOrId) => {
    const machine = machineOrId && typeof machineOrId === 'object'
      ? machineOrId
      : state.machines.find((m) => m.id === machineOrId) || null;
    if (!machine) return 'Machine';
    return machine.name || (machine.sourceKey && catalog.get(machine.sourceKey)?.label) || machine.id || 'Machine';
  };

  const openBakedUsdaStage = (sourceText, enabled = featureFlags.lineLayeringEnabled) =>
    UsdOpenText(bakeCableSceneUsdaSource(sourceText, enabled ? {} : { cablePathHalfWidthOverride: 0.0, deriveAll: true }).source);

  function refreshBakedStage(machine) {
    if (!machine?.sourceText) return true;
    try {
      machine.stage = openBakedUsdaStage(machine.sourceText, featureFlags.lineLayeringEnabled);
      machine.scenePrimPath = findScenePrimPath(machine.stage);
      return true;
    } catch (error) {
      console.error(`hp-sim-3d: unable to bake USDA source for ${machine.name || machine.id}.`, error);
      return false;
    }
  }

  function loadCatalogUsdaSource(sourceKey) {
    const entry = sourceKey ? catalog.get(sourceKey) : null;
    if (!entry) return Promise.resolve(null);
    if (typeof entry.sourceText === 'string') return Promise.resolve(entry.sourceText);
    if (!entry.sourcePromise) {
      entry.sourcePromise = fetchUsdaText(entry.url)
        .then((text) => { entry.sourceText = text; return text; })
        .finally(() => { entry.sourcePromise = null; });
    }
    return entry.sourcePromise;
  }

  function applyColorChipTint(chip, tintHex) {
    if (!chip) return;
    const hasTint = typeof tintHex === 'string' && tintHex.trim().length > 0;
    if (hasTint) chip.style.backgroundColor = tintHex;
    else chip.style.removeProperty('background-color');
    chip.classList.toggle('sim-machines-option-color--empty', !hasTint);
  }

  function createColorChip(tintHex) {
    const chip = document.createElement('span');
    chip.className = 'sim-machines-option-color';
    chip.setAttribute('aria-hidden', 'true');
    applyColorChipTint(chip, tintHex);
    return chip;
  }

  function applyPresetMachineTint(sourceKey, tintHex) {
    if (sourceKey && catalog.has(sourceKey)) catalog.get(sourceKey).tintColor = tintHex ?? null;
    for (const machine of state.machines) {
      if (machine.sourceKey !== sourceKey) continue;
      machine.tintColor = tintHex ?? null;
      quality?.ensureQualityMonitorForMachine?.(machine);
    }
    applyColorChipTint(presetOptionColorChips.get(sourceKey), tintHex);
    const label = presetOptionLabels.get(sourceKey);
    if (label) {
      if (tintHex) label.dataset.tintColor = tintHex;
      else label.removeAttribute('data-tint-color');
    }
  }

  function loadPresetTintColor(sourceKey) {
    const entry = sourceKey ? catalog.get(sourceKey) : null;
    if (!entry) return Promise.resolve(null);
    if (entry.tintColorLoaded) {
      applyPresetMachineTint(sourceKey, entry.tintColor);
      return Promise.resolve(entry.tintColor);
    }
    if (!entry.tintColorPromise) {
      entry.tintColorPromise = (async () => {
        try {
          const stage = openBakedUsdaStage(await loadCatalogUsdaSource(sourceKey), true);
          entry.tintColor = extractMachineColors(stage, findScenePrimPath(stage)).tintColor || null;
        } catch (error) {
          console.warn(`hp-sim-3d: unable to read tint color for USDA preset ${sourceKey}.`, error);
          entry.tintColor = null;
        } finally {
          entry.tintColorLoaded = true;
          entry.tintColorPromise = null;
          applyPresetMachineTint(sourceKey, entry.tintColor);
        }
        return entry.tintColor;
      })();
    }
    return entry.tintColorPromise;
  }

  function registerMachine(stage, { name = null, sourceKey = null, sourceUrl = null, sourceText = null } = {}) {
    if (!stage) return null;
    if (sourceKey) {
      const existing = state.machines.find((m) => m.sourceKey === sourceKey);
      if (existing) return existing;
    }
    const scenePrimPath = findScenePrimPath(stage);
    try {
      buildScenePlan(stage, { scenePrimPath, append: state.machines.length > 0 });
    } catch (error) {
      throw new Error(`Unable to load USDA ${name || sourceKey || scenePrimPath}. ${error.message}`, { cause: error });
    }
    const { tintColor, extrusionColor } = extractMachineColors(stage, scenePrimPath);
    const machine = {
      id: `machine-${state.machineIdCounter++}`,
      stage,
      palette: createTintPalette(tintColor),
      tintColor,
      extrusionColor,
      name: name || null,
      scenePrimPath,
      sourceKey: sourceKey || null,
      sourceUrl: sourceUrl || null,
      sourceText: typeof sourceText === 'string' ? sourceText : null,
    };
    if (sourceKey && catalog.has(sourceKey)) {
      const entry = catalog.get(sourceKey);
      entry.tintColor = tintColor || null;
      entry.tintColorLoaded = true;
      entry.tintColorPromise = null;
      applyPresetMachineTint(sourceKey, tintColor || null);
    }
    state.machines.push(machine);
    quality?.ensureQualityMonitorForMachine?.(machine);
    updateMachineMenuUI();
    return machine;
  }

  function rebuildScene() {
    if (!dom.canvas || state.machines.length === 0) return;
    let isFirst = true;
    for (const machine of state.machines) {
      if (!refreshBakedStage(machine)) continue;
      setupScene(world, machine.stage, dom.canvas, {
        append: !isFirst,
        palette: machine.palette || null,
        scenePrimPath: machine.scenePrimPath,
        namespace: machine.id,
        tintColor: machine.tintColor || null,
        extrusionColor: machine.extrusionColor || null,
      });
      isFirst = false;
    }
    featureFlags.setPhysicsSubstepsState(world.getResource('physicsSubsteps'), { override: false });
    featureFlags.syncMotorStrengthState();
    featureFlags.setLineLayeringEnabledState(featureFlags.lineLayeringEnabled, { fromToggle: true });
    quality?.attachToRemoteSystem?.(getCommands()?.getRemoteSystem?.());
  }

  async function resetAfterMachineListChange({ resetView = false } = {}) {
    const commands = getCommands();
    if (state.machines.length === 0) {
      commands?.setReferenceVisibilityForReset?.();
      quality?.clearQualityMonitors?.();
      quality?.updateQualityHudVisibility?.();
      view?.resetForEmptyScene?.();
      runtime.setStageReady(false);
      view?.setSceneControlsEnabled?.(false);
      commands?.hidePrintStatus?.();
      commands?.stopAndClearWorkers?.();
      commands?.setPrintActive?.(false);
      return;
    }

    if (resetView) view?.resetViewStateDefaults?.();
    rebuildScene();
    view?.syncCanvasDimensions?.();
    runtime.setStageReady(true);
    view?.setSceneControlsEnabled?.(true);
    if (runtime.getGameControls()) {
      commands?.handleUserReset?.();
    } else {
      commands?.stopAndClearWorkers?.();
      commands?.resetJobTracking?.();
      commands?.setPrintActive?.(false);
      view?.reapplyViewState?.({ clearExtrusions: true });
      quality?.resetQualityMonitors?.({ keepReference: true });
      commands?.setReferenceVisibilityForReset?.();
    }
  }

  function buildPresetMachineOptions() {
    if (!dom.presetMachinesList) return;
    dom.presetMachinesList.innerHTML = '';
    presetOptionInputs.clear();
    presetOptionLabels.clear();
    presetOptionColorChips.clear();
    for (const [key, entry] of catalog.entries()) {
      const item = document.createElement('li');
      item.className = 'sim-machines-option';
      const label = document.createElement('label');
      label.className = 'sim-machines-option-label';
      label.dataset.sourceKey = key;
      const checkbox = document.createElement('input');
      checkbox.type = 'checkbox';
      checkbox.className = 'sim-machines-checkbox';
      checkbox.dataset.sourceKey = key;
      checkbox.value = key;
      const colorChip = createColorChip(entry.tintColor);
      const text = document.createElement('span');
      text.className = 'sim-machines-option-text';
      text.textContent = entry.label;
      label.append(checkbox, colorChip, text);
      item.append(label);
      dom.presetMachinesList.append(item);
      presetOptionInputs.set(key, checkbox);
      presetOptionLabels.set(key, label);
      presetOptionColorChips.set(key, colorChip);
      if (!entry.tintColorLoaded) {
        loadPresetTintColor(key).catch((error) => console.warn(`hp-sim-3d: tint color preload failed for ${key}.`, error));
      }
    }
  }

  function updateMachineMenuUI() {
    for (const [button, key] of [[dom.referenceReplayBtn, 'planeATargets'], [dom.encoderReplayBtn, 'planeAEncoders']]) {
      if (button) button.hidden = !resolvePresetCommand(key, state.lineLayeringEnabled, getActiveSourceKeys());
    }
    if (presetOptionInputs.size === 0) buildPresetMachineOptions();
    for (const [key, checkbox] of presetOptionInputs.entries()) {
      checkbox.checked = state.machines.some((m) => m.sourceKey === key);
    }
    if (dom.customMachinesSection && dom.customMachinesList) {
      dom.customMachinesList.innerHTML = '';
      const uploads = state.machines.filter((m) => !m.sourceKey);
      dom.customMachinesSection.classList.toggle('sim-hidden', uploads.length === 0);
      for (const machine of uploads) {
        const item = document.createElement('li');
        item.className = 'sim-machines-custom-item';
        const info = document.createElement('div');
        info.className = 'sim-machines-custom-info';
        const name = document.createElement('span');
        name.className = 'sim-machines-custom-name';
        name.textContent = machine.name || 'Uploaded scene';
        name.title = machine.sourceUrl || machine.name || machine.id;
        info.append(createColorChip(machine.tintColor), name);
        const removeBtn = document.createElement('button');
        removeBtn.type = 'button';
        removeBtn.className = 'sim-tertiary sim-machines-remove';
        removeBtn.textContent = 'Remove';
        removeBtn.dataset.machineId = machine.id;
        item.append(info, removeBtn);
        dom.customMachinesList.append(item);
      }
    }
    if (dom.machinesRemoveAllBtn) {
      const disabled = state.machines.length === 0;
      dom.machinesRemoveAllBtn.disabled = disabled;
      dom.machinesRemoveAllBtn.toggleAttribute('aria-disabled', disabled);
    }
    const names = state.machines.map((m) => m.name || catalog.get(m.sourceKey)?.label || 'Uploaded scene');
    if (dom.machinesCurrent) {
      dom.machinesCurrent.textContent = `: ${names.length === 1 ? names[0] : names.length === 0 ? 'none' : `${names.length} loaded`}`;
    }
    if (dom.machinesToggle) {
      dom.machinesToggle.title = names.length === 0 ? 'No machine loaded' : `Loaded: ${names.join(', ')}`;
    }
  }

  function enqueueMachineRegistration(stage, meta, { label, resetView = false } = {}) {
    return sceneQueue.enqueueSceneChange(async () => {
      const machine = registerMachine(stage, meta);
      if (!machine) return null;
      const tcps = extractTimeCodesPerSecond(stage);
      if (tcps) {
        const dt = 1.0 / tcps;
        if (state.simDtSec == null) state.simDtSec = dt;
        else if (Math.abs(dt - state.simDtSec) > 1e-6) {
          console.warn(`hp-sim-3d: USDA ${label} uses timeCodesPerSecond=${tcps}, which differs from the active simulation. Using existing dt=${state.simDtSec.toFixed(6)}s.`);
        }
      }
      await resetAfterMachineListChange({ resetView: resetView || state.machines.length === 1 });
      return machine;
    });
  }

  async function addUploadedMachine(file) {
    if (!file) return null;
    const label = file.name || 'uploaded.usda';
    let sourceText;
    try {
      sourceText = await file.text();
    } catch (error) {
      console.error(`hp-sim-3d: failed to read USDA file ${label}:`, error);
      return null;
    }
    let stage;
    try {
      stage = openBakedUsdaStage(sourceText, featureFlags.lineLayeringEnabled);
    } catch (error) {
      console.error(`hp-sim-3d: unable to bake/parse USDA file ${label}:`, error);
      return null;
    }
    return enqueueMachineRegistration(stage, { name: label, sourceText }, { label: `file ${label}` });
  }

  async function addCatalogMachine(sourceKey, { resetView = false } = {}) {
    const entry = sourceKey ? catalog.get(sourceKey) : null;
    if (!entry) return null;
    const existing = state.machines.find((m) => m.sourceKey === sourceKey);
    if (existing) return existing;
    let sourceText;
    let stage;
    try {
      sourceText = await loadCatalogUsdaSource(sourceKey);
      if (!machineForScene(`public/usd_scenes/${sourceKey}`, featureFlags.lineLayeringEnabled)
        && machineForScene(`public/usd_scenes/${sourceKey}`, false)) {
        featureFlags.setLineLayeringEnabledState(false);
      }
      stage = openBakedUsdaStage(sourceText, featureFlags.lineLayeringEnabled);
    } catch (error) {
      console.error(`hp-sim-3d: unable to bake/load USDA preset ${sourceKey}.`, error);
      return null;
    }
    return enqueueMachineRegistration(
      stage,
      { name: entry.label, sourceKey, sourceUrl: entry.url, sourceText },
      { label: `preset ${sourceKey}`, resetView },
    );
  }

  function loadDefaultMachine() {
    if (!catalog.has(defaultSourceKey)) {
      throw new Error(`hp-sim-3d: default USDA '${defaultSourceKey}' is not available.`);
    }
    return addCatalogMachine(defaultSourceKey, { resetView: true });
  }

  function removeMachineById(machineId) {
    return sceneQueue.enqueueSceneChange(async () => {
      const index = state.machines.findIndex((m) => m.id === machineId);
      if (index === -1) return;
      const [removed] = state.machines.splice(index, 1);
      quality?.removeQualityMonitor?.(removed.id);
      updateMachineMenuUI();
      await resetAfterMachineListChange({ resetView: state.machines.length === 0 });
    });
  }

  function removeAllMachines() {
    return sceneQueue.enqueueSceneChange(async () => {
      if (state.machines.length === 0) return;
      state.machines.length = 0;
      quality?.clearQualityMonitors?.();
      updateMachineMenuUI();
      await resetAfterMachineListChange({ resetView: true });
    });
  }

  function bindUi() {
    buildPresetMachineOptions();
    updateMachineMenuUI();
    dom.presetMachinesList?.addEventListener('change', (event) => {
      const target = event.target;
      if (!(target instanceof HTMLInputElement) || target.type !== 'checkbox' || !target.dataset?.sourceKey) return;
      const sourceKey = target.dataset.sourceKey;
      if (target.checked) {
        target.disabled = true;
        addCatalogMachine(sourceKey, { resetView: state.machines.length === 0 })
          .catch((error) => {
            console.error('hp-sim-3d: failed to add USDA preset from catalog.', error);
            target.checked = false;
          })
          .finally(() => {
            target.disabled = false;
            updateMachineMenuUI();
          });
        return;
      }
      const machine = state.machines.find((entry) => entry.sourceKey === sourceKey);
      if (machine) void removeMachineById(machine.id);
      else updateMachineMenuUI();
    });
    dom.customMachinesList?.addEventListener('click', (event) => {
      const machineId = event.target?.closest?.('button[data-machine-id]')?.dataset?.machineId;
      if (machineId) { event.preventDefault(); void removeMachineById(machineId); }
    });
    dom.machinesRemoveAllBtn?.addEventListener('click', (event) => {
      event.preventDefault();
      void removeAllMachines();
    });
  }

  return {
    bindUi,
    loadDefaultMachine,
    addCatalogMachine,
    addUploadedMachine,
    removeMachine: removeMachineById,
    removeAllMachines,
    getMachines,
    getActiveSourceKeys,
    getMachineDisplayName,
    getSimDtSec: () => state.simDtSec,
    rebuildScene,
    refreshBakedStages: () => state.machines.every(refreshBakedStage),
  };
}
