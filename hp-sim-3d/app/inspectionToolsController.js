import { PRESET_GCODE_MAP } from './commandPresetResolver.js';

const GCODE_MM_TO_SIM_SCALE = 0.001;
const GCODE_EXTRUSION_EPSILON = 1e-6;
const GCODE_INLINE_COMMENT_RE = /\(.*?\)/g;

// Use explicit PrusaSlicer millimetres only. Percentages, auto widths
// and missing metadata fall back to the renderer's nominal bead.
export function readBeadDimensions(text) {
  const mm = pattern => {
    const n = Number(pattern.exec(text)?.[1]);
    return n > 0 && n <= 50 ? n / 1000 : null;
  };
  return {
    width: mm(/^; perimeters extrusion width = ([\d.]+)mm\s*$/m) ??
      mm(/^; extrusion_width = ([\d.]+)\s*$/m),
    firstWidth: mm(/^; first layer extrusion width = ([\d.]+)mm\s*$/m),
    height: mm(/^; layer_height = ([\d.]+)\s*$/m),
    firstHeight: mm(/^; first_layer_height = ([\d.]+)\s*$/m),
  };
}

export function parseGcodeText(text, { includeTravel = false } = {}) {
  if (typeof text !== 'string' || text.length === 0) return { segments: [], bounds: null };
  const bounds = { minX: Infinity, minY: Infinity, minZ: Infinity, maxX: -Infinity, maxY: -Infinity, maxZ: -Infinity };
  const segments = [];
  const state = { position: { X: 0, Y: 0, Z: 0 }, extruder: 0, positionAbsolute: true, extrusionAbsolute: true, feedRate: null };

  const recordPoint = ([x, y, z]) => {
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    bounds.minX = Math.min(bounds.minX, x); bounds.maxX = Math.max(bounds.maxX, x);
    bounds.minY = Math.min(bounds.minY, y); bounds.maxY = Math.max(bounds.maxY, y);
    bounds.minZ = Math.min(bounds.minZ, z); bounds.maxZ = Math.max(bounds.maxZ, z);
  };

  for (const rawLine of text.split(/\r?\n/)) {
    let line = rawLine.trim();
    if (!line || line.startsWith(';')) continue;
    line = line.replace(GCODE_INLINE_COMMENT_RE, '');
    const semi = line.indexOf(';');
    if (semi >= 0) line = line.slice(0, semi);
    line = line.trim();
    if (!line) continue;

    const tokens = line.split(/\s+/);
    const primary = tokens[0].toUpperCase();
    const letter = primary.charAt(0);
    const code = Number.parseInt(primary.slice(1), 10);

    if (letter === 'M' && (code === 82 || code === 83)) { state.extrusionAbsolute = code === 82; continue; }
    if (letter === 'G' && (code === 90 || code === 91)) { state.positionAbsolute = code === 90; continue; }
    if (letter === 'G' && code === 92) {
      for (const token of tokens.slice(1)) {
        const axis = token.charAt(0).toUpperCase();
        const val = Number.parseFloat(token.slice(1));
        if (!Number.isFinite(val)) continue;
        if (axis === 'X' || axis === 'Y' || axis === 'Z') state.position[axis] = val;
        else if (axis === 'E') state.extruder = val;
      }
      continue;
    }
    if (!(letter === 'G' && (code === 0 || code === 1))) continue;

    const startPos = { ...state.position };
    const nextPos = { ...state.position };
    let rawE = null;
    let feedRate = state.feedRate;

    for (const token of tokens.slice(1)) {
      if (token.length < 2) continue;
      const axis = token.charAt(0).toUpperCase();
      const val = Number.parseFloat(token.slice(1));
      if (!Number.isFinite(val)) continue;
      if (axis === 'X' || axis === 'Y' || axis === 'Z') {
        nextPos[axis] = state.positionAbsolute ? val : state.position[axis] + val;
      } else if (axis === 'E') {
        rawE = val;
      } else if (axis === 'F') {
        feedRate = val;
      }
    }

    const extrusionDelta = rawE == null ? 0 : (state.extrusionAbsolute ? rawE - state.extruder : rawE);
    const nextExtruder = rawE == null ? state.extruder : (state.extrusionAbsolute ? rawE : state.extruder + rawE);
    const moveDistance = Math.hypot(nextPos.X - startPos.X, nextPos.Y - startPos.Y, nextPos.Z - startPos.Z);
    // Zero-length extrusion segments (prime after retract) stay so the reference accounts for all filament.
    if (extrusionDelta > GCODE_EXTRUSION_EPSILON || (includeTravel && moveDistance > 0)) {
      const segment = {
        start: [startPos.X, startPos.Y, startPos.Z],
        end: [nextPos.X, nextPos.Y, nextPos.Z],
        extrusion: extrusionDelta,
        feedRate: Number.isFinite(feedRate) ? feedRate : null,
        length: moveDistance,
      };
      segments.push(segment);
      recordPoint(segment.start);
      recordPoint(segment.end);
    }

    state.position = nextPos;
    state.extruder = nextExtruder;
    state.feedRate = feedRate;
  }

  return { segments, bounds: Number.isFinite(bounds.minX) ? bounds : null };
}

function scaleParsedGcode(parsed, scale = GCODE_MM_TO_SIM_SCALE) {
  // The parser owns these arrays. Convert in place so a large reference
  // like Benchy never needs a second copy of half a million segments.
  const { segments } = parsed;
  for (const segment of segments) {
    for (let i = 0; i < 3; i++) {
      segment.start[i] *= scale;
      segment.end[i] *= scale;
    }
    segment.length *= scale;
  }
  const b = parsed?.bounds;
  const bounds = b
    ? { minX: b.minX * scale, minY: b.minY * scale, minZ: b.minZ * scale, maxX: b.maxX * scale, maxY: b.maxY * scale, maxZ: b.maxZ * scale }
    : null;
  return { segments, bounds };
}

export function createInspectionToolsController({ world, state, dom, quality } = {}) {
  const referencePathCache = new Map();
  let activeLoad = 0;
  let measurePointerCandidate = null;
  const getOverlayState = () => state.referenceOverlay;

  function updateReferenceToggleUI() {
    const toggle = dom.referenceToggle;
    if (!toggle) return;
    const overlay = getOverlayState();
    const hasData = Array.isArray(overlay.segments) && overlay.segments.length > 0;
    toggle.disabled = !hasData;
    toggle.checked = hasData && Boolean(overlay.visible);
    const label = toggle.closest('label');
    if (hasData && overlay.metadata?.label) label?.setAttribute('title', `Reference: ${overlay.metadata.label}`);
    else label?.removeAttribute('title');
  }

  function syncToRenderSystem({ force = false } = {}) {
    const overlay = getOverlayState();
    // The bed is made to fit the part. Lines touch the same bed as is drawn.
    world.setResource?.('partBounds', overlay.metadata?.bounds ?? null);
    const renderSystem = world.getResource('renderSystem');
    if (typeof renderSystem?.setReferencePaths !== 'function' || (!force && !overlay.dirty)) return;
    renderSystem.setReferencePaths(overlay.segments || [], {
      color: overlay.color,
      metadata: overlay.metadata,
      visible: overlay.visible,
    });
    overlay.dirty = false;
  }

  function setSegments(segments, { metadata = null, color = null } = {}) {
    const overlay = getOverlayState();
    activeLoad += 1;
    overlay.segments = Array.isArray(segments) ? segments : null;
    overlay.metadata = metadata;
    overlay.key = metadata?.key || null;
    if (typeof color === 'string' && color.length > 0) overlay.color = color;
    else if (!overlay.color) overlay.color = '#79b1e0';
    overlay.dirty = true;
    if (!overlay.segments) overlay.visible = false;
    updateReferenceToggleUI();
    let prepared;
    quality?.forEachQualityMonitor?.((monitor) => {
      prepared = monitor.setReferenceSegments(overlay.segments, prepared);
    });
    syncToRenderSystem({ force: true });
  }

  function setVisibility(visible) {
    const overlay = getOverlayState();
    const target = Boolean(visible);
    if (!target) activeLoad += 1;
    if (overlay.visible === target) return;
    overlay.visible = target;
    overlay.dirty = true;
    updateReferenceToggleUI();
    syncToRenderSystem({ force: true });
  }

  async function loadReferencePath(cacheKey, loader, {
    includeTravel = false,
    metadataOverrides = {},
    color = null,
    setActive = false,
    makeVisible = false,
  } = {}) {
    const load = setActive ? ++activeLoad : null;
    let record = cacheKey ? referencePathCache.get(cacheKey) : null;
    if (!record) {
      const text = await loader();
      const parsed = parseGcodeText(text, { includeTravel });
      let totalLengthMm = 0;
      let totalExtrusionMm = 0;
      for (const s of parsed.segments) { totalLengthMm += s.length; totalExtrusionMm += s.extrusion; }
      const converted = scaleParsedGcode(parsed);
      const metadata = {
        ...metadataOverrides,
        bounds: converted.bounds,
        originalBounds: parsed.bounds,
        bead: readBeadDimensions(text),
        segmentCount: converted.segments.length,
        units: { source: 'mm', simulation: 'm', scale: GCODE_MM_TO_SIM_SCALE },
        totals: { lengthSim: totalLengthMm * GCODE_MM_TO_SIM_SCALE, extrusion: totalExtrusionMm },
      };
      if (!metadata.key && cacheKey) metadata.key = cacheKey;
      if (typeof color === 'string' && color) metadata.color = color;
      record = { segments: converted.segments, metadata, color: color || metadata.color || '#79b1e0' };
      if (cacheKey) referencePathCache.set(cacheKey, record);
    }
    if (setActive && (load === activeLoad || referencePathCache.get(cacheKey) === record)) {
      if (load === activeLoad) {
        setSegments(record.segments, { metadata: record.metadata, color: record.color || color || record.metadata?.color });
        if (makeVisible) setVisibility(true);
      }
    }
    return record;
  }

  async function loadForPreset(presetKey, { setActive = true, makeVisible = false } = {}) {
    const descriptor = PRESET_GCODE_MAP[presetKey];
    if (!descriptor?.url) return null;
    const cacheKey = `preset:${presetKey}`;
    try {
      return await loadReferencePath(cacheKey, async () => {
        const res = await fetch(descriptor.url, { cache: 'no-cache' });
        if (!res.ok) throw new Error(`Failed to fetch G-code from ${descriptor.url}: ${res.status}`);
        return res.text();
      }, {
        metadataOverrides: { key: cacheKey, label: descriptor.label || presetKey, source: { type: 'preset', presetKey, href: descriptor.url } },
        includeTravel: descriptor.includeTravel,
        color: descriptor.color,
        setActive,
        makeVisible,
      });
    } catch (error) {
      console.error('hp-sim-3d: failed to load preset G-code reference', presetKey, error);
      return null;
    }
  }

  async function loadFromFile(file, { setActive = true, makeVisible = false } = {}) {
    if (!file) return null;
    const cacheKey = `upload:${file.name}:${file.size}:${file.lastModified}`;
    try {
      return await loadReferencePath(cacheKey, () => file.text(), {
        metadataOverrides: {
          key: cacheKey,
          label: file.name,
          source: { type: 'upload', name: file.name, size: file.size },
          uploadedAt: Date.now(),
        },
        color: '#76c5bb',
        setActive,
        makeVisible,
      });
    } catch (error) {
      console.error('hp-sim-3d: failed to parse uploaded G-code reference', error);
      return null;
    }
  }

  function syncToolToggle(button, clearBtn, enabled) {
    button?.setAttribute('aria-pressed', String(enabled));
    button?.classList.toggle('is-active', enabled);
    clearBtn?.classList.toggle('sim-hidden', !enabled);
    clearBtn?.closest('.sim-tool-button')?.classList.toggle('is-open', enabled);
  }

  const updatePositionTraceToggleUI = () =>
    syncToolToggle(dom.positionTraceBtn, dom.positionTraceClearBtn, Boolean(world.getResource('renderSystem')?.positionTraceEnabled));

  const updateMeasureToggleUI = () => {
    const renderSystem = world.getResource('renderSystem');
    const enabled = Boolean(renderSystem?.measureEnabled);
    syncToolToggle(dom.measureBtn, dom.measureClearBtn, enabled);
    if (!enabled) renderSystem?.clearPositionTracePreview?.();
  };

  const formatPointMm = (p) =>
    `(${(p.x / GCODE_MM_TO_SIM_SCALE).toFixed(2)}, ${(p.y / GCODE_MM_TO_SIM_SCALE).toFixed(2)}, ${((Number.isFinite(p.z) ? p.z : 0) / GCODE_MM_TO_SIM_SCALE).toFixed(2)})`;

  function resolvePoint(renderSystem, event) {
    const resolved = renderSystem.resolvePositionTracePoint?.(world, event.clientX, event.clientY);
    if (resolved?.point) return resolved.point;
    const projected = renderSystem.projectClientToSim?.(event.clientX, event.clientY);
    if (!projected || !Number.isFinite(projected.x) || !Number.isFinite(projected.y)) return null;
    return { x: projected.x, y: projected.y, z: Number.isFinite(projected.z) ? projected.z : 0.0 };
  }

  function updatePositionTracePreviewFromPointer(event) {
    const renderSystem = world.getResource('renderSystem');
    const point = renderSystem?.measureEnabled && event.target === dom.canvas ? resolvePoint(renderSystem, event) : null;
    if (!point) renderSystem?.clearPositionTracePreview?.();
    else renderSystem.setPositionTracePreview?.(point, formatPointMm(point));
  }

  function handleMeasurePointerDown(event) {
    const renderSystem = world.getResource('renderSystem');
    const primary = (event.pointerType === 'mouse' && event.button === 0)
      || event.pointerType === 'touch' || event.pointerType === 'pen';
    measurePointerCandidate = renderSystem?.measureEnabled && event.target === dom.canvas && primary
      ? { pointerId: event.pointerId, clientX: event.clientX, clientY: event.clientY, startedAtMs: performance.now(), moved: false }
      : null;
  }

  function handleMeasurePointerMove(event) {
    if (!measurePointerCandidate || event.pointerId !== measurePointerCandidate.pointerId) return;
    if ((event.clientX - measurePointerCandidate.clientX) ** 2 + (event.clientY - measurePointerCandidate.clientY) ** 2 > 36) {
      measurePointerCandidate.moved = true;
    }
  }

  function handleMeasurePointerUp(event) {
    if (!measurePointerCandidate || event.pointerId !== measurePointerCandidate.pointerId) return;
    const candidate = measurePointerCandidate;
    measurePointerCandidate = null;
    if (candidate.moved || performance.now() - candidate.startedAtMs > 350 || event.target !== dom.canvas) return;
    const renderSystem = world.getResource('renderSystem');
    const point = renderSystem?.measureEnabled ? resolvePoint(renderSystem, event) : null;
    if (!point || !Number.isFinite(point.x) || !Number.isFinite(point.y)) return;
    const label = formatPointMm(point);
    renderSystem.addMeasureMarker?.(point.x, point.y, label, point.z);
    renderSystem.setPositionTracePreview?.(point, label);
    renderSystem.update?.(world, 0);
  }

  function clearMeasurePointer() {
    measurePointerCandidate = null;
    world.getResource('renderSystem')?.clearPositionTracePreview?.();
  }

  function bindUi() {
    dom.referenceToggle?.addEventListener('change', () => {
      if (getOverlayState().segments?.length > 0) setVisibility(dom.referenceToggle.checked);
    });
    const bindTool = (btn, clearBtn, flagProp, setter, clearMethod, syncUi) => {
      btn?.addEventListener('click', (e) => {
        e.preventDefault();
        const rs = world.getResource('renderSystem');
        if (typeof rs?.[setter] !== 'function') return;
        rs[setter](!rs[flagProp]);
        rs.update?.(world, 0);
        syncUi();
      });
      clearBtn?.addEventListener('click', (e) => {
        e.preventDefault();
        e.stopPropagation();
        const rs = world.getResource('renderSystem');
        rs?.[clearMethod]?.();
        rs?.update?.(world, 0);
      });
    };
    bindTool(dom.positionTraceBtn, dom.positionTraceClearBtn, 'positionTraceEnabled', 'setPositionTraceEnabled', 'clearPositionTracePoints', updatePositionTraceToggleUI);
    bindTool(dom.measureBtn, dom.measureClearBtn, 'measureEnabled', 'setMeasureEnabled', 'clearMeasureMarkers', updateMeasureToggleUI);
    updateReferenceToggleUI();
  }

  return {
    bindUi,
    getState: getOverlayState,
    setSegments,
    setVisibility,
    syncToRenderSystem,
    loadForPreset,
    loadFromFile,
    updateReferenceToggleUI,
    updatePositionTraceToggleUI,
    updateMeasureToggleUI,
    handleMeasurePointerDown,
    handleMeasurePointerMove,
    handleMeasurePointerUp,
    clearMeasurePointer,
    updatePositionTracePreviewFromPointer,
  };
}
