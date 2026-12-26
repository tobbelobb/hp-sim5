import { PRESET_GCODE_MAP } from './commandPresetResolver.js';

const GCODE_MM_TO_SIM_SCALE = 0.001;
const GCODE_EXTRUSION_EPSILON = 1e-6;
const GCODE_INLINE_COMMENT_RE = /\(.*?\)/g;
const GCODE_LINE_NUMBER_RE = /^N\d+\s*/i;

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

// What the firmware that runs the compiled job does with G-code the job leaves
// unsaid, so the reference path follows the motion actually printed.
// RRF: every shipped RRF/run/*/sys/config*.g sets M83 and the job inherits it;
// RRF executes G2/G3 arcs, honours G20 inches and checks line checksums.
// RRF's G90/G91 set only X, Y and Z; E follows M82/M83 alone (GCodes2.cpp).
// Klipper: absolute E by default, [gcode_arcs] with 1 mm resolution in
// catalogue profiles. Klipper rejects G20. Its G91 makes
// E relative too, and G90 restores the M82/M83 choice (extras/gcode_move.py).
export const GCODE_FIRMWARE_DIALECTS = Object.freeze({
  rrf: Object.freeze({ extrusionAbsolute: false, relativeAxesMakeExtrusionRelative: false, arcs: true, inches: true, checksums: true }),
  klipper: Object.freeze({ extrusionAbsolute: true, relativeAxesMakeExtrusionRelative: true, arcs: true, inches: false, checksums: false }),
});
export const DEFAULT_GCODE_FIRMWARE = 'rrf';

// RRF drops a numbered line whose XOR checksum, of every character before the
// '*', differs from the 1 to 3 digits after it. Klipper ignores checksums.
// RRF's 5-digit CRC-16 form is passed through unchecked.
function hasBadXorChecksum(rawLine) {
  const star = rawLine.indexOf('*');
  const declared = /^\*(\d+)/.exec(rawLine.slice(star))?.[1];
  if (star < 0 || declared == null || declared.length === 5) return false;
  if (declared.length > 3) return true;
  let checksum = 0;
  for (let k = 0; k < star; k++) checksum ^= rawLine.charCodeAt(k);
  return checksum !== Number(declared);
}

// RRF's arc segmentation (ReprapFirmware/src/Config/Configuration.h, GCodes::DoArcMove).
const ARC_MAX_DEVIATION_MM = 0.005;
const ARC_MIN_SEGMENT_MM = 0.02;
const ARC_MAX_SEGMENT_MM = 1.0;
const ARC_MAX_SEGMENTS_PER_SEC = 200;
const ARC_MAX_RADIUS_ERROR_MM = 0.05;
const INCH_TO_MM = 25.4;
const LINEAR_AXES = ['X', 'Y', 'Z'];
// G17, G18, G19 arc planes as RRF orders them: XY, ZX, YZ.
const ARC_PLANE_FIRST_AXIS = [0, 2, 1];

// Points after `start` along a G2/G3 arc, ending at the commanded end, or null
// where RRF rejects the arc and leaves the position unchanged.
function interpolateArc(start, words, { clockwise, plane, positionAbsolute, unitScale, feedRateMmPerMin, klipper }) {
  // Klipper uses XZ rather than ZX in G18 and only accepts centre offsets in G90.
  if (klipper && (!positionAbsolute || 'R' in words)) return null;
  if (klipper && plane === 1) clockwise = !clockwise;
  const a0 = ARC_PLANE_FIRST_AXIS[plane];
  const a1 = (a0 + 1) % 3;
  const a2 = 3 - a0 - a1;
  const distance = (letter) => (Number.isFinite(words[letter]) ? words[letter] * unitScale : null);
  const target = (axis) => {
    const value = distance(LINEAR_AXES[axis]);
    if (value == null) return start[axis];
    return positionAbsolute ? value : start[axis] + value;
  };
  const end = [0, 1, 2].map(target);
  const d0 = end[a0] - start[a0];
  const d1 = end[a1] - start[a1];
  let i;
  let j;
  let radius;
  const r = distance('R');
  if (r != null) {
    const dSquared = d0 * d0 + d1 * d1;
    if (dSquared === 0) return null;
    const hSquared = r * r - dSquared / 4;
    let hDivD = 0;
    if (hSquared >= 0) hDivD = Math.sqrt(hSquared / dSquared);
    else if (hSquared < -0.02 * r * r) return null;
    // Positive R takes the shorter arc, negative R the longer one.
    if ((clockwise && r < 0) || (!clockwise && r > 0)) hDivD = -hDivD;
    i = d0 / 2 + d1 * hDivD;
    j = d1 / 2 - d0 * hDivD;
    radius = Math.abs(r);
  } else {
    // Centre offsets are relative to the start point in G90 and G91 alike.
    i = distance(String.fromCharCode(73 + a0)) ?? 0;
    j = distance(String.fromCharCode(73 + a1)) ?? 0;
    if (i === 0 && j === 0) return null;
    radius = Math.hypot(i, j);
    const finalRadius = Math.hypot(end[a0] - start[a0] - i, end[a1] - start[a1] - j);
    if (!klipper && Math.abs(finalRadius - radius) > ARC_MAX_RADIUS_ERROR_MM) return null;
  }
  const c0 = start[a0] + i;
  const c1 = start[a1] + j;
  const startAngle = Math.atan2(-j, -i);
  let totalArc = 2 * Math.PI;
  if (d0 !== 0 || d1 !== 0) {
    const finalAngle = Math.atan2(end[a1] - c1, end[a0] - c0);
    totalArc = clockwise ? startAngle - finalAngle : finalAngle - startAngle;
    if (totalArc < 0) totalArc += 2 * Math.PI;
  }
  let segmentLength = Math.sqrt(8 * radius * ARC_MAX_DEVIATION_MM);
  if (Number.isFinite(feedRateMmPerMin) && feedRateMmPerMin > 0) {
    segmentLength = Math.min(segmentLength, feedRateMmPerMin / 60 / ARC_MAX_SEGMENTS_PER_SEC);
  }
  segmentLength = Math.min(ARC_MAX_SEGMENT_MM, Math.max(ARC_MIN_SEGMENT_MM, segmentLength));
  const count = klipper
    ? Math.max(1, Math.floor(Math.hypot(radius * totalArc, end[a2] - start[a2])))
    : Math.max(1, Math.floor((radius * totalArc) / segmentLength + 0.8));
  const step = (clockwise ? -totalArc : totalArc) / count;
  const points = [];
  for (let k = 1; k < count; k++) {
    const point = [0, 0, 0];
    const angle = startAngle + k * step;
    point[a0] = c0 + radius * Math.cos(angle);
    point[a1] = c1 + radius * Math.sin(angle);
    point[a2] = start[a2] + (end[a2] - start[a2]) * (k / count);
    points.push(point);
  }
  points.push(end);
  return points;
}

export function parseGcodeText(text, { includeTravel = false, firmware = DEFAULT_GCODE_FIRMWARE } = {}) {
  if (typeof text !== 'string' || text.length === 0) return { segments: [], bounds: null };
  const dialect = GCODE_FIRMWARE_DIALECTS[firmware] ?? GCODE_FIRMWARE_DIALECTS[DEFAULT_GCODE_FIRMWARE];
  const bounds = { minX: Infinity, minY: Infinity, minZ: Infinity, maxX: -Infinity, maxY: -Infinity, maxZ: -Infinity };
  const segments = [];
  const state = {
    position: [0, 0, 0],
    extruder: 0,
    positionAbsolute: true,
    extrusionAbsolute: dialect.extrusionAbsolute,
    // Raw F word; RRF converts it with the units in force at each move.
    feedRate: null,
    unitScale: 1,
    plane: 0,
  };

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
    // Both firmwares skip a leading line number; after one, '*' starts the checksum.
    const numbered = GCODE_LINE_NUMBER_RE.exec(line);
    if (numbered) {
      line = line.slice(numbered[0].length);
      const star = line.indexOf('*');
      if (star >= 0) {
        if (dialect.checksums && hasBadXorChecksum(rawLine)) continue;
        line = line.slice(0, star);
      }
      line = line.trim();
    }
    if (!line) continue;

    const tokens = line.split(/\s+/);
    const primary = tokens[0].toUpperCase();
    const letter = primary.charAt(0);
    const code = Number.parseInt(primary.slice(1), 10);
    const words = {};
    for (const token of tokens.slice(1)) {
      if (token.length < 2) continue;
      const value = Number.parseFloat(token.slice(1));
      if (Number.isFinite(value)) words[token.charAt(0).toUpperCase()] = value;
    }

    if (letter === 'M' && (code === 82 || code === 83)) { state.extrusionAbsolute = code === 82; continue; }
    if (letter !== 'G') continue;
    if (code === 90 || code === 91) { state.positionAbsolute = code === 90; continue; }
    if (code === 20 || code === 21) { if (dialect.inches) state.unitScale = code === 20 ? INCH_TO_MM : 1; continue; }
    if (code >= 17 && code <= 19) { state.plane = code - 17; continue; }
    if (code === 92) {
      LINEAR_AXES.forEach((axis, index) => {
        if (axis in words) state.position[index] = words[axis] * state.unitScale;
      });
      if ('E' in words) state.extruder = words.E * state.unitScale;
      continue;
    }
    const arc = code === 2 || code === 3;
    if (!(code === 0 || code === 1 || (arc && dialect.arcs))) continue;

    const startPos = state.position;
    const rawFeed = 'F' in words ? words.F : state.feedRate;
    const feedRate = Number.isFinite(rawFeed) ? rawFeed * state.unitScale : null;
    let points;
    if (arc) {
      points = interpolateArc(startPos, words, {
        klipper: firmware === 'klipper',
        clockwise: code === 2,
        plane: state.plane,
        positionAbsolute: state.positionAbsolute,
        unitScale: state.unitScale,
        feedRateMmPerMin: feedRate,
      });
      if (!points) continue;
    } else {
      points = [LINEAR_AXES.map((axis, index) => {
        if (!(axis in words)) return startPos[index];
        const value = words[axis] * state.unitScale;
        return state.positionAbsolute ? value : startPos[index] + value;
      })];
    }

    const rawE = 'E' in words ? words.E * state.unitScale : null;
    const extrusionAbsolute = state.extrusionAbsolute
      && (state.positionAbsolute || !dialect.relativeAxesMakeExtrusionRelative);
    const extrusionDelta = rawE == null ? 0 : (extrusionAbsolute ? rawE - state.extruder : rawE);
    const nextExtruder = rawE == null ? state.extruder : (extrusionAbsolute ? rawE : state.extruder + rawE);
    // Zero-length extrusion segments (prime after retract) stay so the reference accounts for all filament.
    const extruding = extrusionDelta > GCODE_EXTRUSION_EPSILON;
    let from = startPos;
    for (const to of points) {
      const moveDistance = Math.hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
      if (extruding || (includeTravel && moveDistance > 0)) {
        const segment = {
          start: [...from],
          end: [...to],
          extrusion: extrusionDelta / points.length,
          feedRate,
          length: moveDistance,
        };
        segments.push(segment);
        recordPoint(segment.start);
        recordPoint(segment.end);
      }
      from = to;
    }

    state.position = [...from];
    state.extruder = nextExtruder;
    state.feedRate = rawFeed;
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
    firmware = DEFAULT_GCODE_FIRMWARE,
    metadataOverrides = {},
    color = null,
    setActive = false,
    makeVisible = false,
  } = {}) {
    const load = setActive ? ++activeLoad : null;
    let record = cacheKey ? referencePathCache.get(cacheKey) : null;
    if (!record) {
      const text = await loader();
      const parsed = parseGcodeText(text, { includeTravel, firmware });
      let totalLengthMm = 0;
      let totalExtrusionMm = 0;
      for (const s of parsed.segments) { totalLengthMm += s.length; totalExtrusionMm += s.extrusion; }
      const converted = scaleParsedGcode(parsed);
      const metadata = {
        ...metadataOverrides,
        firmware,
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

  // firmware names the dialect that runs the job (see GCODE_FIRMWARE_DIALECTS).
  async function loadForPreset(presetKey, { setActive = true, makeVisible = false, firmware = DEFAULT_GCODE_FIRMWARE } = {}) {
    const descriptor = PRESET_GCODE_MAP[presetKey];
    if (!descriptor?.url) return null;
    const cacheKey = `preset:${presetKey}:${firmware}`;
    try {
      return await loadReferencePath(cacheKey, async () => {
        const res = await fetch(descriptor.url, { cache: 'no-cache' });
        if (!res.ok) throw new Error(`Failed to fetch G-code from ${descriptor.url}: ${res.status}`);
        return res.text();
      }, {
        metadataOverrides: { key: cacheKey, label: descriptor.label || presetKey, source: { type: 'preset', presetKey, href: descriptor.url } },
        includeTravel: descriptor.includeTravel,
        firmware,
        color: descriptor.color,
        setActive,
        makeVisible,
      });
    } catch (error) {
      console.error('hp-sim-3d: failed to load preset G-code reference', presetKey, error);
      return null;
    }
  }

  async function loadFromFile(file, { setActive = true, makeVisible = false, firmware = DEFAULT_GCODE_FIRMWARE } = {}) {
    if (!file) return null;
    const cacheKey = `upload:${file.name}:${file.size}:${file.lastModified}:${firmware}`;
    try {
      return await loadReferencePath(cacheKey, () => file.text(), {
        metadataOverrides: {
          key: cacheKey,
          label: file.name,
          source: { type: 'upload', name: file.name, size: file.size },
          uploadedAt: Date.now(),
        },
        firmware,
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
