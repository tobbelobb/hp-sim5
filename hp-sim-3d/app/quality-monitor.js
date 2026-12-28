const DEG_TO_RAD = Math.PI / 180;
const DEFAULT_HUD_ACCENT = '#7ae2ff';
const REMOTE_SYSTEM_BINDINGS = new WeakMap();

const clamp = (v, min, max) => (Number.isFinite(v) ? Math.min(Math.max(v, min), max) : min);
const formatLengthMm = (m) => (!Number.isFinite(m) ? '--' : (Math.abs(m * 1000) >= 10 ? (m * 1000).toFixed(1) : (m * 1000).toFixed(2)));
const formatPercent = (v) => (Number.isFinite(v) ? `${(v * 100).toFixed(1)}%` : '--');
const sanitizeHexColor = (v) => (typeof v === 'string' && /^#[0-9a-fA-F]{6}$/.test(v.trim()) ? v.trim() : null);
const now = () => globalThis.performance?.now?.() ?? Date.now();

export function escapeHtml(value) {
  if (typeof value !== 'string') return '';
  return value.replace(/[&<>"']/g, (ch) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[ch]));
}

// Distances binned on a log scale (2 % wide bins from 0.1 µm to 10 m), so any
// percentile is read off to within one bin, in O(1) memory and time per sample.
class DistanceHistogram {
  constructor() {
    this.min = 1e-7;
    this.logRatio = Math.log(1.02);
    this.counts = new Float64Array(Math.ceil(Math.log(10 / this.min) / this.logRatio) + 1);
    this.reset();
  }

  reset() {
    this.counts.fill(0);
    this.count = 0;
    this.sumSquares = 0;
    this.max = 0;
  }

  observe(distance) {
    const bin = distance <= this.min
      ? 0
      : Math.min(this.counts.length - 1, Math.ceil(Math.log(distance / this.min) / this.logRatio));
    this.counts[bin] += 1;
    this.count += 1;
    this.sumSquares += distance * distance;
    if (distance > this.max) this.max = distance;
  }

  rms() {
    return this.count > 0 ? Math.sqrt(this.sumSquares / this.count) : NaN;
  }

  quantile(p) {
    if (this.count === 0) return NaN;
    const rank = p * this.count;
    let cumulative = 0;
    for (let bin = 0; bin < this.counts.length; bin += 1) {
      cumulative += this.counts[bin];
      if (cumulative >= rank) {
        return Math.min(this.max, bin === 0 ? this.min : this.min * Math.exp(bin * this.logRatio));
      }
    }
    return this.max;
  }
}

function distancePointToSegment(px, py, pz, ax, ay, az, bx, by, bz) {
  const abx = bx - ax;
  const aby = by - ay;
  const abz = bz - az;
  const lengthSq = abx * abx + aby * aby + abz * abz;
  const t = lengthSq > 0 ? clamp(((px - ax) * abx + (py - ay) * aby + (pz - az) * abz) / lengthSq, 0, 1) : 0;
  return Math.hypot(px - (ax + t * abx), py - (ay + t * aby), pz - (az + t * abz));
}

// Shape penalties measure distortion after removing the estimated print offset.
// A rigidly shifted print is penalized separately for placement.
// Each term deducts weight * (1 - exp(-value / scale)) points. Weights sum to 100.
// Scales are in metres, except for missed steps, which is a count.
const SCORE_TERMS = Object.freeze([
  { key: 'shapeP95', label: 'Shape 95%', weight: 45, scale: 0.001 },
  { key: 'shapeRms', label: 'Shape RMS', weight: 20, scale: 0.0006 },
  { key: 'cornerError', label: 'Corners', weight: 10, scale: 0.001 },
  { key: 'settleDistance', label: 'Ringing', weight: 5, scale: 0.005 },
  { key: 'offset', label: 'Offset', weight: 10, scale: 0.005 },
  { key: 'missedSteps', label: 'Missed steps', weight: 10, scale: 20 },
]);

export class QualityMonitor {
  constructor({ hudElement = null } = {}) {
    this.hudElement = hudElement || null;
    this.machineId = null;
    this.machineLabel = null;
    this.machineTintColor = null;
    this.hudAccentColor = DEFAULT_HUD_ACCENT;
    this.visibilityCallback = null;
    this._lastHudHidden = null;
    this.entries = [];
    this.corners = [];
    this.totalExtrusion = 0;
    this.enabled = true;
    this.contourHistogram = new DistanceHistogram();
    this.trackingHistogram = new DistanceHistogram();
    this.shapeHistogram = new DistanceHistogram();
    this.remoteSystem = null;
    this.boundExtrusionListener = (event) => this.recordExtrusion(event);
    this.motorDiagnosticsProvider = null;
    this.qualityDetailsExpanded = false;
    this.missedStepsExpanded = false;
    this.detailsExpandedCallback = null;
    this.metrics = null;
    this.metricsDirty = true;
    this.lastHudRefreshMs = -Infinity;

    // Path distances are in metres. Extrusion is in millimetres of filament.
    this.tolerance = 0.0005; // Reporting, corner settling, and the start of extrusion tint.
    this.fineTolerance = 0.00025; // Stricter tolerance for reporting.
    this.penaltyHardThreshold = 0.0015; // Deviation that saturates the extrusion tint.
    this.contourSearchWindow = 0.005; // Search distance on each side of the matched and intended points.
    this.contourMaxLagWindow = 0.025; // Maximum following lag tracked before lag itself counts as deviation.
    this.travelSyncExtrusion = 0.1; // Allowed extrusion mismatch at a travel boundary.
    this.cornerAngleThreshold = 45 * DEG_TO_RAD; // Minimum turn angle in radians.
    this.cornerWindow = 0.006; // Path distance on either side used to measure corner deviation.
    this.cornerSettleWindow = 0.016; // Path distance after a corner used to assess settling.
    this.hudRefreshIntervalMs = 250;

    this.boundHudPointerDown = (e) => this._handleHudToggle(e, false);
    this.boundHudClick = (e) => this._handleHudToggle(e, true);
    this.hudElement?.addEventListener?.('pointerdown', this.boundHudPointerDown);
    this.hudElement?.addEventListener?.('click', this.boundHudClick);

    this._resetAccumulators();
  }

  setVisibilityCallback(callback) {
    this.visibilityCallback = typeof callback === 'function' ? callback : null;
    this._notifyHudVisibility();
  }

  setDetailsExpandedCallback(callback) {
    this.detailsExpandedCallback = typeof callback === 'function' ? callback : null;
  }

  _notifyHudVisibility() {
    if (!this.hudElement || !this.visibilityCallback) return;
    const hidden = this.hudElement.classList.contains('sim-hidden');
    if (this._lastHudHidden === hidden) return;
    this._lastHudHidden = hidden;
    try { this.visibilityCallback(!hidden); } catch {}
  }

  setMachineContext({ id = null, label = null, tintColor = null } = {}) {
    this.machineId = typeof id === 'string' && id.length > 0 ? id : null;
    this.machineLabel = typeof label === 'string' && label.length > 0 ? label : null;
    this.machineTintColor = sanitizeHexColor(tintColor);
    this.hudAccentColor = this.machineTintColor || DEFAULT_HUD_ACCENT;
    this.hudElement?.style.setProperty('--quality-accent', this.hudAccentColor);
    this.refreshHud(true);
  }

  attachRemoteSystem(system) {
    if (typeof system?.setExtrusionListener !== 'function' || this.remoteSystem === system) return;
    this.detachRemoteSystem();
    let binding = REMOTE_SYSTEM_BINDINGS.get(system);
    if (!binding) {
      binding = {
        monitors: new Set(),
        listener: (event) => {
          for (const monitor of binding.monitors) {
            try { monitor.boundExtrusionListener(event); } catch (err) { console.warn('QualityMonitor: extrusion listener error', err); }
          }
        },
      };
      REMOTE_SYSTEM_BINDINGS.set(system, binding);
      system.setExtrusionListener(binding.listener);
    }
    binding.monitors.add(this);
    this.remoteSystem = system;
  }

  setMotorDiagnosticsProvider(provider) {
    this.motorDiagnosticsProvider = typeof provider === 'function' ? provider : null;
    this.refreshHud(true);
  }

  detachRemoteSystem() {
    if (!this.remoteSystem) return;
    const binding = REMOTE_SYSTEM_BINDINGS.get(this.remoteSystem);
    if (binding) {
      binding.monitors.delete(this);
      if (binding.monitors.size === 0) {
        try { this.remoteSystem.setExtrusionListener(null); } catch {}
        REMOTE_SYSTEM_BINDINGS.delete(this.remoteSystem);
      }
    }
    this.remoteSystem = null;
  }

  _resetAccumulators() {
    this.extrusionCursor = 0;
    this.entryIndex = 0;
    this.matchedArc = 0;
    this.matchedIndex = 0;
    this.shapeMatchedArc = 0;
    this.shapeMatchedIndex = 0;
    this.nextCornerIndex = 0;
    this.activeCorners = [];
    this.sampleCount = 0;
    this.withinToleranceCount = 0;
    this.withinFineToleranceCount = 0;
    this.contourHistogram.reset();
    this.trackingHistogram.reset();
    this.shapeHistogram.reset();
    this.contourHorizontalSumSquares = 0;
    this.contourVerticalSumSquares = 0;
    this.offsetNormal = [0, 0, 0, 0, 0, 0];
    this.offsetRight = [0, 0, 0];
    this.offsetEstimate = new Float64Array(3);
    this.alongPathSum = 0;
    this.cornerStats = { count: 0, deviationSum: 0, deviationMax: 0, overshootSum: 0, overshootMax: 0, settleSum: 0, settleMax: 0 };
  }

  reset({ keepReference = false } = {}) {
    this.metricsDirty = true;
    this.metrics = null;
    this._resetAccumulators();
    if (!keepReference) {
      this.entries = [];
      this.corners = [];
      this.referenceArrays = null;
      this.totalExtrusion = 0;
    }
    this.refreshHud();
  }

  dispose() {
    this.detachRemoteSystem();
    this.setVisibilityCallback(null);
    this.hudElement?.removeEventListener?.('pointerdown', this.boundHudPointerDown);
    this.hudElement?.removeEventListener?.('click', this.boundHudClick);
    this.hudElement = null;
  }

  clearReference() {
    this.reset({ keepReference: false });
  }

  // Machines following the same print can share the read-only path index.
  // Each monitor still keeps its own cursor, active corners and scores.
  setReferenceSegments(segments, prepared = null) {
    if (!Array.isArray(segments) || segments.length === 0) {
      this.clearReference();
      return;
    }
    if (prepared) {
      this.entries = prepared.entries;
      this.corners = prepared.corners;
      this.referenceArrays = prepared.referenceArrays;
      this.totalExtrusion = prepared.totalExtrusion;
    } else {
      this._prepareEntries(segments);
      this._prepareCorners();
      const { entries, corners, referenceArrays, totalExtrusion } = this;
      prepared = { entries, corners, referenceArrays, totalExtrusion };
    }
    this.reset({ keepReference: true });
    return prepared;
  }

  recordExtrusion(event) {
    if (!event || this.entries.length === 0) return;
    if (this.machineId && event.machineId !== this.machineId) return;
    const pos = event.pos;
    const length = Number(event.length);
    if (!Array.isArray(pos) || pos.length < 3 || !(length > 0)) return;
    const [x, y, z] = [Number(pos[0]), Number(pos[1]), Number(pos[2])];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    this._recordNormalizedExtrusion(x, y, z, length, this.enabled ? event : null);
    if (this.enabled && now() - this.lastHudRefreshMs >= this.hudRefreshIntervalMs) this.refreshHud();
  }

  setEnabled(flag) {
    const next = Boolean(flag);
    if (this.enabled === next) return;
    this.enabled = next;
    if (this.enabled) {
      this.refreshHud(true);
    } else if (this.hudElement) {
      this.hudElement.classList.add('sim-hidden');
      this._notifyHudVisibility();
    }
  }

  runFinalCheck() {
    if (this.entries.length === 0) return;
    for (const corner of this.activeCorners) this._finalizeCorner(corner);
    this.activeCorners = [];
    this.metricsDirty = true;
    this.refreshHud(true);
  }

  getMetrics() {
    return this.metrics ? { ...this.metrics } : null;
  }

  // The cursor keeps moving even while live quality reports are switched off.
  get progress() {
    return this.totalExtrusion > 0 ? this.extrusionCursor / this.totalExtrusion : NaN;
  }

  _prepareEntries(segments) {
    this.entries = [];
    let arcLength = 0;
    let extrusion = 0;
    for (const seg of segments) {
      const start = seg?.start;
      const end = seg?.end;
      const segE = Number(seg?.extrusion);
      if (!Array.isArray(start) || !Array.isArray(end) || !(segE > 0)) continue;
      const s = [Number(start[0]), Number(start[1]), Number(start[2])];
      const e = [Number(end[0]), Number(end[1]), Number(end[2])];
      if (!s.every(Number.isFinite) || !e.every(Number.isFinite)) continue;
      const delta = [e[0] - s[0], e[1] - s[1], e[2] - s[2]];
      const length = Math.hypot(delta[0], delta[1], delta[2]);
      const prev = this.entries[this.entries.length - 1];
      const contiguous = Boolean(prev) && prev.length > 0 && length > 0
        && Math.hypot(s[0] - prev.end[0], s[1] - prev.end[1], s[2] - prev.end[2]) < 1e-9;
      this.entries.push({
        start: s,
        end: e,
        delta,
        length,
        tangent: length > 0 ? delta.map((v) => v / length) : [0, 0, 0],
        contiguous,
        arcStart: arcLength,
        extrusionStart: extrusion,
        extrusion: segE,
      });
      arcLength += length;
      extrusion += segE;
    }
    this.totalExtrusion = extrusion;
    const n = this.entries.length;
    const ref = {
      count: n,
      startX: new Float64Array(n), startY: new Float64Array(n), startZ: new Float64Array(n),
      deltaX: new Float64Array(n), deltaY: new Float64Array(n), deltaZ: new Float64Array(n),
      inverseLengthSq: new Float64Array(n), arcStart: new Float64Array(n), arcEnd: new Float64Array(n),
    };
    this.entries.forEach((entry, i) => {
      [ref.startX[i], ref.startY[i], ref.startZ[i]] = entry.start;
      [ref.deltaX[i], ref.deltaY[i], ref.deltaZ[i]] = entry.delta;
      ref.inverseLengthSq[i] = entry.length > 0 ? 1 / (entry.length * entry.length) : 0;
      ref.arcStart[i] = entry.arcStart;
      ref.arcEnd[i] = entry.arcStart + entry.length;
    });
    this.referenceArrays = ref;
  }

  _prepareCorners() {
    this.corners = [];
    const entries = this.entries;
    const runStart = new Float64Array(entries.length);
    const runEnd = new Float64Array(entries.length);
    for (let i = 0; i < entries.length; i += 1) {
      runStart[i] = entries[i].contiguous ? runStart[i - 1] : entries[i].arcStart;
    }
    for (let i = entries.length - 1; i >= 0; i -= 1) {
      runEnd[i] = i + 1 < entries.length && entries[i + 1].contiguous
        ? runEnd[i + 1]
        : entries[i].arcStart + entries[i].length;
    }
    for (let i = 1; i < entries.length; i += 1) {
      const entry = entries[i];
      if (!entry.contiguous) continue;
      const a = entries[i - 1].tangent;
      const b = entry.tangent;
      const angle = Math.acos(clamp(a[0] * b[0] + a[1] * b[1] + a[2] * b[2], -1, 1));
      if (angle < this.cornerAngleThreshold) continue;
      this.corners.push({
        arcLength: entry.arcStart,
        vertex: entry.start,
        angle,
        windowStart: Math.max(runStart[i], entry.arcStart - this.cornerWindow),
        windowEnd: Math.min(runEnd[i], entry.arcStart + Math.max(this.cornerWindow, this.cornerSettleWindow)),
        settleEnd: Math.min(runEnd[i], entry.arcStart + this.cornerSettleWindow),
      });
    }
    for (let i = 0; i + 1 < this.corners.length; i += 1) {
      this.corners[i].settleEnd = Math.min(this.corners[i].settleEnd, this.corners[i + 1].arcLength);
    }
  }

  _locateIntended(sx, sy, sz, length) {
    // Firmware rounds extrusion to whole steps, so the extrusion cursor can
    // lead or lag the reference at a travel move. Resync symmetrically across
    // real travel jumps once the nozzle has actually arrived on the new line,
    // without letting lag or a print offset ratchet the cursor forward.
    const entries = this.entries;
    const isRealTravel = (prev, next) => {
      if (!next || next.contiguous) return false;
      const dx = next.start[0] - prev.end[0];
      const dy = next.start[1] - prev.end[1];
      const dz = next.start[2] - prev.end[2];
      return dx * dx + dy * dy + dz * dz > 1e-18;
    };
    const distanceToRunSq = (endIndex) => {
      const ref = this.referenceArrays;
      const endEntry = entries[endIndex];
      const fCur = clamp((this.extrusionCursor - endEntry.extrusionStart) / endEntry.extrusion, 0, 1);
      const curArc = endEntry.arcStart + fCur * endEntry.length;
      const minArc = Math.min(curArc, Math.max(curArc - this.contourMaxLagWindow, this.shapeMatchedArc));
      let bestSq = Infinity;
      let j = endIndex;
      while (true) {
        const segStart = ref.arcStart[j];
        const segLen = ref.arcEnd[j] - segStart;
        const tMin = segLen > 0 && minArc > segStart ? (minArc - segStart) / segLen : 0;
        const ax = ref.startX[j], ay = ref.startY[j], az = ref.startZ[j];
        const bx = ref.deltaX[j], by = ref.deltaY[j], bz = ref.deltaZ[j];
        const inv = ref.inverseLengthSq[j];
        let t = ((sx - ax) * bx + (sy - ay) * by + (sz - az) * bz) * inv;
        t = t < tMin ? tMin : (t > 1 ? 1 : t);
        const dx = sx - (ax + t * bx), dy = sy - (ay + t * by), dz = sz - (az + t * bz);
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < bestSq) bestSq = d2;
        if (j === 0 || !entries[j].contiguous || segStart <= minArc) break;
        j -= 1;
      }
      return bestSq;
    };
    const arrivedAtNext = (prev, next, dNextSq, dPrevSq) => {
      if (dNextSq >= dPrevSq) return false;
      const dx = next.start[0] - prev.end[0];
      const dy = next.start[1] - prev.end[1];
      const dz = next.start[2] - prev.end[2];
      const gapSq = dx * dx + dy * dy + dz * dz;
      // Require actual proximity to next.start (both within contourSearchWindow
      // and well inside the new side of the travel jump) so a lagging or
      // displaced nozzle never snaps the cursor forward across a travel.
      const maxArriveSq = Math.min(this.contourSearchWindow ** 2, 0.1225 * gapSq);
      return dNextSq <= maxArriveSq;
    };

    let upcoming = this.extrusionCursor + 0.5 * length;
    let index = this.entryIndex;
    while (index + 1 < entries.length && entries[index + 1].extrusionStart <= upcoming) {
      const prev = entries[index];
      const next = entries[index + 1];
      if (isRealTravel(prev, next) && Math.abs(this.extrusionCursor - next.extrusionStart) <= this.travelSyncExtrusion) {
        const dNextSq = (sx - next.start[0]) ** 2 + (sy - next.start[1]) ** 2 + (sz - next.start[2]) ** 2;
        const dPrevSq = distanceToRunSq(index);
        if (dPrevSq < dNextSq) break;
        index += 1;
        if (arrivedAtNext(prev, next, dNextSq, dPrevSq)) {
          this.extrusionCursor = next.extrusionStart;
          upcoming = this.extrusionCursor + 0.5 * length;
        }
        continue;
      }
      index += 1;
    }
    const next = entries[index + 1];
    if (next && isRealTravel(entries[index], next) && next.extrusionStart - upcoming <= this.travelSyncExtrusion) {
      const prev = entries[index];
      const dNextSq = (sx - next.start[0]) ** 2 + (sy - next.start[1]) ** 2 + (sz - next.start[2]) ** 2;
      const dPrevSq = distanceToRunSq(index);
      if (arrivedAtNext(prev, next, dNextSq, dPrevSq)) {
        index += 1;
        this.extrusionCursor = next.extrusionStart;
      }
    }
    this.entryIndex = index;
    const entry = entries[index];
    const f = clamp((this.extrusionCursor - entry.extrusionStart) / entry.extrusion, 0, 1);
    this._intendedArc = entry.arcStart + f * entry.length;
    this._intendedX = entry.start[0] + f * entry.delta[0];
    this._intendedY = entry.start[1] + f * entry.delta[1];
    this._intendedZ = entry.start[2] + f * entry.delta[2];
  }

  _scanPointWindow(low, high, seedIndex, px, py, pz) {
    const ref = this.referenceArrays;
    let first = seedIndex;
    while (first > 0 && ref.arcEnd[first - 1] >= low) first -= 1;
    while (first + 1 < ref.count && ref.arcEnd[first] < low) first += 1;
    let last = Math.max(first, seedIndex);
    while (last > first && ref.arcStart[last] > high) last -= 1;
    while (last + 1 < ref.count && ref.arcStart[last + 1] <= high) last += 1;

    for (let i = first; i <= last; i += 1) {
      const segStart = ref.arcStart[i];
      const segEnd = ref.arcEnd[i];
      const segLen = segEnd - segStart;
      let tMin = 0;
      let tMax = 1;
      if (segLen > 0) {
        if (low > segStart) tMin = (low - segStart) / segLen;
        if (i !== this.entryIndex && high < segEnd) tMax = (high - segStart) / segLen;
        if (tMin > tMax) continue;
      }
      const ax = ref.startX[i], ay = ref.startY[i], az = ref.startZ[i];
      const bx = ref.deltaX[i], by = ref.deltaY[i], bz = ref.deltaZ[i];
      const inv = ref.inverseLengthSq[i];

      let t = ((px - ax) * bx + (py - ay) * by + (pz - az) * bz) * inv;
      t = t < tMin ? tMin : (t > tMax ? tMax : t);
      const dx = px - (ax + t * bx), dy = py - (ay + t * by), dz = pz - (az + t * bz);
      const d2 = dx * dx + dy * dy + dz * dz;
      if (d2 < this._scanBest) {
        this._scanBest = d2;
        this._scanDx = dx; this._scanDy = dy; this._scanDz = dz;
        this._scanArc = segStart + t * segLen;
        this._scanIndex = i;
      }
    }
  }

  _scanPoint(px, py, pz, matchedArc, matchedIndex) {
    const w = this.contourSearchWindow;
    const minLagArc = Math.max(0, this._intendedArc - this.contourMaxLagWindow);
    const intendedLow = Math.max(minLagArc, this._intendedArc - w);
    const intendedHigh = this._intendedArc + w;
    const anchorArc = clamp(matchedArc, minLagArc, this._intendedArc);
    const lagLow = Math.max(minLagArc, anchorArc - w);
    const lagHigh = anchorArc + w;

    this._scanBest = Infinity;
    this._scanDx = 0; this._scanDy = 0; this._scanDz = 0;
    this._scanArc = anchorArc;
    this._scanIndex = matchedIndex;

    if (lagHigh >= intendedLow) {
      this._scanPointWindow(lagLow, intendedHigh, this.entryIndex, px, py, pz);
    } else {
      this._scanPointWindow(lagLow, lagHigh, matchedIndex, px, py, pz);
      this._scanPointWindow(intendedLow, intendedHigh, this.entryIndex, px, py, pz);
    }

    const nextArc = clamp(this._scanArc, Math.max(matchedArc, minLagArc), this._intendedArc);
    let nextIndex = matchedIndex;
    if (nextArc > matchedArc) {
      nextIndex = clamp(this._scanIndex, 0, this.entryIndex);
    } else if (matchedArc < minLagArc) {
      const ref = this.referenceArrays;
      while (nextIndex < this.entryIndex && ref.arcEnd[nextIndex] < nextArc) {
        nextIndex += 1;
      }
    }
    this._scanNextArc = nextArc;
    this._scanNextIndex = nextIndex;
  }

  _scanReference(x, y, z, sx, sy, sz) {
    this._scanPoint(x, y, z, this.matchedArc, this.matchedIndex);
    this._contourDistance = Math.sqrt(this._scanBest);
    this._contourDx = this._scanDx; this._contourDy = this._scanDy; this._contourDz = this._scanDz;
    this.matchedArc = this._scanNextArc;
    this.matchedIndex = this._scanNextIndex;

    // Track the offset-corrected shape match independently so rigid placement
    // offsets and following lag cannot cancel in raw coordinates and hide the
    // shape match's true arc position.
    this._scanPoint(sx, sy, sz, this.shapeMatchedArc, this.shapeMatchedIndex);
    this._shapeDistance = Math.sqrt(this._scanBest);
    this._shapeDx = this._scanDx; this._shapeDy = this._scanDy; this._shapeDz = this._scanDz;
    this.shapeMatchedArc = this._scanNextArc;
    this.shapeMatchedIndex = this._scanNextIndex;
  }

  _recordNormalizedExtrusion(x, y, z, length, sourceEvent = null) {
    const offset = this._updateOffsetEstimate();
    const sx = x - offset[0], sy = y - offset[1], sz = z - offset[2];
    this._locateIntended(sx, sy, sz, length);
    this.extrusionCursor += length;
    const tx = x - this._intendedX, ty = y - this._intendedY, tz = z - this._intendedZ;
    const [t0, t1, t2] = this.entries[this.entryIndex].tangent;
    this._scanReference(x, y, z, sx, sy, sz);

    const contourDist = this._contourDistance;
    this.shapeHistogram.observe(this._shapeDistance);
    this.trackingHistogram.observe(Math.hypot(tx, ty, tz));
    const along = tx * t0 + ty * t1 + tz * t2;
    const n = this.offsetNormal;
    n[0] += 1 - t0 * t0; n[1] -= t0 * t1; n[2] -= t0 * t2;
    n[3] += 1 - t1 * t1; n[4] -= t1 * t2; n[5] += 1 - t2 * t2;
    this.offsetRight[0] += tx - t0 * along;
    this.offsetRight[1] += ty - t1 * along;
    this.offsetRight[2] += tz - t2 * along;
    this.alongPathSum += along;

    this.contourHistogram.observe(contourDist);
    this.contourHorizontalSumSquares += this._contourDx ** 2 + this._contourDy ** 2;
    this.contourVerticalSumSquares += this._contourDz ** 2;
    this.sampleCount += 1;
    if (contourDist <= this.tolerance) this.withinToleranceCount += 1;
    if (contourDist <= this.fineTolerance) this.withinFineToleranceCount += 1;

    this._accumulateCorners(sx, sy, sz, this._intendedArc);

    if (sourceEvent && typeof sourceEvent === 'object') {
      const penalty = contourDist > this.tolerance
        ? clamp((contourDist - this.tolerance) / (this.penaltyHardThreshold - this.tolerance), 0, 1)
        : 0;
      sourceEvent.penalty = penalty;
      sourceEvent.qualityColor = penalty <= 0 ? '#ffffff' : `rgb(255, ${Math.round(255 * (1 - 0.75 * penalty))}, ${Math.round(255 * (1 - 0.75 * penalty))})`;
    }
    this.metricsDirty = true;
  }

  _updateOffsetEstimate() {
    const out = this.offsetEstimate;
    if (this.sampleCount === 0) { out.fill(0); return out; }
    // A small diagonal regularizer keeps the solve stable and leaves
    // unconstrained directions (such as along the first straight line) at zero.
    const ridge = 1e-6 * this.sampleCount;
    const [n0, b, c, n3, e, n5] = this.offsetNormal;
    const xx = n0 + ridge, yy = n3 + ridge, zz = n5 + ridge;
    const c00 = yy * zz - e * e, c01 = c * e - b * zz, c02 = b * e - c * yy;
    const c11 = xx * zz - c * c, c12 = b * c - xx * e, c22 = xx * yy - b * b;
    const det = xx * c00 + b * c01 + c * c02;
    const [r0, r1, r2] = this.offsetRight;
    out[0] = (c00 * r0 + c01 * r1 + c02 * r2) / det;
    out[1] = (c01 * r0 + c11 * r1 + c12 * r2) / det;
    out[2] = (c02 * r0 + c12 * r1 + c22 * r2) / det;
    return out;
  }

  _accumulateCorners(x, y, z, arcLength) {
    while (this.nextCornerIndex < this.corners.length && this.corners[this.nextCornerIndex].windowStart <= arcLength) {
      this.activeCorners.push({
        corner: this.corners[this.nextCornerIndex++],
        deviation: Infinity, overshoot: 0, settleSamples: [],
        before: false, after: false, hasLastSample: false, lastX: 0, lastY: 0, lastZ: 0,
      });
    }
    const active = this.activeCorners;
    let kept = 0;
    for (let i = 0; i < active.length; i += 1) {
      const st = active[i];
      const corner = st.corner;
      if (arcLength > corner.windowEnd) { this._finalizeCorner(st); continue; }
      if (arcLength - corner.arcLength <= this.cornerWindow) {
        const v = corner.vertex;
        const dev = st.hasLastSample
          ? distancePointToSegment(v[0], v[1], v[2], st.lastX, st.lastY, st.lastZ, x, y, z)
          : Math.hypot(x - v[0], y - v[1], z - v[2]);
        if (dev < st.deviation) st.deviation = dev;
      }
      st.hasLastSample = true; st.lastX = x; st.lastY = y; st.lastZ = z;
      if (arcLength < corner.arcLength) {
        st.before = true;
      } else if (arcLength > corner.arcLength) {
        st.after = true;
        if (arcLength - corner.arcLength <= this.cornerWindow && this._shapeDistance > st.overshoot) {
          st.overshoot = this._shapeDistance;
        }
        if (arcLength <= corner.settleEnd) {
          st.settleSamples.push(arcLength - corner.arcLength, this._shapeDx, this._shapeDy, this._shapeDz);
        }
      }
      active[kept++] = st;
    }
    active.length = kept;
  }

  _finalizeCorner(active) {
    if (!active.before || !active.after || !Number.isFinite(active.deviation)) return;
    const samples = active.settleSamples;
    const count = samples.length / 4;
    const tail = Math.max(1, Math.floor(count / 4));
    const final = [0, 0, 0];
    for (let k = count - tail; k < count; k += 1) {
      final[0] += samples[4 * k + 1] / tail;
      final[1] += samples[4 * k + 2] / tail;
      final[2] += samples[4 * k + 3] / tail;
    }
    let settle = 0;
    for (let k = count - 1; k >= 0; k -= 1) {
      if (Math.hypot(samples[4 * k + 1] - final[0], samples[4 * k + 2] - final[1], samples[4 * k + 3] - final[2]) > this.tolerance) {
        settle = k + 1 < count ? samples[4 * (k + 1)] : samples[4 * k];
        break;
      }
    }
    const s = this.cornerStats;
    s.count += 1;
    s.deviationSum += active.deviation;
    s.deviationMax = Math.max(s.deviationMax, active.deviation);
    s.overshootSum += active.overshoot;
    s.overshootMax = Math.max(s.overshootMax, active.overshoot);
    s.settleSum += settle;
    s.settleMax = Math.max(s.settleMax, settle);
  }

  _computeMetrics() {
    const n = this.sampleCount;
    const c = this.cornerStats;
    return {
      samples: n,
      progress: this.progress,
      tolerance: this.tolerance,
      withinTolerance: n > 0 ? this.withinToleranceCount / n : NaN,
      fineTolerance: this.fineTolerance,
      withinFineTolerance: n > 0 ? this.withinFineToleranceCount / n : NaN,
      shapeRms: this.shapeHistogram.rms(),
      shapeP95: this.shapeHistogram.quantile(0.95),
      contourRms: this.contourHistogram.rms(),
      contourP95: this.contourHistogram.quantile(0.95),
      contourMax: n > 0 ? this.contourHistogram.max : NaN,
      contourHorizontalRms: n > 0 ? Math.sqrt(this.contourHorizontalSumSquares / n) : NaN,
      contourVerticalRms: n > 0 ? Math.sqrt(this.contourVerticalSumSquares / n) : NaN,
      trackingRms: this.trackingHistogram.rms(),
      trackingP95: this.trackingHistogram.quantile(0.95),
      trackingMax: n > 0 ? this.trackingHistogram.max : NaN,
      meanOffset: n > 0 ? Array.from(this._updateOffsetEstimate()) : [NaN, NaN, NaN],
      meanLag: n > 0 ? -this.alongPathSum / n : NaN,
      cornerCount: c.count,
      cornerDeviationAvg: c.count > 0 ? c.deviationSum / c.count : NaN,
      cornerDeviationMax: c.count > 0 ? c.deviationMax : NaN,
      cornerOvershootAvg: c.count > 0 ? c.overshootSum / c.count : NaN,
      cornerOvershootMax: c.count > 0 ? c.overshootMax : NaN,
      settleDistanceAvg: c.count > 0 ? c.settleSum / c.count : NaN,
      settleDistanceMax: c.count > 0 ? c.settleMax : NaN,
    };
  }

  _composeScore(m, totalMissedSteps) {
    if (!(m.samples > 0)) return { score: NaN, scoreDeductions: [] };
    const values = {
      shapeP95: m.shapeP95,
      shapeRms: m.shapeRms,
      cornerError: m.cornerCount > 0 ? Math.max(m.cornerDeviationAvg, m.cornerOvershootAvg) : 0,
      settleDistance: m.cornerCount > 0 ? m.settleDistanceAvg : 0,
      offset: Math.hypot(...m.meanOffset),
      missedSteps: totalMissedSteps,
    };
    const scoreDeductions = SCORE_TERMS.map((t) => ({ label: t.label, points: t.weight * (1 - Math.exp(-values[t.key] / t.scale)) }));
    return { score: 100 - scoreDeductions.reduce((sum, d) => sum + d.points, 0), scoreDeductions };
  }

  refreshHud(force = false) {
    this.lastHudRefreshMs = now();
    if (this.entries.length === 0) {
      this.metrics = null;
      this.metricsDirty = false;
      if (this.hudElement) {
        this.hudElement.textContent = 'Quality metrics available once a reference path is loaded.';
        this.hudElement.classList.add('sim-hidden');
        this._notifyHudVisibility();
      }
      return;
    }
    if (this.metricsDirty) {
      this.metrics = this._computeMetrics();
      this.metricsDirty = false;
    }
    let motorDiagnostics = { totalMissedSteps: 0, motors: [] };
    if (typeof this.motorDiagnosticsProvider === 'function') {
      try {
        const d = this.motorDiagnosticsProvider();
        motorDiagnostics = { totalMissedSteps: d.totalMissedSteps, motors: d.motors };
      } catch {}
    }
    Object.assign(this.metrics, this._composeScore(this.metrics, motorDiagnostics.totalMissedSteps));
    if (!this.hudElement) return;
    if (!force && !this.enabled) {
      this.hudElement.classList.add('sim-hidden');
      this._notifyHudVisibility();
      return;
    }

    const m = this.metrics;
    const accent = sanitizeHexColor(this.machineTintColor) || this.hudAccentColor || DEFAULT_HUD_ACCENT;
    this.hudElement.style.setProperty('--quality-accent', accent);
    const metric = (label, value) => `<div class="quality-hud__metric"><span>${label}</span><span>${value}</span></div>`;
    const pair = (a, b) => `${formatLengthMm(a)} / ${formatLengthMm(b)} mm`;
    const triple = (a, b, c) => `${formatLengthMm(a)} / ${formatLengthMm(b)} / ${formatLengthMm(c)} mm`;
    const score = Number.isFinite(m.score) ? m.score.toFixed(0) : '--';
    const motorsHtml = Array.isArray(motorDiagnostics.motors) && motorDiagnostics.motors.length > 0
      ? motorDiagnostics.motors.map((motor) => metric(
        escapeHtml(motor.axis),
        motor.closedLoop ? 'closed loop' : `${motor.missedSteps} (${motor.slips} slips, net ${motor.netSlips >= 0 ? '+' : ''}${motor.netSlips})`,
      )).join('')
      : metric('No motors', '--');

    this.hudElement.innerHTML = [
      `<div class="quality-hud__header"><span class="quality-hud__swatch${this.machineTintColor ? '' : ' quality-hud__swatch--empty'}"${this.machineTintColor ? ` style="background-color: ${accent};"` : ''}></span><span class="quality-hud__title">${escapeHtml(this.machineLabel || this.machineId || 'Machine')}</span></div>`,
      `<div class="quality-hud__summary quality-hud__summary--primary"><span class="quality-hud__summary-copy">Quality <strong>${score}</strong></span><button type="button" class="quality-hud__toggle" data-section="quality-details" aria-expanded="${this.qualityDetailsExpanded}" aria-label="${this.qualityDetailsExpanded ? 'Hide quality details' : 'Show quality details'}">${this.qualityDetailsExpanded ? '▲' : '▼'}</button></div>`,
      `<div class="quality-hud__details${this.qualityDetailsExpanded ? '' : ' quality-hud__details--hidden'}">` +
        metric('Score deductions', escapeHtml(m.scoreDeductions.filter((d) => d.points >= 0.5).map((d) => `${d.label} −${d.points.toFixed(0)}`).join(', ') || 'none')) +
        metric('Shape error RMS / 95%', pair(m.shapeRms, m.shapeP95)) +
        metric('Path deviation RMS / 95% / max', triple(m.contourRms, m.contourP95, m.contourMax)) +
        metric(`Path within ${formatLengthMm(m.fineTolerance)} mm`, formatPercent(m.withinFineTolerance)) +
        metric(`Path within ${formatLengthMm(m.tolerance)} mm`, formatPercent(m.withinTolerance)) +
        metric('Path deviation RMS horiz. / vert.', pair(m.contourHorizontalRms, m.contourVerticalRms)) +
        metric('Position error RMS / 95% / max', triple(m.trackingRms, m.trackingP95, m.trackingMax)) +
        metric('Mean offset X / Y / Z', triple(...m.meanOffset)) +
        metric('Mean lag along path', `${formatLengthMm(m.meanLag)} mm`) +
        metric(`Corner deviation avg / max (${m.cornerCount})`, pair(m.cornerDeviationAvg, m.cornerDeviationMax)) +
        metric('Corner overshoot avg / max', pair(m.cornerOvershootAvg, m.cornerOvershootMax)) +
        metric('Corner settling avg / max', pair(m.settleDistanceAvg, m.settleDistanceMax)) +
        metric('Progress', formatPercent(m.progress)) +
      `</div>`,
      `<div class="quality-hud__summary quality-hud__summary--secondary"><span class="quality-hud__summary-copy">Missed Steps <strong>${motorDiagnostics.totalMissedSteps}</strong></span><button type="button" class="quality-hud__toggle" data-section="missed-steps" aria-expanded="${this.missedStepsExpanded}" aria-label="${this.missedStepsExpanded ? 'Hide missed step details' : 'Show missed step details'}">${this.missedStepsExpanded ? '▲' : '▼'}</button></div>`,
      `<div class="quality-hud__details${this.missedStepsExpanded ? '' : ' quality-hud__details--hidden'}">${motorsHtml}</div>`,
    ].join('');
    this.hudElement.classList.remove('sim-hidden');
    this._notifyHudVisibility();
  }

  _handleHudToggle(event, isClick) {
    const button = event?.target?.closest?.('.quality-hud__toggle');
    if (!button) return;
    if (isClick ? (event?.detail ?? 0) > 0 : (Number.isFinite(event.button) && event.button !== 0)) return;
    event.preventDefault?.();
    const section = button.dataset?.section;
    if (section === 'quality-details') {
      this.qualityDetailsExpanded = !this.qualityDetailsExpanded;
      this.detailsExpandedCallback?.(this.qualityDetailsExpanded);
    } else if (section === 'missed-steps') {
      this.missedStepsExpanded = !this.missedStepsExpanded;
    } else {
      return;
    }
    this.refreshHud(true);
  }
}
