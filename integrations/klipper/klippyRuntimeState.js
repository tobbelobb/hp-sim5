import { EventEmitter } from 'node:events';

export const REQUIRED_RUNTIME_OBJECTS = ['webhooks', 'toolhead', 'gcode_move', 'motion_report'];
export const OPTIONAL_RUNTIME_OBJECTS = ['print_stats', 'virtual_sdcard'];

const DEBUG_STATUS_OBJECT_NAMES = [...REQUIRED_RUNTIME_OBJECTS, ...OPTIONAL_RUNTIME_OBJECTS];

const isPlainObject = (v) => v !== null && typeof v === 'object' && !Array.isArray(v);

function cloneValue(value) {
  if (Array.isArray(value)) return value.map(cloneValue);
  if (isPlainObject(value)) return Object.fromEntries(Object.entries(value).map(([k, v]) => [k, cloneValue(v)]));
  return value;
}

function deepMerge(base, patch) {
  if (!isPlainObject(base) || !isPlainObject(patch)) return cloneValue(patch);
  const next = { ...base };
  for (const [k, v] of Object.entries(patch)) next[k] = deepMerge(base[k], v);
  return next;
}

const normalizeStringList = (value) => Array.from(new Set(
  (Array.isArray(value) ? value : [])
    .filter((entry) => typeof entry === 'string' && entry.trim().length > 0)
    .map((entry) => entry.trim()),
)).sort();

const sameStrings = (a, b) => a.length === b.length && a.every((v, i) => v === b[i]);

export function buildRuntimeObjectSubscription(availableObjects = []) {
  const available = new Set(Array.isArray(availableObjects) ? availableObjects : []);
  const objects = {};
  for (const name of REQUIRED_RUNTIME_OBJECTS) {
    if (available.size === 0 || available.has(name)) objects[name] = null;
  }
  for (const name of OPTIONAL_RUNTIME_OBJECTS) {
    if (available.has(name)) objects[name] = null;
  }
  return objects;
}

export class KlippyRuntimeState extends EventEmitter {
  constructor({
    client,
    clientInfo = null,
    objectSubscriptionId = 'sub:objects:runtime',
    gcodeOutputSubscriptionId = 'sub:gcode:output',
    debugLog = null,
  } = {}) {
    super();
    if (!client) throw new Error('KlippyRuntimeState requires a KlippyApiClient instance.');
    Object.assign(this, {
      client,
      clientInfo,
      objectSubscriptionId,
      gcodeOutputSubscriptionId,
      debugLog: typeof debugLog === 'function' ? debugLog : null,
      connected: false,
      primed: false,
      info: null,
      availableObjects: [],
      subscribedObjects: [],
      objectSubscriptionKey: '',
      gcodeOutputSubscribed: false,
      eventtime: null,
      status: {},
      objectEventtimes: new Map(),
      motionSources: { steppers: [], trapq: [] },
      primePromise: null,
      statusRefreshPromise: null,
    });

    this.client.on('connected', () => { this.connected = true; this._emitChangeEvents(); });
    this.client.on('disconnected', () => { this.connected = false; this.primed = false; this._emitChangeEvents(); });
  }

  getPrinterState() {
    return this.status.webhooks?.state || this.info?.state || null;
  }

  getPrinterStateMessage() {
    return this.status.webhooks?.state_message || this.info?.state_message || null;
  }

  getSnapshot() {
    return {
      connected: this.connected,
      primed: this.primed,
      info: cloneValue(this.info),
      availableObjects: [...this.availableObjects],
      subscribedObjects: [...this.subscribedObjects],
      status: cloneValue(this.status),
      eventtime: this.eventtime,
      motionSources: {
        steppers: [...this.motionSources.steppers],
        trapq: [...this.motionSources.trapq],
      },
      printerState: this.getPrinterState(),
      printerStateMessage: this.getPrinterStateMessage(),
    };
  }

  async _singleFlight(key, fn) {
    if (this[key]) return this[key];
    const promise = fn();
    this[key] = promise;
    try {
      return await promise;
    } finally {
      if (this[key] === promise) this[key] = null;
    }
  }

  prime() {
    return this._singleFlight('primePromise', async () => {
      await this.client.waitForConnection();
      const info = await this.client.request('info', this.clientInfo ? { client_info: this.clientInfo } : {});
      this._debug('api-response', { method: 'info', channel: 'prime', result: info });
      this._applyInfo(info);
      const objectsList = await this.client.request('objects/list', {});
      this._debug('api-response', { method: 'objects/list', channel: 'prime', result: objectsList });
      const availableObjects = normalizeStringList(objectsList?.objects);
      if (!sameStrings(this.availableObjects, availableObjects)) {
        this.availableObjects = availableObjects;
        this._emitChangeEvents();
      }
      await this._ensureSubscriptions(availableObjects);
      this.primed = true;
      this._emitChangeEvents();
      return { info, objectsList: { objects: [...availableObjects] }, snapshot: this.getSnapshot() };
    });
  }

  async refreshInfo({ includeClientInfo = false } = {}) {
    const info = await this.client.request('info', includeClientInfo && this.clientInfo ? { client_info: this.clientInfo } : {});
    this._debug('api-response', { method: 'info', channel: 'refresh', result: info });
    this._applyInfo(info);
    return info;
  }

  refreshSubscribedStatus() {
    return this._singleFlight('statusRefreshPromise', async () => {
      const objects = buildRuntimeObjectSubscription(this.availableObjects);
      if (Object.keys(objects).length === 0) return null;
      const result = await this.client.request('objects/query', { objects });
      this._handleStatusPayload(result, { method: 'objects/query', channel: 'refresh' });
      return result;
    });
  }

  async waitForReady(timeoutMs = 15_000) {
    const deadline = Date.now() + Math.max(1, timeoutMs);
    while (Date.now() < deadline) {
      await this.prime();
      const state = this.getPrinterState();
      if (state === 'ready') return this.getSnapshot();
      if (state === 'shutdown' || state === 'error') {
        throw new Error(this.getPrinterStateMessage() || `Klippy is in ${state} state.`);
      }
      await new Promise((resolve) => setTimeout(resolve, 200));
      await this.refreshInfo();
    }
    throw new Error(`Klippy did not become ready within ${timeoutMs}ms (${this.getPrinterStateMessage() || this.getPrinterState() || 'unknown state'}).`);
  }

  _applyInfo(info) {
    this.info = cloneValue(info || {});
    this._emitChangeEvents();
  }

  async _ensureSubscriptions(availableObjects) {
    const objects = buildRuntimeObjectSubscription(availableObjects);
    const sorted = Object.keys(objects).sort();
    const key = JSON.stringify(sorted);
    if (key !== this.objectSubscriptionKey) {
      await this.client.subscribe(
        'objects/subscribe',
        { objects },
        (params) => this._handleStatusPayload(params, { method: 'objects/subscribe', channel: 'async' }),
        {
          id: this.objectSubscriptionId,
          onResponse: (res) => this._handleStatusPayload(res, { method: 'objects/subscribe', channel: 'initial' }),
        },
      );
      this.objectSubscriptionKey = key;
      this.subscribedObjects = sorted;
      this._emitChangeEvents();
    }
    if (!this.gcodeOutputSubscribed) {
      await this.client.subscribe(
        'gcode/subscribe_output',
        {},
        (params) => this._handleGcodeOutput(params, { method: 'gcode/subscribe_output', channel: 'async' }),
        { id: this.gcodeOutputSubscriptionId },
      );
      this.gcodeOutputSubscribed = true;
    }
  }

  _handleStatusPayload(payload = {}, meta = {}) {
    this._debugStatusPayload(payload, meta);
    const eventtime = Number.isFinite(payload?.eventtime) ? payload.eventtime : null;
    if (isPlainObject(payload?.status)) {
      for (const [name, value] of Object.entries(payload.status)) {
        const last = this.objectEventtimes.get(name);
        if (eventtime !== null && Number.isFinite(last) && eventtime < last) continue;
        this.status[name] = deepMerge(this.status[name], value);
        if (eventtime !== null) this.objectEventtimes.set(name, eventtime);
      }
    }
    if (eventtime !== null && (!Number.isFinite(this.eventtime) || eventtime > this.eventtime)) {
      this.eventtime = eventtime;
    }
    const motionReport = this.status.motion_report || {};
    const steppers = normalizeStringList(motionReport.steppers);
    const trapq = normalizeStringList(motionReport.trapq);
    if (!sameStrings(this.motionSources.steppers, steppers) || !sameStrings(this.motionSources.trapq, trapq)) {
      this.motionSources = { steppers, trapq };
    }
    this._emitChangeEvents();
  }

  _handleGcodeOutput(params = {}, meta = {}) {
    this._debug('api-response', {
      method: meta.method || 'gcode/subscribe_output',
      channel: meta.channel || 'async',
      params: cloneValue(params || {}),
    });
    if (typeof params.response === 'string' && params.response.length > 0) {
      this.emit('gcode-output', { response: params.response, snapshot: this.getSnapshot() });
    }
  }

  _debugStatusPayload(payload = {}, meta = {}) {
    if (!this.debugLog) return;
    const method = meta.method || 'objects/subscribe';
    const channel = meta.channel || 'unknown';
    const safePayload = cloneValue(payload || {});
    this._debug('api-response', { method, channel, payload: safePayload });
    if (!isPlainObject(safePayload?.status)) return;
    const eventtime = Number.isFinite(safePayload?.eventtime) ? safePayload.eventtime : null;
    for (const object of DEBUG_STATUS_OBJECT_NAMES) {
      if (object in safePayload.status) {
        this._debug('api-status-object', { method, channel, object, eventtime, value: safePayload.status[object] });
      }
    }
  }

  _debug(event, payload = {}) {
    this.debugLog?.(event, payload);
  }

  _emitChangeEvents() {
    const snapshot = this.getSnapshot();
    const next = {
      connected: snapshot.connected,
      printerState: snapshot.printerState,
      printerStateMessage: snapshot.printerStateMessage,
      availableObjects: snapshot.availableObjects,
      motionSteppers: snapshot.motionSources.steppers,
      motionTrapq: snapshot.motionSources.trapq,
    };
    const prev = this._lastComparableState || next;
    this._lastComparableState = next;
    this.emit('update', snapshot);

    if (prev.connected !== next.connected) {
      this.emit('connection-changed', { connected: next.connected, snapshot });
    }
    if (prev.printerState !== next.printerState || prev.printerStateMessage !== next.printerStateMessage) {
      this.emit('printer-state-changed', {
        previousState: prev.printerState,
        previousStateMessage: prev.printerStateMessage,
        state: next.printerState,
        stateMessage: next.printerStateMessage,
        snapshot,
      });
      if (next.printerState === 'ready' && next.motionSteppers.length === 0 && next.availableObjects.includes('motion_report')) {
        this.refreshSubscribedStatus().catch((error) => this.emit('status-refresh-error', error));
      }
    }
    if (!sameStrings(prev.availableObjects, next.availableObjects)) {
      this.emit('available-objects-changed', { availableObjects: [...next.availableObjects], snapshot });
    }
    if (!sameStrings(prev.motionSteppers, next.motionSteppers) || !sameStrings(prev.motionTrapq, next.motionTrapq)) {
      this.emit('motion-sources-changed', {
        steppers: [...next.motionSteppers],
        trapq: [...next.motionTrapq],
        snapshot,
      });
    }
  }
}
