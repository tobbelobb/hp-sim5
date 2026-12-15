import net from 'node:net';
import { EventEmitter } from 'node:events';

const FRAME_DELIMITER = 0x03;

const requestError = (message, extras = {}) => Object.assign(new Error(message), extras);
const isSocketClosedError = (err) => err?.code === 'EPIPE' || err?.code === 'ERR_STREAM_DESTROYED';

export class KlippyApiClient extends EventEmitter {
  constructor({
    socketPath,
    connectTimeoutMs = 2_000,
    reconnectDelayMs = 200,
    maxReconnectDelayMs = 2_000,
    requestTimeoutMs = 15_000,
  } = {}) {
    super();
    if (!socketPath) throw new Error('KlippyApiClient requires a socketPath.');
    Object.assign(this, {
      socketPath,
      connectTimeoutMs,
      reconnectDelayMs,
      maxReconnectDelayMs,
      requestTimeoutMs,
      socket: null,
      socketBuffer: Buffer.alloc(0),
      pendingRequests: new Map(),
      subscriptions: new Map(),
      nextRequestId: 1,
      connecting: false,
      connected: false,
      closed: false,
      reconnectTimer: null,
      reconnectAttempt: 0,
      connectionGeneration: 0,
    });
  }

  start() {
    if (this.closed) throw new Error('KlippyApiClient is closed.');
    this._ensureConnected();
    return this.waitForConnection();
  }

  async waitForConnection(timeoutMs = 0) {
    if (this.closed) throw new Error('KlippyApiClient is closed.');
    if (this.connected && this.socket && !this.socket.destroyed) return;
    this._ensureConnected();
    await new Promise((resolve, reject) => {
      let timer = null;
      const cleanup = () => {
        this.off('connected', onConnected);
        this.off('closed', onClosed);
        if (timer) clearTimeout(timer);
      };
      const onConnected = () => { cleanup(); resolve(); };
      const onClosed = () => { cleanup(); reject(new Error('KlippyApiClient is closed.')); };
      this.on('connected', onConnected);
      this.on('closed', onClosed);
      if (timeoutMs > 0) {
        timer = setTimeout(() => {
          cleanup();
          reject(requestError(`Timed out waiting for Klippy API socket at ${this.socketPath}.`, { code: 'ETIMEDOUT' }));
        }, timeoutMs);
      }
      if (this.connected && this.socket && !this.socket.destroyed) onConnected();
    });
  }

  async request(method, params = {}, options = {}) {
    if (!method) throw new Error('KlippyApiClient.request() requires a method.');
    const id = options.id ?? `req:${this.nextRequestId++}`;
    const timeoutMs = Number.isFinite(options.timeoutMs)
      ? Math.max(1, options.timeoutMs)
      : this.requestTimeoutMs;

    while (!this.closed) {
      await this.waitForConnection(timeoutMs);
      try {
        return await this._sendRequest({ id, method, params, timeoutMs });
      } catch (error) {
        // A socket can close after Klippy accepted a script. Motion callers
        // opt out of retry because executing that script twice would move twice.
        if (options.retryOnDisconnect !== false && isSocketClosedError(error)) {
          continue;
        }
        throw error;
      }
    }
    throw new Error('KlippyApiClient is closed.');
  }

  async subscribe(method, params = {}, asyncHandler = null, options = {}) {
    if (!method) throw new Error('KlippyApiClient.subscribe() requires a method.');
    const id = options.id ?? `sub:${this.nextRequestId++}`;
    const subscription = {
      id,
      method,
      params: { ...params },
      asyncHandler: typeof asyncHandler === 'function' ? asyncHandler : null,
      onResponse: typeof options.onResponse === 'function' ? options.onResponse : null,
    };
    this.subscriptions.set(id, subscription);
    return this._sendSubscription(subscription);
  }

  unsubscribe(id) {
    return this.subscriptions.delete(id);
  }

  close() {
    if (this.closed) return;
    this.closed = true;
    clearTimeout(this.reconnectTimer);
    this.reconnectTimer = null;
    const socket = this.socket;
    this.socket = null;
    this.connected = false;
    this.connecting = false;
    if (socket && !socket.destroyed) socket.destroy();
    this._rejectPendingRequests(new Error('KlippyApiClient closed.'));
    this.emit('closed');
    this.removeAllListeners();
  }

  async _sendSubscription(sub) {
    const result = await this.request(sub.method, {
      ...sub.params,
      response_template: { ...(sub.params.response_template || {}), q: sub.id },
    }, { id: sub.id });
    sub.onResponse?.(result);
    return result;
  }

  async _sendRequest({ id, method, params, timeoutMs }) {
    if (this.pendingRequests.has(id)) throw new Error(`Klippy request id "${id}" is already in flight.`);
    const socket = this.socket;
    if (!socket || socket.destroyed || !this.connected) {
      throw requestError('Klippy API socket is not connected.', { code: 'ERR_STREAM_DESTROYED' });
    }
    const payload = JSON.stringify({ id, method, params });
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this.pendingRequests.delete(id);
        reject(requestError(`Klippy request "${method}" timed out after ${timeoutMs}ms.`, { code: 'ETIMEDOUT' }));
      }, timeoutMs);
      this.pendingRequests.set(id, {
        method,
        resolve: (value) => { clearTimeout(timer); resolve(value); },
        reject: (error) => { clearTimeout(timer); reject(error); },
      });
      socket.write(`${payload}${String.fromCharCode(FRAME_DELIMITER)}`, (error) => {
        if (!error || !this.pendingRequests.delete(id)) return;
        clearTimeout(timer);
        reject(error);
      });
    });
  }

  _ensureConnected() {
    if (!this.closed && !this.connected && !this.connecting && !this.reconnectTimer) {
      this._connectSocket();
    }
  }

  _connectSocket() {
    if (this.closed || this.connected || this.connecting) return;
    this.connecting = true;
    this.socketBuffer = Buffer.alloc(0);

    const socket = net.createConnection(this.socketPath);
    let didConnect = false;
    let connectTimer = setTimeout(() => {
      socket.destroy(requestError(`Timed out connecting to Klippy API socket at ${this.socketPath}.`, { code: 'ETIMEDOUT' }));
    }, this.connectTimeoutMs);
    const clearConnectTimer = () => {
      if (connectTimer) { clearTimeout(connectTimer); connectTimer = null; }
    };

    socket.on('connect', () => {
      clearConnectTimer();
      didConnect = true;
      this.socket = socket;
      this.connecting = false;
      this.connected = true;
      this.reconnectAttempt = 0;
      const generation = ++this.connectionGeneration;
      this.emit('connected');
      this._resubscribeAll(generation).catch((error) => this.emit('error', error));
    });
    socket.on('data', (chunk) => this._handleSocketData(chunk));
    socket.on('error', (error) => {
      clearConnectTimer();
      this.emit('socket-error', error);
    });
    socket.on('close', () => {
      clearConnectTimer();
      const wasConnected = didConnect && this.connected && this.socket === socket;
      if (this.socket === socket) this.socket = null;
      this.connected = false;
      this.connecting = false;
      this.socketBuffer = Buffer.alloc(0);
      this._rejectPendingRequests(new Error('Klippy API socket disconnected.'));
      if (wasConnected) this.emit('disconnected');
      if (!this.closed) this._scheduleReconnect();
    });
  }

  _scheduleReconnect() {
    if (this.closed || this.connected || this.connecting || this.reconnectTimer) return;
    const delay = Math.min(this.maxReconnectDelayMs, this.reconnectDelayMs * (2 ** this.reconnectAttempt++));
    this.reconnectTimer = setTimeout(() => {
      this.reconnectTimer = null;
      this._connectSocket();
    }, delay);
  }

  _handleSocketData(chunk) {
    this.socketBuffer = Buffer.concat([this.socketBuffer, chunk]);
    for (let idx = this.socketBuffer.indexOf(FRAME_DELIMITER); idx !== -1; idx = this.socketBuffer.indexOf(FRAME_DELIMITER)) {
      const frame = this.socketBuffer.subarray(0, idx);
      this.socketBuffer = this.socketBuffer.subarray(idx + 1);
      if (frame.length === 0) continue;
      let message;
      try {
        message = JSON.parse(frame.toString());
      } catch (error) {
        this.emit('error', requestError('Failed to parse Klippy API response.', { cause: error, rawMessage: frame.toString() }));
        continue;
      }
      this._routeMessage(message);
    }
  }

  _routeMessage(message) {
    const asyncId = message?.q;
    if (asyncId != null && this.subscriptions.has(asyncId)) {
      this.subscriptions.get(asyncId)?.asyncHandler?.(message.params || {}, message);
      this.emit('async-message', message);
      return;
    }
    const requestId = message?.id;
    const pending = requestId != null ? this.pendingRequests.get(requestId) : null;
    if (pending) {
      this.pendingRequests.delete(requestId);
      if (message.error) {
        pending.reject(requestError(
          message.error.message || `Klippy request "${pending.method}" failed.`,
          { code: message.error.error, data: message.error },
        ));
      } else {
        pending.resolve(message.result || {});
      }
      return;
    }
    this.emit('message', message);
  }

  async _resubscribeAll(generation) {
    for (const sub of this.subscriptions.values()) {
      if (this.closed || !this.connected || this.connectionGeneration !== generation) return;
      try {
        await this._sendSubscription(sub);
      } catch (error) {
        this.emit('subscription-error', { subscriptionId: sub.id, method: sub.method, error });
      }
    }
  }

  _rejectPendingRequests(error) {
    for (const pending of this.pendingRequests.values()) pending.reject(error);
    this.pendingRequests.clear();
  }
}
