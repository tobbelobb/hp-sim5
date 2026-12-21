import { ExtruderComponent } from './hangprinter_extruder.js';
import { captureFlightRecorderSnapshot } from './flightRecorderSnapshot.js';

const MAX_PENDING_STEPS = 32;
const EVENT_BATCH_SIZE = 256;
const EVENT_BATCH_BYTES = 1024 * 1024;
const MAX_PENDING_EVENTS = 65536;
const MAX_PENDING_EVENT_BYTES = 32 * 1024 * 1024;
const RERUN_IDLE_TITLE = 'Click to start recording to the local Rerun flight recorder';

export class FlightRecorder {
  constructor({ world, button, url = 'ws://127.0.0.1:9877', WebSocketClass = globalThis.WebSocket,
    source = 'browser', recordPhysics = true, nonFatal = false }) {
    this.world = world;
    this.button = button;
    this.url = url;
    this.WebSocketClass = WebSocketClass;
    this.source = source;
    this.recordPhysics = recordPhysics;
    this.nonFatal = nonFatal;
    this.socket = null;
    this.pending = 0;
    this.pendingEvents = 0;
    this.pendingEventBytes = 0;
    this.eventBatch = [];
    this.eventBatchBytes = 0;
    this.eventBatches = [];
    this.eventTimer = null;
    this.eventEncoder = new TextEncoder();
    this.ackSequence = 0;
    this.error = null;
    this.generation = null;
    this.step = 0;
    this.time = 0;
    this.sampleStride = 1;
    this.geometryDetail = 'full';
    this.lastSentStep = null;
    this.acknowledged = false;
    button?.addEventListener('click', () => this.socket ? this.disconnect() : this.connect());
  }

  // Short labels fit the narrow button; the title keeps the full status.
  setStatus(label, title, active = Boolean(this.socket)) {
    if (!this.button) return;
    this.button.textContent = label;
    this.button.title = title;
    this.button.setAttribute('aria-pressed', String(active));
  }

  connect() {
    if (this.socket) return;
    const socket = new this.WebSocketClass(this.url);
    this.socket = socket;
    this.generation = null;
    this.session = globalThis.crypto.randomUUID();
    this.pending = 0;
    this.pendingEvents = 0;
    this.pendingEventBytes = 0;
    this.eventBatch = [];
    this.eventBatchBytes = 0;
    this.eventBatches = [];
    this.error = null;
    this.stopping = false;
    this.acknowledged = false;
    this.setStatus('Connecting…', `Connecting to the Rerun flight recorder at ${this.url}`);
    socket.addEventListener('open', () => {
      if (this.socket !== socket) return;
      this.setStatus('● Recording', 'Recording to Rerun. Click to stop.');
      if (!this.recordPhysics) {
        // Register an event source without constructing even a step-zero snapshot.
        socket.send(JSON.stringify({ version: 1, type: 'event_source', source: this.source, session: this.session }));
      }
      this.update(this.world, 0);
    });
    socket.addEventListener('message', (event) => {
      if (this.socket !== socket) return;
      const message = JSON.parse(event.data);
      if (message.type === 'recording_stop') {
        this.stopping = true;
        this.drain().then(() => this.disconnect()).catch(error => this.fail(error));
        return;
      }
      if (message.type === 'recording_config') {
        this.sampleStride = message.sample_stride;
        this.geometryDetail = message.geometry_detail;
      }
      if (message.type === 'ack') {
        this.ackSequence += 1;
        this.acknowledged = true;
        this.pending = Math.max(0, this.pending - 1);
      }
      if (message.type === 'event_ack') {
        const batch = this.eventBatches[0];
        if (!batch || message.count !== batch.count) {
          this.fail(new Error('Invalid flight recorder event acknowledgement'));
          return;
        }
        this.eventBatches.shift();
        this.ackSequence += 1;
        this.pendingEvents -= batch.count;
        this.pendingEventBytes -= batch.bytes;
      }
    });
    socket.addEventListener('close', (event) => {
      if (this.socket !== socket) return;
      // A failed connection closes right after its error; keep that error visible.
      const failed = Boolean(this.error);
      this.error ||= event.reason ? `Flight recorder disconnected: ${event.reason}` : 'Flight recorder disconnected';
      clearTimeout(this.eventTimer);
      this.eventTimer = null;
      this.socket = null;
      this.pending = 0;
      if (failed) {
        this.setStatus('Failed', `Could not reach the Rerun flight recorder at ${this.url}. Is the receiver running?`, false);
      } else {
        this.setStatus('Disconnected', `Rerun flight recorder disconnected. Click to reconnect to ${this.url}`, false);
      }
    });
    socket.addEventListener('error', () => {
      if (this.socket === socket) {
        this.error = 'Flight recorder connection error';
        this.setStatus('Failed', `Could not reach the Rerun flight recorder at ${this.url}. Is the receiver running?`);
      }
    });
  }

  disconnect() {
    if (!this.error) this.flushEvents();
    clearTimeout(this.eventTimer);
    this.eventTimer = null;
    this.socket?.close();
    this.socket = null;
    this.pending = 0;
    this.error = null;
    this.setStatus('Off', RERUN_IDLE_TITLE, false);
  }

  fail(error) {
    this.error ||= error?.message ?? String(error);
    clearTimeout(this.eventTimer);
    this.eventTimer = null;
    this.socket?.close();
    this.socket = null;
    this.setStatus('Failed', `Rerun recording failed: ${this.error}`, false);
  }

  async ensureConnected(url, timeoutMs = 5000) {
    if (this.socket && this.url !== url) throw new Error(`Already recording to ${this.url}`);
    this.url = url;
    this.connect();
    const socket = this.socket;
    if (socket.readyState === 1 && this.acknowledged) return;
    try {
      await new Promise((resolve, reject) => {
        const timer = setTimeout(() => finish(new Error('Rerun connection timed out')), timeoutMs);
        const acknowledged = event => {
          if (JSON.parse(event.data).type === 'ack') finish();
        };
        const failed = () => finish(new Error('Rerun connection failed'));
        function finish(error) {
          clearTimeout(timer);
          socket.removeEventListener('message', acknowledged);
          socket.removeEventListener('error', failed);
          socket.removeEventListener('close', failed);
          if (error) reject(error); else resolve();
        }
        socket.addEventListener('message', acknowledged);
        socket.addEventListener('error', failed);
        socket.addEventListener('close', failed);
      });
    } catch (error) {
      if (this.socket === socket) this.disconnect();
      throw error;
    }
  }

  // Backpressure applies to sampled physics, never to G-code dispatch.
  readyForStep() {
    if (this.error) return this.nonFatal;
    return !this.socket || (this.socket.readyState === 1 && this.pending < MAX_PENDING_STEPS);
  }

  async drain(timeoutMs = 10000, { all = true, wallTimeoutMs = 120000 } = {}) {
    this.flushEvents();
    const socket = this.socket;
    let sequence = this.ackSequence;
    let deadline = performance.now() + timeoutMs;
    const wallDeadline = performance.now() + wallTimeoutMs;
    while (true) {
      if (this.error || !socket || this.socket !== socket || socket.readyState !== 1) {
        throw new Error(this.error || 'Flight recorder disconnected');
      }
      if (all ? !this.pending && !this.pendingEvents : this.readyForStep()) return;
      if (sequence !== this.ackSequence) {
        sequence = this.ackSequence;
        deadline = performance.now() + timeoutMs;
      }
      if (performance.now() > deadline || performance.now() > wallDeadline) throw new Error('Flight recorder did not acknowledge samples');
      await new Promise(resolve => setTimeout(resolve, 5));
    }
  }

  recordEvent(kind, payload) {
    if (this.stopping) return;
    if (this.error) {
      if (this.nonFatal) return;
      throw new Error(this.error);
    }
    if (!this.socket || this.socket.readyState !== 1 || !this.extendedReference) return;
    try {
      const clock = this.world.getResource('researchClock');
      const data = JSON.stringify({ version: 1, type: 'autocal_event', source: this.source,
        wall_time_ms: Date.now(), wall_time_source: `${this.source}.Date.now`,
        monotonic_ms: performance.now(), kind, payload, sim_time_s: clock?.time ?? null,
        sim_time_source: clock ? `${this.source}.researchClock` : 'unavailable',
        session: this.session, generation: this.world.getResource('sceneGeneration') || 0,
        recorder_sim_time_s: this.time });
      const bytes = this.eventEncoder.encode(data).byteLength;
      if (this.pendingEvents >= MAX_PENDING_EVENTS || this.pendingEventBytes + bytes > MAX_PENDING_EVENT_BYTES) {
        const error = new Error('Flight recorder event queue exceeded its limit; capture is incomplete');
        this.fail(error);
        if (!this.nonFatal) throw error;
        return;
      }
      if (this.eventBatchBytes + bytes > EVENT_BATCH_BYTES) this.flushEvents();
      this.eventBatch.push(data);
      this.eventBatchBytes += bytes;
      this.pendingEvents += 1;
      this.pendingEventBytes += bytes;
      if (this.eventBatch.length >= EVENT_BATCH_SIZE || this.eventBatchBytes >= EVENT_BATCH_BYTES) this.flushEvents();
      else if (!this.eventTimer) {
        this.eventTimer = setTimeout(() => {
          try { this.flushEvents(); } catch (error) { if (!this.nonFatal) throw error; }
        }, 20);
        this.eventTimer.unref?.();
      }
    } catch (error) {
      this.fail(error);
      if (!this.nonFatal) throw error;
    }
  }

  flushEvents() {
    clearTimeout(this.eventTimer);
    this.eventTimer = null;
    if (!this.eventBatch.length || this.socket?.readyState !== 1) return;
    try {
      this.socket.send(`{"version":1,"type":"autocal_event_batch","events":[${this.eventBatch.join(',')}]}`);
      this.eventBatches.push({ count: this.eventBatch.length, bytes: this.eventBatchBytes });
      this.eventBatch = [];
      this.eventBatchBytes = 0;
    } catch (error) {
      this.fail(error);
      throw error;
    }
  }

  printSamples(world) {
    const tools = new Map();
    const contact = world.getResource('collisionsEnabled') === false ? null : world.getResource('printContact');
    for (const id of world.query([ExtruderComponent])) {
      const ext = world.getComponent(id, ExtruderComponent);
      for (const [machine, tip] of Object.entries(ext.machineTips)) {
        const tool = contact?.tools.get(machine);
        tools.set(machine, {
          machine: machine.replace(/[^a-zA-Z0-9_.-]/g, '_'),
          tip: [tip.x, tip.y, tip.z], deposits: [],
          forces: tool && [tool.bedN, tool.materialN],
        });
      }
      const events = ext.extrusions;
      const start = this.depositCounts.get(events) ?? (this.step === 0 ? events.length : 0);
      for (let i = start; i < events.length; i++) {
        const event = events[i];
        if (event.landedPos) tools.get(event.machineId)?.deposits.push(event.landedPos);
      }
      this.depositCounts.set(events, events.length);
    }
    return [...tools.values()];
  }

  update(world, dt) {
    if (this.stopping || this.error) return;
    if (!this.socket || this.socket.readyState !== 1) return;
    const generation = world.getResource('sceneGeneration') || 0;
    if (generation !== this.generation) {
      this.generation = generation;
      this.depositCounts = new WeakMap();
      this.step = 0;
      this.time = 0;
      this.lastSentStep = null;
      this.recordEvent('scene_context', this.contextProvider?.() || {});
    }
    if (dt > 0) {
      this.step += 1;
      this.time += dt;
    }
    if (!this.recordPhysics || (this.lastSentStep !== null && this.step - this.lastSentStep < this.sampleStride)) return;
    this.lastSentStep = this.step;
    // Preserve event/sample order, including scene context before step zero.
    try {
      this.flushEvents();
      this.socket.send(JSON.stringify({
        source: this.source,
        sample_stride: this.sampleStride, geometry_detail: this.geometryDetail,
        research_clock: world.getResource('researchClock') || null,
        wall_time_ms: Date.now(), speed_scale: world.getResource('timeScale') || 1,
        version: 1, session: this.session, generation, step: this.step, time: this.time, dt,
        tools: this.printSamples(world),
        ...captureFlightRecorderSnapshot(world, { geometryDetail: this.geometryDetail }),
      }));
      this.pending += 1;
    } catch (error) {
      this.fail(error);
      if (!this.nonFatal) throw error;
    }
  }
}
