import {
    STEP_ANGLE_RAD,
    EXTRUDER_MM_PER_STEP_RRF,
    DEFAULT_AXIS_ORDER,
    MOTOR_AXIS_MAP,
    computeTicksPerBucket,
    parseRrfDriveSpecifier,
    rrfMotorId,
} from './rrfFirmwareModel.js';
import { parseCanMotionRow, parseRrfDirectionRow } from './rrfCanCsv.js';
import { detectFileFormat, FileFormat, isRrfFormat } from '../shared/fileFormatUtils.js';
import { isWorkerScope, serveFirmwarePlayer, workerSink } from '../shared/firmwarePlayerWorker.js';
import { StepBucketPlayer } from '../shared/stepBucketPlayer.js';
import { createMotionProfile, distributeEvenly, distributeWithProfile } from '../shared/motionUtils.js';

const UINT32_MULTIPLIER = 0x1_0000_0000;

function readUint64LEAsNumber(view, offset) {
    const value = view.getUint32(offset + 4, true) * UINT32_MULTIPLIER + view.getUint32(offset, true);
    if (!Number.isSafeInteger(value)) throw new Error('CAN timestamp exceeds supported precision');
    return value;
}

function toEntries(input) {
    if (input instanceof Map) return Array.from(input.entries());
    return Array.isArray(input) ? input : Object.entries(input || {});
}

async function readStreamText(stream) {
    const reader = stream.pipeThrough(new TextDecoderStream()).getReader();
    const chunks = [];
    while (true) {
        const { value, done } = await reader.read();
        if (done) return chunks.join('');
        chunks.push(value);
    }
}

function* linesOf(text) {
    let start = 0;
    while (start < text.length) {
        const newline = text.indexOf('\n', start);
        const end = newline < 0 ? text.length : newline;
        yield text.slice(start, end);
        start = end + 1;
    }
}

async function readStreamArrayBuffer(stream) {
    if (!stream?.getReader) return new ArrayBuffer(0);
    const reader = stream.getReader();
    const chunks = [];
    let total = 0;
    try {
        while (true) {
            const { value, done } = await reader.read();
            if (done) break;
            const chunk = value instanceof Uint8Array ? value : (value instanceof ArrayBuffer ? new Uint8Array(value) : null);
            if (!chunk) continue;
            chunks.push(chunk);
            total += chunk.byteLength;
        }
    } finally {
        reader.releaseLock?.();
    }
    if (chunks.length === 0) return new ArrayBuffer(0);
    if (chunks.length === 1 && chunks[0].byteOffset === 0 && chunks[0].byteLength === chunks[0].buffer.byteLength) {
        return chunks[0].buffer;
    }
    const merged = new Uint8Array(total);
    let offset = 0;
    for (const c of chunks) {
        merged.set(c, offset);
        offset += c.byteLength;
    }
    return merged.buffer;
}

export class RrfCanPlayer extends StepBucketPlayer {
    constructor({ sink } = {}) {
        super({ sink, stepAngleRad: STEP_ANGLE_RAD });
        this.ticksPerBucket = computeTicksPerBucket(this.pacer.dt);
        this.axisByMotorId = new Map();
        this.driverToAxis = new Map(MOTOR_AXIS_MAP);
        this.declaredDirections = new Map();
        this.directionTimeline = new Map();
        this.requireFirmwareDirections = false;
        this.baselineEmitted = false;
        this._resetState();
    }

    setDriverDirections(driverDirections) {
        this.declaredDirections = new Map();
        for (const [driver, forwards] of toEntries(driverDirections)) {
            const d = parseRrfDriveSpecifier(driver);
            if (d) this.declaredDirections.set(rrfMotorId(d.canAddress, d.driver), forwards !== false);
        }
    }

    setDriverToAxis(driverToAxis) {
        const next = new Map();
        for (const [driver, axis] of toEntries(driverToAxis)) {
            const d = parseRrfDriveSpecifier(driver);
            const axisName = typeof axis === 'string' ? axis.toUpperCase() : '';
            if (d && axisName) next.set(rrfMotorId(d.canAddress, d.driver), axisName);
        }
        this.driverToAxis = next.size > 0 ? next : new Map(MOTOR_AXIS_MAP);
        this._resetState();
    }

    setDt(dt) {
        this.pacer.setDt(dt);
        this.ticksPerBucket = computeTicksPerBucket(this.pacer.dt);
    }

    _resetState() {
        this._resetBaseState();
        this.dwellRemainder = 0;
        this.bucketControls = new Map();
        this.tickShift = 0;
        this.anchorPending = false;
        this.activeAxes = new Set();
        this.axisByMotorId.clear();
        this.baselineEmitted = false;
    }

    _recordDirection({ motorId, driver, forwards, when }) {
        let timeline = this.directionTimeline.get(motorId);
        if (!timeline) this.directionTimeline.set(motorId, (timeline = []));
        if (timeline.length > 0 && timeline[timeline.length - 1].when > when) {
            throw new Error(`RRF driver ${driver} changed direction at tick ${when}, before its previous change at tick ${timeline[timeline.length - 1].when}`);
        }
        timeline.push({ when, forwards });
    }

    _directionAt(motorId, when) {
        const timeline = this.directionTimeline.get(motorId);
        let idx = timeline ? timeline.length - 1 : -1;
        while (idx >= 0 && timeline[idx].when > when) idx -= 1;
        if (idx >= 0) return timeline[idx].forwards;
        if (this.requireFirmwareDirections) {
            throw new Error(`The firmware reported no direction for RRF driver ${typeof motorId === 'number' ? `${motorId}.0` : motorId} before tick ${when}`);
        }
        return true;
    }

    async _playCsvUnit(readLines, declared) {
        this.directionTimeline = new Map();
        for (const [motorId, forwards] of declared) {
            this.directionTimeline.set(motorId, [{ when: -Infinity, forwards }]);
        }
        // Remote drivers apply M569 S at move execution time. A direction row
        // later in the capture can affect a move that was queued earlier.
        for (const line of readLines()) {
            const direction = parseRrfDirectionRow(typeof line === 'string' ? line.trim() : '');
            if (direction) this._recordDirection(direction);
        }
        await this._consumeCsvLines(readLines());
    }

    _ensureAxisState(axis) {
        if (!axis) return null;
        let state = this.axisStates.get(axis);
        if (!state) this.axisStates.set(axis, (state = { lastTick: 0, active: false, hasSteps: false }));
        return state;
    }

    _assignAxisName(motorId) {
        if (this.axisByMotorId.has(motorId)) return this.axisByMotorId.get(motorId);
        // Reserve configured axes even when their motors have not appeared yet.
        const configured = new Set(this.driverToAxis.values());
        let axis = this.driverToAxis.get(motorId);
        if (!axis || this.usedAxes.has(axis)) {
            axis = DEFAULT_AXIS_ORDER.find((c) => !this.usedAxes.has(c) && !configured.has(c)) || `M${motorId}`;
        }
        this.axisByMotorId.set(motorId, axis);
        this.usedAxes.add(axis);
        if (axis !== 'E' && !this.spoolAxisOrder.includes(axis)) this.spoolAxisOrder.push(axis);
        this._ensureAxisState(axis);
        return axis;
    }

    _readyBucketThreshold(force = false) {
        if (force) return this.maxBucketSeen + 1;
        if (this.maxBucketSeen < 0 || this.activeAxes.size === 0) return null;
        let minBucket = Infinity;
        let hasBlocking = false;
        for (const axis of this.activeAxes) {
            const state = this.axisStates.get(axis);
            if (!state || (!state.hasSteps && state.lastTick === 0)) continue;
            hasBlocking = true;
            minBucket = Math.min(minBucket, Math.floor(state.lastTick / this.ticksPerBucket));
        }
        return hasBlocking ? minBucket : this.maxBucketSeen + 1;
    }

    _takeBucketPrefixCommands(bucketIdx) {
        const controls = this.bucketControls.get(bucketIdx);
        if (!controls) return [];
        this.bucketControls.delete(bucketIdx);
        // RRF SetODrive3PosMode holds the encoder where torque control left it.
        // T rows omit that reading. Supply the stream coordinate just before
        // this bucket's steps, so the simulator can latch the encoder at playback.
        for (const command of controls) {
            if (command.type === 'SetPositionMode') command.holdReferenceRad = this.axisAngles.get(command.axis) ?? 0;
        }
        return controls;
    }

    async _emitBucket(bucketIdx) {
        await this.pacer.beginStep();
        // An empty first bucket establishes the motor angle baseline. A
        // torque control in that bucket takes precedence over that baseline.
        const needsBaseline = bucketIdx === 0 && !this.baselineEmitted && !this.bucketControls.has(bucketIdx);
        const entry = this._buildBucketCommand(bucketIdx, {
            emitInitialNonZero: true,
            forceEmitMove: Boolean(this.preserveTiming || needsBaseline),
        });
        if (bucketIdx === 0 && entry) this.baselineEmitted = true;
        await this.pacer.endStep(entry);
    }

    _playbackTick(when) {
        if (this.anchorPending) {
            // Start the live reply at the next bucket, preserving its phase within that bucket.
            this.anchorPending = false;
            this.tickShift = (this.nextBucketToEmit - Math.floor(when / this.ticksPerBucket)) * this.ticksPerBucket;
        }
        return when + this.tickShift;
    }

    _handleMovement(row) {
        const startTick = this._playbackTick(row.whenToExecute);
        const { motorId, accelTicks, steadyTicks, decelTicks, steps: logicalSteps, isExtruder } = row;
        const steps = logicalSteps !== 0 && !this._directionAt(motorId, row.whenToExecute) ? -logicalSteps : logicalSteps;
        const axis = this._assignAxisName(motorId);
        const totalTicks = accelTicks + steadyTicks + decelTicks;
        if (totalTicks > 0) {
            this.maxBucketSeen = Math.max(this.maxBucketSeen, Math.ceil((startTick + totalTicks) / this.ticksPerBucket) - 1);
        }
        const state = this._ensureAxisState(axis);
        if (state) {
            state.lastTick = Math.max(state.lastTick, startTick + totalTicks);
            if (steps !== 0) state.hasSteps = true;
            state.active = true;
        }
        const extrudes = axis === 'E' || isExtruder;
        const profile = createMotionProfile(row);
        const setMaxBucket = (b) => { this.maxBucketSeen = Math.max(this.maxBucketSeen, b); };
        if (profile && profile.totalTicks > 0) {
            distributeWithProfile({
                startTick, profile, bucketSize: this.ticksPerBucket, setMaxBucket,
                accumulateNormalized: (b, frac) => (extrudes
                    ? this._recordBucketExtrusion(b, steps * frac * EXTRUDER_MM_PER_STEP_RRF)
                    : this._recordBucketSteps(axis, b, steps * frac)),
            });
        } else {
            distributeEvenly({
                startTick, durationTicks: totalTicks, bucketSize: this.ticksPerBucket, setMaxBucket,
                totalValue: extrudes ? steps * EXTRUDER_MM_PER_STEP_RRF : steps,
                accumulate: (b, delta) => (extrudes ? this._recordBucketExtrusion(b, delta) : this._recordBucketSteps(axis, b, delta)),
            });
        }
        this.activeAxes.add(axis);
        if (!this.axisAngles.has(axis)) this.axisAngles.set(axis, 0);
    }

    _parseTorqueRow(line) {
        if (!line.startsWith('T,')) return null;
        const parts = line.split(',');
        const d = parts.length >= 3 ? parseRrfDriveSpecifier(parts[1]) : null;
        const torqueNm = parts.length >= 3 ? Number(parts[2]) : NaN;
        const when = Number(parts[3]);
        return d && Number.isFinite(torqueNm) ? { motorId: rrfMotorId(d.canAddress, d.driver), torqueNm, when } : null;
    }

    _handleTorque({ motorId, torqueNm, when }) {
        const axis = this._assignAxisName(motorId);
        const cmd = Math.abs(torqueNm) < 1e-9
            ? { type: 'SetPositionMode', axis, driver: motorId }
            : { type: 'SetTorqueMode', axis, driver: motorId, torqueNm };
        // Legacy rows lack a tick and apply at the next unplayed step.
        const bucketIdx = Number.isSafeInteger(when) && when >= 0
            ? Math.max(this.nextBucketToEmit, Math.floor(this._playbackTick(when) / this.ticksPerBucket))
            : this.nextBucketToEmit;
        const controls = this.bucketControls.get(bucketIdx) || [];
        controls.push(cmd);
        this.bucketControls.set(bucketIdx, controls);
        this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
    }

    async _consumeCsvLines(lineIterable) {
        let metadataHandled = false;
        let lastWhen = null;
        for await (const rawLine of lineIterable) {
            const line = typeof rawLine === 'string' ? rawLine.trim() : '';
            if (!line) continue;
            if (!metadataHandled && line.startsWith('{')) {
                metadataHandled = true;
                continue;
            }
            metadataHandled = true;
            if (parseRrfDirectionRow(line)) continue;
            const torque = this._parseTorqueRow(line);
            if (torque) {
                await this._flushReadyBuckets();
                await this.pacer.waitWhilePaused();
                this._handleTorque(torque);
                await this.pacer.yieldForControls();
                continue;
            }
            const movements = parseCanMotionRow(line);
            if (movements.length === 0) continue;
            const { whenToExecute } = movements[0];
            if (lastWhen !== null && whenToExecute !== lastWhen) await this._flushReadyBuckets();
            for (const m of movements) {
                if (movements.length === 1 || m.steps !== 0 || this.driverToAxis.has(m.motorId)) this._handleMovement(m);
            }
            lastWhen = whenToExecute;
        }
        await this._flushReadyBuckets(true);
    }

    async _parseBinaryStream(stream) {
        let buffer = await readStreamArrayBuffer(stream);
        // A static host can serve a .can.gz as-is or with Content-Encoding:
        // gzip. In the latter case fetch has already decompressed the file.
        if (buffer.byteLength >= 2 && new DataView(buffer).getUint16(0) === 0x1f8b) {
            buffer = await new Response(new Blob([buffer]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
        }
        if (!buffer.byteLength) return;
        const view = new DataView(buffer);
        const total = view.byteLength;
        let offset = 0;
        const take = (n) => {
            if (offset + n > total) throw new Error('Unexpected end of CAN data');
            const pos = offset;
            offset += n;
            return pos;
        };
        let ctxTime = 0, ctxCol3 = 0, ctxCol4 = 0, ctxCol5 = 0, ctxAccel = 0, ctxDecel = 0, lastWhen = null;
        while (offset < total) {
            const mask = view.getUint8(take(1));
            const count = view.getUint8(take(1));
            // Bit 6 selects the extended address, driver and type header.
            // Legacy captures address driver zero.
            const extended = (mask & 0x40) !== 0;
            if (mask & 1) ctxTime = readUint64LEAsNumber(view, take(8));
            if (mask & 2) ctxCol3 = view.getInt32(take(4), true);
            if (mask & 4) ctxCol4 = view.getInt32(take(4), true);
            if (mask & 8) ctxCol5 = view.getInt32(take(4), true);
            if (mask & 16) ctxAccel = view.getFloat32(take(4), true);
            if (mask & 32) ctxDecel = view.getFloat32(take(4), true);
            for (let i = 0; i < count; i += 1) {
                const header = extended ? view.getUint16(take(2), true) : view.getUint8(take(1));
                const typeCode = extended ? (header >> 10) & 0x03 : header >> 6;
                const canAddress = header & (extended ? 0x7F : 0x3F);
                const driver = extended ? (header >> 7) & 0x07 : 0;
                const motorId = rrfMotorId(canAddress, driver);
                // The two-bit type encodes signed step counts or a float for extrusion.
                let value;
                switch (typeCode) {
                    case 0: value = view.getInt8(take(1)); break;
                    case 1: value = view.getInt16(take(2), true); break;
                    case 2: value = view.getInt32(take(4), true); break;
                    case 3: value = view.getFloat32(take(4), true); break;
                }
                if (lastWhen !== null && ctxTime !== lastWhen) await this._flushReadyBuckets();
                if (!extended || value !== 0 || this.driverToAxis.has(motorId)) {
                    this._handleMovement({
                        motorId, canAddress, driver, whenToExecute: ctxTime,
                        accelTicks: ctxCol3, steadyTicks: ctxCol4, decelTicks: ctxCol5,
                        steps: value, isExtruder: typeCode === 3, acceleration: ctxAccel, deceleration: ctxDecel,
                    });
                }
                lastWhen = ctxTime;
            }
        }
        await this._flushReadyBuckets(true);
    }

    async run(stream, format = FileFormat.RRF_CAN, { preserveTiming = false } = {}) {
        this.preserveTiming = preserveTiming;
        this.requireFirmwareDirections = false;
        this._resetState();
        if (format === FileFormat.RRF_CAN_BINARY) {
            await this._parseBinaryStream(stream);
        } else {
            // Keep the text for the direction prepass and playback, slicing one line at a time.
            const text = await readStreamText(stream);
            await this._playCsvUnit(() => linesOf(text), this.declaredDirections);
        }
        await this._flushReadyBuckets(true);
        await this.pacer.flushIdle();
    }

    // The host replies after all motion finishes. Every reply carries its own
    // driver directions, and its internal idle gaps and torque rows are replayed.
    async playReply(lines, dwellMs = 0) {
        this.anchorPending = true;
        this.requireFirmwareDirections = true;
        const rows = Array.isArray(lines) ? lines : Array.from(lines);
        await this._playCsvUnit(() => rows, new Map());
        // Count only time explicitly requested by G4. Carry fractional steps
        // across replies so a sequence of short dwells keeps its duration.
        const steps = dwellMs / (1000 * this.pacer.dt) + this.dwellRemainder;
        const whole = Math.round(steps);
        this.dwellRemainder = steps - whole;
        this.pacer.pendingIdleSteps += whole;
        await this.pacer.flushIdle();
    }

    handleMessage(data) {
        if (data.type === 'set_driver_to_axis') {
            this.setDriverToAxis(data.driverToAxis);
            this.setDriverDirections(data.driverDirections);
        }
    }
}

export function serveRrfCanPlayer(scope) {
    serveFirmwarePlayer(scope, new RrfCanPlayer({ sink: workerSink(scope) }), {
        label: 'RrfCanPlayer',
        formatFor: (name, { fetched }) => {
            const format = detectFileFormat(fetched ? name.replace(/\.can\.gz$/, '.can') : name);
            return isRrfFormat(format) ? format : (fetched ? FileFormat.RRF_CAN : null);
        },
    });
}

if (isWorkerScope(globalThis.self)) {
    serveRrfCanPlayer(globalThis.self);
}
