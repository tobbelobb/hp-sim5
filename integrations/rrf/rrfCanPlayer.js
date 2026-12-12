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
import { PlaybackPacer } from '../shared/playbackPacer.js';
import { isWorkerScope, serveFirmwarePlayer, workerSink } from '../shared/firmwarePlayerWorker.js';
import {
    createMotionProfile,
    distributeEvenly,
    distributeWithProfile,
} from '../shared/motionUtils.js';


const UINT32_MULTIPLIER = 0x1_0000_0000;

function readUint64LEAsNumber(view, offset) {
    const lower = view.getUint32(offset, true);
    const upper = view.getUint32(offset + 4, true);
    const value = upper * UINT32_MULTIPLIER + lower;
    if (!Number.isSafeInteger(value)) {
        throw new Error('CAN timestamp exceeds supported precision');
    }
    return value;
}

async function* makeLineIterator(stream) {
    const reader = stream.pipeThrough(new TextDecoderStream()).getReader();
    let buffer = '';
    while (true) {
        const { value, done } = await reader.read();
        if (done) {
            if (buffer.length > 0) {
                yield buffer;
            }
            break;
        }
        buffer += value;
        let newlineIndex;
        while ((newlineIndex = buffer.indexOf('\n')) >= 0) {
            const line = buffer.slice(0, newlineIndex);
            buffer = buffer.slice(newlineIndex + 1);
            yield line;
        }
    }
}

// Decodes RRF CAN motion into one scheduled entry per physics step, delivered through
// its pacer to `sink` (see playbackPacer.js): a capture file with run(), or live
// firmware replies with playReply().
export class RrfCanPlayer {
    constructor({ sink } = {}) {
        this.pacer = new PlaybackPacer(sink);
        this.ticksPerBucket = computeTicksPerBucket(this.pacer.dt);
        this.axisByMotorId = new Map();
        this.driverToAxis = new Map(MOTOR_AXIS_MAP);
        // The player stands in for the remote boards, which apply M569 S to the logical steps
        // the main board sends over CAN when they start each move: a reversed driver turns its
        // motor the other way, and a change also reaches moves sent earlier that start later.
        // Torque rows already carry RRF's direction handling and play unchanged. Changing
        // direction keeps the motors' positions. Motor id -> [{ when, forwards }] in firmware
        // ticks, from the firmware's direction rows or a recording's declared directions.
        this.directionTimeline = new Map();
        // Motor id -> { when, forwards } of the latest decoded move, to refuse a direction row
        // that arrives after a move it should have reversed.
        this.decodedDirection = new Map();
        // Live replies must state every driver's direction; recordings fall back to RRF's
        // default (forwards) for drivers their config never sets.
        this.requireFirmwareDirections = false;
        this.baselineEmitted = false;
        this._resetState();
    }

    // Declares a recording's directions, e.g. from its config's M569 S lines (see
    // rrfFirmwareModel.js): motor id -> "runs forwards". Direction rows in the recording
    // still apply from their time on.
    setDriverDirections(driverDirections) {
        this.directionTimeline = new Map();
        this.decodedDirection = new Map();
        const entries = driverDirections instanceof Map
            ? Array.from(driverDirections.entries())
            : Array.isArray(driverDirections) ? driverDirections : Object.entries(driverDirections || {});
        for (const [driver, forwards] of entries) {
            const descriptor = parseRrfDriveSpecifier(driver);
            if (descriptor) {
                this.directionTimeline.set(rrfMotorId(descriptor.canAddress, descriptor.driver),
                    [{ when: -Infinity, forwards: forwards !== false }]);
            }
        }
    }

    _recordDirection({ motorId, driver, forwards, when }) {
        let timeline = this.directionTimeline.get(motorId);
        if (!timeline) {
            timeline = [];
            this.directionTimeline.set(motorId, timeline);
        }
        // An earlier time than the last setting means the firmware clock restarted, so the
        // later settings and decoded moves belong to the previous session.
        if (timeline.length > 0 && timeline[timeline.length - 1].when > when) {
            while (timeline.length > 0 && timeline[timeline.length - 1].when > when) {
                timeline.pop();
            }
            this.decodedDirection.delete(motorId);
        }
        const decoded = this.decodedDirection.get(motorId);
        if (decoded && decoded.when >= when && decoded.forwards !== forwards) {
            throw new Error(`RRF driver ${driver} changed direction at tick ${when}, after a move starting at tick ${decoded.when} was decoded with the old direction`);
        }
        timeline.push({ when, forwards });
    }

    // The direction a driver uses for a move starting at firmware tick `when`. Settings
    // before the one in force can no longer matter: a driver's moves start in order.
    _directionAt(motorId, when) {
        const timeline = this.directionTimeline.get(motorId);
        let index = timeline ? timeline.length - 1 : -1;
        while (index >= 0 && timeline[index].when > when) {
            index -= 1;
        }
        let forwards = true;
        if (index >= 0) {
            timeline.splice(0, index);
            forwards = timeline[0].forwards;
        } else if (this.requireFirmwareDirections) {
            throw new Error(`The firmware reported no direction for RRF driver ${typeof motorId === 'number' ? `${motorId}.0` : motorId} before tick ${when}`);
        }
        this.decodedDirection.set(motorId, { when, forwards });
        return forwards;
    }

    setDt(dt) {
        this.pacer.setDt(dt);
        this.ticksPerBucket = computeTicksPerBucket(this.pacer.dt);
    }

    _resetState() {
        this.axisStates = new Map();
        this.spoolAxisOrder = [];
        this.axisAngles = new Map();
        this.bucketSteps = new Map();
        this.bucketExtrusion = new Map();
        this.bucketControls = new Map();
        this.nextBucketToEmit = 0;
        this.maxBucketSeen = -1;
        // Shifts firmware ticks onto the playback timeline (see playReply).
        this.tickShift = 0;
        this.anchorPending = false;
        this.pacer.reset();
        this.activeAxes = new Set();
        this.usedAxes = new Set();
        this.axisByMotorId.clear();
        this.baselineEmitted = false;
    }

    setDriverToAxis(driverToAxis) {
        const entries = driverToAxis instanceof Map
            ? Array.from(driverToAxis.entries())
            : Array.isArray(driverToAxis)
                ? driverToAxis
                : Object.entries(driverToAxis || {});
        const next = new Map();
        for (const [driver, axis] of entries) {
            const descriptor = parseRrfDriveSpecifier(driver);
            const axisName = typeof axis === 'string' ? axis.toUpperCase() : '';
            if (descriptor && axisName) {
                next.set(rrfMotorId(descriptor.canAddress, descriptor.driver), axisName);
            }
        }
        this.driverToAxis = next.size > 0 ? next : new Map(MOTOR_AXIS_MAP);
        this._resetState();
    }

    _ensureAxisState(axis) {
        if (!axis) {
            return null;
        }
        let state = this.axisStates.get(axis);
        if (!state) {
            state = {
                lastTick: 0,
                active: false,
                hasSteps: false,
            };
            this.axisStates.set(axis, state);
        }
        return state;
    }

    _ensureBucketMap(axis) {
        let map = this.bucketSteps.get(axis);
        if (!map) {
            map = new Map();
            this.bucketSteps.set(axis, map);
        }
        return map;
    }

    _assignAxisName(motorId) {
        if (this.axisByMotorId.has(motorId)) {
            return this.axisByMotorId.get(motorId);
        }
        // A configured motor keeps its axis; an unconfigured one takes an axis no
        // configured motor claims, so the order motors appear in never remaps them.
        const configured = new Set(this.driverToAxis.values());
        let axis = this.driverToAxis.get(motorId);
        if (!axis || this.usedAxes.has(axis)) {
            axis = DEFAULT_AXIS_ORDER.find(candidate => !this.usedAxes.has(candidate) && !configured.has(candidate));
        }
        if (!axis) {
            axis = `M${motorId}`;
        }
        this.axisByMotorId.set(motorId, axis);
        this.usedAxes.add(axis);
        if (axis !== 'E' && !this.spoolAxisOrder.includes(axis)) {
            this.spoolAxisOrder.push(axis);
        }
        this._ensureAxisState(axis);
        return axis;
    }

    _markAxisActive(axis) {
        const state = this._ensureAxisState(axis);
        if (!state) {
            return;
        }
        state.active = true;
        this.activeAxes.add(axis);
        if (!this.axisAngles.has(axis)) {
            this.axisAngles.set(axis, 0);
        }
    }

    _readyBucketThreshold(force = false) {
        if (force) {
            return this.maxBucketSeen + 1;
        }
        if (this.maxBucketSeen < 0 || this.activeAxes.size === 0) {
            return null;
        }
        let minBucket = Infinity;
        let hasBlockingAxis = false;
        for (const axis of this.activeAxes) {
            const state = this.axisStates.get(axis);
            if (!state) {
                continue;
            }
            if (!state.hasSteps && state.lastTick === 0) {
                continue;
            }
            hasBlockingAxis = true;
            const bucket = Math.floor(state.lastTick / this.ticksPerBucket);
            minBucket = Math.min(minBucket, bucket);
        }
        if (!hasBlockingAxis) {
            return this.maxBucketSeen + 1;
        }
        return minBucket;
    }

    async _flushReadyBuckets(force = false) {
        const threshold = this._readyBucketThreshold(force);
        if (threshold == null) {
            return;
        }
        const upperBound = Math.min(threshold, this.maxBucketSeen + 1);
        while (this.nextBucketToEmit < upperBound) {
            await this._emitBucket(this.nextBucketToEmit);
            this.nextBucketToEmit += 1;
        }
        await this.pacer.flushIdle();
    }

    async _emitBucket(bucketIdx) {
        await this.pacer.beginStep();

        const bucketCommands = [];
        const controls = this.bucketControls.get(bucketIdx);
        if (controls) {
            for (const control of controls) {
                bucketCommands.push(control);
            }
            this.bucketControls.delete(bucketIdx);
        }

        let changed = false;
        const moveCmd = { type: 'Move' };

        for (const axis of this.spoolAxisOrder) {
            const state = this.axisStates.get(axis);
            if (!this.axisAngles.has(axis)) {
                this.axisAngles.set(axis, state?.baseAngle || 0);
            }
            const axisMap = this.bucketSteps.get(axis);
            const deltaSteps = axisMap ? axisMap.get(bucketIdx) || 0 : 0;
            if (deltaSteps !== 0) {
                const current = this.axisAngles.get(axis) || 0;
                const newAngle = current + deltaSteps * STEP_ANGLE_RAD;
                this.axisAngles.set(axis, newAngle);
                changed = true;
            }
            moveCmd[axis] = this.axisAngles.get(axis) || 0;
            if (axisMap) {
                axisMap.delete(bucketIdx);
                if (axisMap.size === 0) {
                    this.bucketSteps.delete(axis);
                }
            }
        }

        const extrusionDelta = this.bucketExtrusion.get(bucketIdx) || 0;
        if (extrusionDelta !== 0) {
            moveCmd.E = extrusionDelta;
            changed = true;
        }
        if (this.bucketExtrusion.has(bucketIdx)) {
            this.bucketExtrusion.delete(bucketIdx);
        }

        if (!changed && bucketIdx === 0) {
            for (const axis of this.spoolAxisOrder) {
                if ((this.axisAngles.get(axis) || 0) !== 0) {
                    changed = true;
                    break;
                }
            }
        }

        // If nothing has been emitted yet, ensure we send an explicit baseline at bucket 0
        if (!changed && bucketCommands.length === 0 && bucketIdx === 0 && !this.baselineEmitted) {
            changed = true;
        }

        if (changed || this.preserveTiming) {
            bucketCommands.push(moveCmd);
        }

        if (bucketIdx === 0 && bucketCommands.length > 0) {
            this.baselineEmitted = true;
        }

        await this.pacer.endStep(bucketCommands.length > 1
            ? { type: 'Frame', commands: bucketCommands }
            : bucketCommands[0] ?? null);
    }

    _recordBucketSteps(axis, bucketIdx, delta) {
        if (!Number.isFinite(delta) || delta === 0) {
            return;
        }
        const axisMap = this._ensureBucketMap(axis);
        axisMap.set(bucketIdx, (axisMap.get(bucketIdx) || 0) + delta);
        this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
    }

    _recordBucketExtrusion(bucketIdx, delta) {
        if (!Number.isFinite(delta) || delta === 0) {
            return;
        }
        this.bucketExtrusion.set(bucketIdx, (this.bucketExtrusion.get(bucketIdx) || 0) + delta);
        this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
    }

    _distributeEvenly(startTick, durationTicks, totalValue, accumulate) {
        distributeEvenly({
            startTick,
            durationTicks,
            totalValue,
            bucketSize: this.ticksPerBucket,
            accumulate,
            setMaxBucket: (bucketIdx) => {
                this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
            },
        });
    }

    _createMotionProfile(row) {
        return createMotionProfile(row);
    }

    _distributeWithProfile(startTick, profile, accumulateNormalized) {
        distributeWithProfile({
            startTick,
            profile,
            bucketSize: this.ticksPerBucket,
            accumulateNormalized,
            setMaxBucket: (bucket) => {
                this.maxBucketSeen = Math.max(this.maxBucketSeen, bucket);
            },
        });
    }

    _handleMovement(row) {
        if (this.anchorPending) {
            // A live reply starts at the timeline's frontier, keeping its phase within a bucket.
            this.anchorPending = false;
            this.tickShift = (this.nextBucketToEmit - Math.floor(row.whenToExecute / this.ticksPerBucket)) * this.ticksPerBucket;
        }
        const whenToExecute = row.whenToExecute + this.tickShift;
        const {
            motorId,
            accelTicks,
            steadyTicks,
            decelTicks,
            steps: logicalSteps,
            isExtruder,
        } = row;
        const steps = logicalSteps !== 0 && !this._directionAt(motorId, row.whenToExecute) ? -logicalSteps : logicalSteps;

        const axis = this._assignAxisName(motorId);
        const totalTicks = accelTicks + steadyTicks + decelTicks;
        if (totalTicks > 0) {
            const endBucket = Math.ceil((whenToExecute + totalTicks) / this.ticksPerBucket) - 1;
            this.maxBucketSeen = Math.max(this.maxBucketSeen, endBucket);
        }
        const state = this._ensureAxisState(axis);
        if (state) {
            state.lastTick = Math.max(state.lastTick, whenToExecute + totalTicks);
        }

        const extrudes = axis === 'E' || isExtruder;
        const startTick = whenToExecute;
        const profile = this._createMotionProfile(row);
        const useProfile = profile && profile.totalTicks > 0;
        const distribute = (bucketIdx, normalizedDelta) => {
            const deltaValue = steps * normalizedDelta;
            if (extrudes) {
                this._recordBucketExtrusion(bucketIdx, deltaValue * EXTRUDER_MM_PER_STEP_RRF);
            } else {
                this._recordBucketSteps(axis, bucketIdx, deltaValue);
            }
        };
        if (useProfile) {
            this._distributeWithProfile(startTick, profile, distribute);
        } else if (extrudes) {
            const extrusionMm = steps * EXTRUDER_MM_PER_STEP_RRF;
            this._distributeEvenly(startTick, totalTicks, extrusionMm, (bucketIdx, delta) => {
                this._recordBucketExtrusion(bucketIdx, delta);
            });
        } else {
            this._distributeEvenly(startTick, totalTicks, steps, (bucketIdx, delta) => {
                this._recordBucketSteps(axis, bucketIdx, delta);
            });
        }

        if (state && steps !== 0) {
            state.hasSteps = true;
        }
        this._markAxisActive(axis);
    }

    _parseTorqueRow(line) {
        if (!line || !line.startsWith('T,')) {
            return null;
        }
        const parts = line.split(',');
        if (parts.length < 3) {
            return null;
        }
        const descriptor = parseRrfDriveSpecifier(parts[1]);
        const torqueNm = Number(parts[2]);
        if (!descriptor || !Number.isFinite(torqueNm)) {
            return null;
        }
        return { motorId: rrfMotorId(descriptor.canAddress, descriptor.driver), torqueNm };
    }

    // Untimestamped CSV torque/position rows flush completed buckets and attach
    // in order to the frontier bucket (nextBucketToEmit) so they apply before
    // any co-timed Move in one physics step without shifting firmware buckets.
    _handleTorque(row) {
        const { motorId, torqueNm } = row;
        const axis = this._assignAxisName(motorId);
        if (!axis) {
            return;
        }
        const isPositionMode = Math.abs(torqueNm) < 1e-9;
        const command = isPositionMode
            ? { type: 'SetPositionMode', axis, driver: motorId }
            : { type: 'SetTorqueMode', axis, driver: motorId, torqueNm };
        const bucketIdx = this.nextBucketToEmit;
        let controls = this.bucketControls.get(bucketIdx);
        if (!controls) {
            controls = [];
            this.bucketControls.set(bucketIdx, controls);
        }
        controls.push(command);
        this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
    }

    async _consumeCsvLines(lineIterable, { directionsRecorded = false } = {}) {
        let metadataHandled = false;
        let lastWhen = null;

        for await (const rawLine of lineIterable) {
            const line = typeof rawLine === 'string' ? rawLine.trim() : '';
            if (!line) {
                continue;
            }
            if (!metadataHandled && line.startsWith('{')) {
                metadataHandled = true;
                continue;
            }
            metadataHandled = true;

            const direction = parseRrfDirectionRow(line);
            if (direction) {
                if (!directionsRecorded) {
                    this._recordDirection(direction);
                }
                continue;
            }

            const torque = this._parseTorqueRow(line);
            if (torque) {
                await this._flushReadyBuckets();
                await this.pacer.waitWhilePaused();
                this._handleTorque(torque);
                await this.pacer.yieldForControls();
                continue;
            }

            const movements = parseCanMotionRow(line);
            if (movements.length === 0) {
                continue;
            }
            const { whenToExecute } = movements[0];
            if (lastWhen !== null && whenToExecute !== lastWhen) {
                await this._flushReadyBuckets();
            }
            for (const movement of movements) {
                if (movements.length === 1 || movement.steps !== 0 || this.driverToAxis.has(movement.motorId)) {
                    this._handleMovement(movement);
                }
            }
            lastWhen = whenToExecute;
        }
        await this._flushReadyBuckets(true);
    }

    async _parseCsvStream(stream) {
        const lineIterator = makeLineIterator(stream);
        await this._consumeCsvLines(lineIterator);
    }

    async _readStreamToArrayBuffer(stream) {
        if (!stream || typeof stream.getReader !== 'function') {
            return new ArrayBuffer(0);
        }
        const reader = stream.getReader();
        const chunks = [];
        let totalLength = 0;
        try {
            while (true) {
                const { value, done } = await reader.read();
                if (done) {
                    break;
                }
                if (value == null) {
                    continue;
                }
                let chunk;
                if (value instanceof Uint8Array) {
                    chunk = value;
                } else if (value instanceof ArrayBuffer) {
                    chunk = new Uint8Array(value);
                } else {
                    continue;
                }
                chunks.push(chunk);
                totalLength += chunk.byteLength;
            }
        } finally {
            if (reader.releaseLock) {
                reader.releaseLock();
            }
        }
        if (chunks.length === 0) {
            return new ArrayBuffer(0);
        }
        if (chunks.length === 1) {
            const [single] = chunks;
            if (single.byteOffset === 0 && single.byteLength === single.buffer.byteLength) {
                return single.buffer;
            }
        }
        const merged = new Uint8Array(totalLength);
        let offset = 0;
        for (const chunk of chunks) {
            merged.set(chunk, offset);
            offset += chunk.byteLength;
        }
        return merged.buffer;
    }

    async _parseBinaryStream(stream) {
        const buffer = await this._readStreamToArrayBuffer(stream);
        if (!buffer || buffer.byteLength === 0) {
            return;
        }
        const view = new DataView(buffer);
        const totalLength = view.byteLength;
        let offset = 0;

        const ensureAvailable = (size) => {
            if (offset + size > totalLength) {
                throw new Error('Unexpected end of CAN data');
            }
        };

        let ctxTime = 0;
        let ctxCol3 = 0;
        let ctxCol4 = 0;
        let ctxCol5 = 0;
        let ctxAccel = 0.0;
        let ctxDecel = 0.0;
        let lastWhen = null;

        while (offset < totalLength) {
            ensureAvailable(2);
            const mask = view.getUint8(offset++);
            const count = view.getUint8(offset++);
            // Bit 6 selects the extended address, driver and type header
            // written by csv2can.py. Legacy items always target driver zero.
            const extendedMotorId = (mask & 0x40) !== 0;

            if (mask & 1) {
                ensureAvailable(8);
                ctxTime = readUint64LEAsNumber(view, offset);
                offset += 8;
            }
            if (mask & 2) {
                ensureAvailable(4);
                ctxCol3 = view.getInt32(offset, true);
                offset += 4;
            }
            if (mask & 4) {
                ensureAvailable(4);
                ctxCol4 = view.getInt32(offset, true);
                offset += 4;
            }
            if (mask & 8) {
                ensureAvailable(4);
                ctxCol5 = view.getInt32(offset, true);
                offset += 4;
            }
            if (mask & 16) {
                ensureAvailable(4);
                ctxAccel = view.getFloat32(offset, true);
                offset += 4;
            }
            if (mask & 32) {
                ensureAvailable(4);
                ctxDecel = view.getFloat32(offset, true);
                offset += 4;
            }

            for (let i = 0; i < count; i += 1) {
                const headerSize = extendedMotorId ? 2 : 1;
                ensureAvailable(headerSize);
                const header = extendedMotorId ? view.getUint16(offset, true) : view.getUint8(offset);
                offset += headerSize;
                const typeCode = extendedMotorId ? (header >> 10) & 0x03 : header >> 6;
                const canAddress = header & (extendedMotorId ? 0x7F : 0x3F);
                const driver = extendedMotorId ? (header >> 7) & 0x07 : 0;
                const motorId = rrfMotorId(canAddress, driver);
                let value;
                switch (typeCode) {
                    case 0:
                        ensureAvailable(1);
                        value = view.getInt8(offset);
                        offset += 1;
                        break;
                    case 1:
                        ensureAvailable(2);
                        value = view.getInt16(offset, true);
                        offset += 2;
                        break;
                    case 2:
                        ensureAvailable(4);
                        value = view.getInt32(offset, true);
                        offset += 4;
                        break;
                    case 3:
                        ensureAvailable(4);
                        value = view.getFloat32(offset, true);
                        offset += 4;
                        break;
                    default:
                        throw new Error(`Unsupported CAN type code: ${typeCode}`);
                }
                const whenToExecute = ctxTime;
                if (lastWhen !== null && whenToExecute !== lastWhen) {
                    await this._flushReadyBuckets();
                }
                const movement = {
                    motorId,
                    canAddress,
                    driver,
                    whenToExecute,
                    accelTicks: ctxCol3,
                    steadyTicks: ctxCol4,
                    decelTicks: ctxCol5,
                    steps: value,
                    isExtruder: typeCode === 3,
                    acceleration: ctxAccel,
                    deceleration: ctxDecel,
                };
                if (!extendedMotorId || value !== 0 || this.driverToAxis.has(motorId)) {
                    this._handleMovement(movement);
                }
                lastWhen = whenToExecute;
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
            await this._parseCsvStream(stream);
        }
        await this._flushReadyBuckets(true);
        await this.pacer.flushIdle();
    }

    // Plays one live firmware reply's motion rows (CAN CSV) after the previous reply.
    // The firmware time between replies passes as free simulator steps while the
    // host waits, so a reply starts at the frontier; its own idle gaps, co-timed rows
    // and torque rows play exactly as they would from a capture.
    // A reply is the complete capture of one G-code: the firmware states every driver's
    // direction at its start and when an M569 S changes one. Its direction rows are read
    // before its moves, so each move gets the direction in force when it starts.
    async playReply(lines) {
        this.anchorPending = true;
        this.requireFirmwareDirections = true;
        // The host replies only once the motion has finished, so earlier replies' moves all
        // started before this one's rows; a row older than them means the clock restarted.
        this.decodedDirection.clear();
        const rows = Array.from(lines);
        for (const line of rows) {
            const direction = parseRrfDirectionRow(typeof line === 'string' ? line.trim() : '');
            if (direction) {
                this._recordDirection(direction);
            }
        }
        await this._consumeCsvLines(rows, { directionsRecorded: true });
        await this.pacer.flushIdle();
    }

    handleMessage(data) {
        if (data.type === 'set_driver_to_axis') {
            this.setDriverToAxis(data.driverToAxis);
            // A reused worker never keeps the previous machine's directions.
            this.setDriverDirections(data.driverDirections);
        }
    }
}

// The worker entry: serves a player over the worker message protocol.
export function serveRrfCanPlayer(scope) {
    serveFirmwarePlayer(scope, new RrfCanPlayer({ sink: workerSink(scope) }), {
        label: 'RrfCanPlayer',
        formatFor: (name, { fetched }) => {
            const format = detectFileFormat(name);
            if (isRrfFormat(format)) return format;
            return fetched ? FileFormat.RRF_CAN : null;
        },
    });
}

if (isWorkerScope(globalThis.self)) {
    serveRrfCanPlayer(globalThis.self);
}
