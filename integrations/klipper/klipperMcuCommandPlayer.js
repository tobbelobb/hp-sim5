import { detectFileFormat, FileFormat, isKlipperFormat } from '../shared/fileFormatUtils.js';
import { PlaybackPacer } from '../shared/playbackPacer.js';
import { isWorkerScope, serveFirmwarePlayer, workerSink } from '../shared/firmwarePlayerWorker.js';
import { iterateSerialLines, createKlipperSerialDecoder } from './klipperSerialDecoder.js';
import {
    computeQueueStepDurationTicks,
    recordAnchoredStepSequence,
    recordDistributedSequence,
} from './motionUtils.js';
import {
  STEP_PIN_AXIS_MAP,
  DEFAULT_AXIS_ORDER,
  STEP_ANGLE_RAD,
  MCU_CLOCK_HZ_KLIPPER_HOST,
  EXTRUDER_MM_PER_STEP_KLIPPER,
  mapStepperNameToAxis,
} from './klipperFirmwareModel.js';

const serialDecoder = createKlipperSerialDecoder();

function normalizeBatchEntry(entry) {
    if (Array.isArray(entry)) {
        return { interval: Number(entry[0]) || 0, count: Number(entry[1]) || 0, add: Number(entry[2]) || 0 };
    }
    if (entry && typeof entry === 'object') {
        return { interval: Number(entry.interval) || 0, count: Number(entry.count) || 0, add: Number(entry.add) || 0 };
    }
    return { interval: 0, count: 0, add: 0 };
}

export function rebaseApiStepperBatch(rawBatch = {}, {
    sessionStartTime = null,
    clockHz = MCU_CLOCK_HZ_KLIPPER_HOST,
    previousLastStepTick = null,
} = {}) {
    const entries = Array.isArray(rawBatch.data) ? rawBatch.data.map(normalizeBatchEntry) : [];
    if (entries.length === 0) return null;

    const firstTime = Number(rawBatch.first_time ?? rawBatch.first_step_time);
    const baseOriginTick = Number.isFinite(previousLastStepTick) ? previousLastStepTick : 0;
    const adjustedFirstInterval = Number.isFinite(firstTime) && Number.isFinite(sessionStartTime)
        ? Math.max(1, Math.round((firstTime - sessionStartTime) * clockHz) - baseOriginTick)
        : Math.max(1, entries[0].interval);

    const first = entries[0];
    const absCount = Math.abs(first.count);
    const dir = first.count < 0 ? -1 : 1;
    const rebasedData = [];
    if (absCount > 0) {
        if (absCount === 1 || adjustedFirstInterval === first.interval) {
            rebasedData.push([adjustedFirstInterval, first.count, absCount === 1 ? 0 : first.add]);
        } else {
            rebasedData.push([adjustedFirstInterval, dir, 0]);
            rebasedData.push([Math.max(1, first.interval + first.add), dir * (absCount - 1), first.add]);
        }
    }
    for (let i = 1; i < entries.length; i += 1) {
        rebasedData.push([entries[i].interval, entries[i].count, entries[i].add]);
    }
    if (rebasedData.length === 0) return null;

    let endTick = baseOriginTick;
    for (const [interval, count, add] of rebasedData) {
        const steps = Math.abs(count);
        if (steps > 0) endTick += computeQueueStepDurationTicks(interval, steps, add);
    }
    return {
        ...rawBatch,
        first_clock: baseOriginTick,
        data: rebasedData,
        timeline_start_tick: baseOriginTick,
        timeline_last_tick: endTick,
    };
}

function resolveApiSessionStartTime(stepperBatches, trapqBatches, clockHz) {
    let minTrapq = Infinity;
    for (const batch of trapqBatches || []) {
        const first = Array.isArray(batch?.data) ? batch.data[0] : null;
        const t = Array.isArray(first) ? Number(first[0]) : NaN;
        if (Number.isFinite(t)) minTrapq = Math.min(minTrapq, t);
    }
    let minStepperStart = Infinity;
    for (const batch of stepperBatches || []) {
        const firstTime = Number(batch?.first_time ?? batch?.first_step_time);
        if (!Number.isFinite(firstTime)) continue;
        const firstEntry = Array.isArray(batch?.data) && batch.data.length > 0 ? normalizeBatchEntry(batch.data[0]) : null;
        const leadSec = firstEntry && firstEntry.interval > 0 ? firstEntry.interval / clockHz : 0;
        minStepperStart = Math.min(minStepperStart, firstTime - leadSec);
    }
    if (Number.isFinite(minTrapq) && Number.isFinite(minStepperStart)) {
        return Math.min(minTrapq, minStepperStart);
    }
    if (Number.isFinite(minTrapq)) return minTrapq;
    return Number.isFinite(minStepperStart) ? minStepperStart : null;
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

function parseKvPairs(text) {
    const out = {};
    for (const part of text.trim().split(/\s+/)) {
        const match = part.match(/^([a-zA-Z_]+)=(.+)$/);
        if (!match) {
            continue;
        }
        const [, key, rawVal] = match;
        const num = Number(rawVal);
        out[key] = Number.isNaN(num) ? rawVal : num;
    }
    return out;
}

// Decodes a Klipper MCU command log or live API motion session into one
// scheduled entry per physics step, delivered through its pacer to `sink`.
export class KlipperMcuCommandPlayer {
    constructor({ sink, clockHz = MCU_CLOCK_HZ_KLIPPER_HOST } = {}) {
        this.pacer = new PlaybackPacer(sink);
        this.clockHz = Number.isFinite(clockHz) && clockHz > 0 ? clockHz : MCU_CLOCK_HZ_KLIPPER_HOST;
        this.ticksPerBucket = this._computeTicksPerBucket(this.pacer.dt);
        this._resetState();
    }

    setDt(dt) {
        this.pacer.setDt(dt);
        this.ticksPerBucket = this._computeTicksPerBucket(this.pacer.dt);
    }

    setClockHz(clockHz) {
        if (Number.isFinite(clockHz) && clockHz > 0) {
            this.clockHz = clockHz;
            this.ticksPerBucket = this._computeTicksPerBucket(this.pacer.dt);
        }
    }

    _computeTicksPerBucket(dt) {
        return Math.max(1, Math.round(this.clockHz * dt));
    }

    _resetState() {
        this.axisByOid = new Map();
        this.usedAxes = new Set();
        this.axisStates = new Map();
        this.spoolAxisOrder = [];
        this.bucketSteps = new Map();
        this.bucketExtrusion = new Map();
        this.bucketAddToReference = new Map();
        this.axisAngles = new Map();
        this.nextBucketToEmit = 0;
        this.maxBucketSeen = -1;
        this.pacer.reset();
    }

    _ensureAxisState(axis) {
        if (!axis) {
            return null;
        }
        let state = this.axisStates.get(axis);
        if (!state) {
            state = {
                dir: 1,
                lastTick: 0,
                baseAngle: 0,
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

    _recordDistributedSequence(axis, startTick, durationTicks, totalValue) {
        recordDistributedSequence({
            axis,
            startTick,
            durationTicks,
            totalValue,
            bucketSize: this.ticksPerBucket,
            accumulateStepBucket: (bucketAxis, bucketIdx, delta) => {
                const bucketMap = this._ensureBucketMap(bucketAxis);
                bucketMap.set(bucketIdx, (bucketMap.get(bucketIdx) || 0) + delta);
            },
            accumulateExtrusionBucket: (bucketIdx, delta) => {
                this.bucketExtrusion.set(bucketIdx, (this.bucketExtrusion.get(bucketIdx) || 0) + delta);
            },
            setMaxBucket: (bucketIdx) => {
                this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
            },
        });
    }

    _initializeAxisAngle(axis, state) {
        if (!this.axisAngles.has(axis)) {
            this.axisAngles.set(axis, state.baseAngle || 0);
        }
    }

    async _flushReadyBuckets(force = false) {
        let upperBound = this.maxBucketSeen + 1;
        if (!force) {
            // Input is ordered per stepper. Every configured stepper, including
            // E, can still write to the bucket at its current clock. An idle
            // stepper holds that boundary until another command or EOF.
            for (const { lastTick } of this.axisStates.values()) {
                upperBound = Math.min(upperBound, Math.floor(lastTick / this.ticksPerBucket));
            }
        }
        while (this.nextBucketToEmit < upperBound) {
            await this._emitBucket(this.nextBucketToEmit);
            this.nextBucketToEmit += 1;
        }
        await this.pacer.flushIdle();
    }

    _recordQueueStep(axis, state, interval, count, add, dir) {
        if (count <= 0) return;
        if (axis === 'E') {
            // Keep extrusion anchored to the actual step timestamps.
            // Smearing E from the start of the sequence would begin
            // deposition before the first Klipper pulse has occurred.
            state.lastTick = recordAnchoredStepSequence({
                startTick: state.lastTick,
                intervalTicks: interval,
                count,
                addTicks: add,
                stepValue: dir * EXTRUDER_MM_PER_STEP_KLIPPER,
                bucketSize: this.ticksPerBucket,
                accumulate: (bucketIdx, delta) => {
                    this.bucketExtrusion.set(bucketIdx, (this.bucketExtrusion.get(bucketIdx) || 0) + delta);
                },
                setMaxBucket: (bucketIdx) => {
                    this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
                },
            });
        } else {
            const totalDurationTicks = computeQueueStepDurationTicks(interval, count, add);
            this._recordDistributedSequence(axis, state.lastTick, totalDurationTicks, dir * count);
            state.lastTick += totalDurationTicks;
        }
        this._initializeAxisAngle(axis, state);
    }

    _buildBucketCommand(bucketIdx, { emitInitialNonZero = true } = {}) {
        const bucketCommands = [];
        const addRefEntry = this.bucketAddToReference.get(bucketIdx);
        if (addRefEntry) {
            const addCmd = { type: 'Add to reference' };
            let hasDelta = false;
            for (const [axis, delta] of Object.entries(addRefEntry)) {
                if (!Number.isFinite(delta) || delta === 0) continue;
                addCmd[axis] = delta;
                hasDelta = true;
            }
            if (hasDelta) bucketCommands.push(addCmd);
            this.bucketAddToReference.delete(bucketIdx);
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
                this.axisAngles.set(axis, (this.axisAngles.get(axis) || 0) + deltaSteps * STEP_ANGLE_RAD);
                changed = true;
            }
            moveCmd[axis] = this.axisAngles.get(axis) || 0;
            if (axisMap) {
                axisMap.delete(bucketIdx);
                if (axisMap.size === 0) this.bucketSteps.delete(axis);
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

        if (emitInitialNonZero && !changed && bucketIdx === 0) {
            for (const axis of this.spoolAxisOrder) {
                if ((this.axisAngles.get(axis) || 0) !== 0) {
                    changed = true;
                    break;
                }
            }
        }

        if (changed) bucketCommands.push(moveCmd);

        return bucketCommands.length > 1
            ? { type: 'Frame', commands: bucketCommands }
            : bucketCommands[0] ?? null;
    }

    async _emitBucket(bucketIdx) {
        await this.pacer.beginStep();
        await this.pacer.endStep(this._buildBucketCommand(bucketIdx));
    }

    async _parseStream(stream, format = FileFormat.MCU_TEXT) {
        const lineIterator = format === FileFormat.MCU_SERIAL
            ? iterateSerialLines(stream, serialDecoder)
            : makeLineIterator(stream);

        for await (const rawLine of lineIterator) {
            const line = typeof rawLine === 'string' ? rawLine.trim() : '';
            if (line.length === 0 || line.startsWith('#')) {
                continue;
            }

            if (line.startsWith('config_stepper')) {
                const kv = parseKvPairs(line.slice('config_stepper'.length));
                const oid = kv.oid;
                if (oid == null) {
                    continue;
                }
                const normalizedPin = kv.step_pin.includes('/') ? kv.step_pin.split('/').pop() : kv.step_pin;
                let axis = STEP_PIN_AXIS_MAP[normalizedPin] || STEP_PIN_AXIS_MAP[kv.step_pin];
                if (!axis || this.usedAxes.has(axis)) {
                    axis = DEFAULT_AXIS_ORDER.find((candidate) => !this.usedAxes.has(candidate)) || null;
                }
                if (axis) {
                    this.usedAxes.add(axis);
                    this.axisByOid.set(oid, axis);
                    if (axis !== 'E' && !this.spoolAxisOrder.includes(axis)) {
                        this.spoolAxisOrder.push(axis);
                    }
                    this._ensureAxisState(axis);
                }
                continue;
            }

            if (line.startsWith('set_next_step_dir')) {
                const kv = parseKvPairs(line.slice('set_next_step_dir'.length));
                const axis = this.axisByOid.get(kv.oid);
                if (!axis) {
                    continue;
                }
                const state = this._ensureAxisState(axis);
                state.dir = (Number(kv.dir) === 0) ? -1 : 1;
                continue;
            }

            if (line.startsWith('set_position')) {
                const kv = parseKvPairs(line.slice('set_position'.length));
                const axis = this.axisByOid.get(kv.oid);
                if (!axis) {
                    continue;
                }
                const state = this._ensureAxisState(axis);
                const newAngle = Number(kv.pos || 0) * STEP_ANGLE_RAD;
                const delta = newAngle - state.baseAngle;
                if (delta !== 0) {
                    const bucketIdx = Math.floor(state.lastTick / this.ticksPerBucket);
                    const entry = this.bucketAddToReference.get(bucketIdx) || {};
                    entry[axis] = (entry[axis] || 0) + delta;
                    this.bucketAddToReference.set(bucketIdx, entry);
                    this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
                }
                state.baseAngle = newAngle;
                this._initializeAxisAngle(axis, state);
                await this._flushReadyBuckets();
                continue;
            }

            if (line.startsWith('queue_step')) {
                const kv = parseKvPairs(line.slice('queue_step'.length));
                const axis = this.axisByOid.get(kv.oid);
                if (!axis) continue;
                const state = this._ensureAxisState(axis);
                const interval = Number(kv.interval) || 1;
                const count = Number(kv.count) || 0;
                const add = ('add' in kv) ? Number(kv.add) || 0 : 0;
                if (count <= 0) continue;
                this._recordQueueStep(axis, state, interval, count, add, state.dir);
                await this._flushReadyBuckets();
                continue;
            }
        }
    }

    // Converts a Klipper live API motion session (dump_stepper + dump_trapq) into
    // the exact same per-step scheduled commands as an MCU log.
    playApiSession({ stepperBatches = [], trapqBatches = [], clockHz = this.clockHz } = {}) {
        this.setClockHz(clockHz);
        this._resetState();
        const sessionStartTime = resolveApiSessionStartTime(stepperBatches, trapqBatches, this.clockHz);
        const lastTickByStepper = new Map();

        for (const rawBatch of stepperBatches) {
            const axis = mapStepperNameToAxis(rawBatch?.name);
            if (!axis) continue;
            const rebased = rebaseApiStepperBatch(rawBatch, {
                sessionStartTime,
                clockHz: this.clockHz,
                previousLastStepTick: lastTickByStepper.get(rawBatch.name) ?? null,
            });
            if (!rebased) continue;
            lastTickByStepper.set(rawBatch.name, rebased.timeline_last_tick);

            const isFirstForAxis = !this.axisStates.has(axis);
            const state = this._ensureAxisState(axis);
            if (isFirstForAxis) {
                const startPos = Number(rebased.start_mcu_position) || 0;
                state.baseAngle = axis === 'E' ? 0 : startPos * STEP_ANGLE_RAD;
                if (axis !== 'E' && !this.spoolAxisOrder.includes(axis)) {
                    this.spoolAxisOrder.push(axis);
                }
                this._initializeAxisAngle(axis, state);
            }
            state.lastTick = rebased.first_clock;
            for (const [interval, signedCount, add] of rebased.data) {
                const absCount = Math.abs(signedCount);
                if (absCount <= 0) continue;
                this._recordQueueStep(axis, state, interval || 1, absCount, add || 0, signedCount < 0 ? -1 : 1);
            }
        }

        const commands = [];
        let pendingIdle = 0;
        for (let b = 0; b <= this.maxBucketSeen; b += 1) {
            const entry = this._buildBucketCommand(b, { emitInitialNonZero: false });
            if (entry) {
                if (pendingIdle > 0) {
                    commands.push({ type: 'Idle', steps: pendingIdle });
                    pendingIdle = 0;
                }
                commands.push(entry);
            } else {
                pendingIdle += 1;
            }
        }
        if (pendingIdle > 0 && commands.length > 0) {
            commands.push({ type: 'Idle', steps: pendingIdle });
        }
        return commands;
    }

    async run(stream, format = FileFormat.MCU_TEXT) {
        this._resetState();
        await this._parseStream(stream, format);
        await this._flushReadyBuckets(true);
        await this.pacer.flushIdle();
    }
}

// The worker entry: serves a player over the worker message protocol.
export function serveKlipperMcuCommandPlayer(scope) {
    serveFirmwarePlayer(scope, new KlipperMcuCommandPlayer({ sink: workerSink(scope) }), {
        label: 'KlipperMcuCommandPlayer',
        formatFor: (name, { fetched }) => {
            const format = detectFileFormat(name);
            if (isKlipperFormat(format)) return format;
            return fetched ? FileFormat.MCU_TEXT : null;
        },
    });
}

if (isWorkerScope(globalThis.self)) {
    serveKlipperMcuCommandPlayer(globalThis.self);
}
