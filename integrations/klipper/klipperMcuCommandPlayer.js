import { detectFileFormat, FileFormat, isKlipperFormat } from '../shared/fileFormatUtils.js';
import { isWorkerScope, serveFirmwarePlayer, workerSink } from '../shared/firmwarePlayerWorker.js';
import { StepBucketPlayer } from '../shared/stepBucketPlayer.js';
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
    const first = entries[0];
    const adjustedFirstInterval = Number.isFinite(firstTime) && Number.isFinite(sessionStartTime)
        ? Math.max(1, Math.round((firstTime - sessionStartTime) * clockHz) - baseOriginTick)
        : Math.max(1, first.interval);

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
    return { ...rawBatch, first_clock: baseOriginTick, data: rebasedData, timeline_start_tick: baseOriginTick, timeline_last_tick: endTick };
}

function resolveApiSessionStartTime(stepperBatches, trapqBatches, clockHz) {
    let minTime = Infinity;
    for (const batch of trapqBatches || []) {
        const t = Array.isArray(batch?.data?.[0]) ? Number(batch.data[0][0]) : NaN;
        if (Number.isFinite(t)) minTime = Math.min(minTime, t);
    }
    for (const batch of stepperBatches || []) {
        const firstTime = Number(batch?.first_time ?? batch?.first_step_time);
        if (!Number.isFinite(firstTime)) continue;
        const firstEntry = batch?.data?.length ? normalizeBatchEntry(batch.data[0]) : null;
        const leadSec = firstEntry && firstEntry.interval > 0 ? firstEntry.interval / clockHz : 0;
        minTime = Math.min(minTime, firstTime - leadSec);
    }
    return Number.isFinite(minTime) ? minTime : null;
}

async function* makeLineIterator(stream) {
    const reader = stream.pipeThrough(new TextDecoderStream()).getReader();
    let buffer = '';
    while (true) {
        const { value, done } = await reader.read();
        if (done) {
            if (buffer.length > 0) yield buffer;
            return;
        }
        buffer += value;
        let idx;
        while ((idx = buffer.indexOf('\n')) >= 0) {
            yield buffer.slice(0, idx);
            buffer = buffer.slice(idx + 1);
        }
    }
}

function parseKvPairs(text) {
    const out = {};
    for (const part of text.trim().split(/\s+/)) {
        const match = part.match(/^([a-zA-Z_]+)=(.+)$/);
        if (match) {
            const num = Number(match[2]);
            out[match[1]] = Number.isNaN(num) ? match[2] : num;
        }
    }
    return out;
}

export class KlipperMcuCommandPlayer extends StepBucketPlayer {
    constructor({ sink, clockHz = MCU_CLOCK_HZ_KLIPPER_HOST } = {}) {
        super({ sink, stepAngleRad: STEP_ANGLE_RAD });
        this.clockHz = Number.isFinite(clockHz) && clockHz > 0 ? clockHz : MCU_CLOCK_HZ_KLIPPER_HOST;
        this.ticksPerBucket = Math.max(1, Math.round(this.clockHz * this.pacer.dt));
        this._resetState();
    }

    setDt(dt) {
        this.pacer.setDt(dt);
        this.ticksPerBucket = Math.max(1, Math.round(this.clockHz * this.pacer.dt));
    }

    setClockHz(clockHz) {
        if (Number.isFinite(clockHz) && clockHz > 0) {
            this.clockHz = clockHz;
            this.ticksPerBucket = Math.max(1, Math.round(this.clockHz * this.pacer.dt));
        }
    }

    _resetState() {
        this._resetBaseState();
        this.axisByOid = new Map();
        this.bucketAddToReference = new Map();
    }

    _ensureAxisState(axis) {
        if (!axis) return null;
        let state = this.axisStates.get(axis);
        if (!state) {
            state = { dir: 1, lastTick: 0, baseAngle: 0 };
            this.axisStates.set(axis, state);
        }
        return state;
    }

    _initializeAxisAngle(axis, state) {
        if (!this.axisAngles.has(axis)) this.axisAngles.set(axis, state.baseAngle || 0);
    }

    _takeBucketPrefixCommands(bucketIdx) {
        const addRefEntry = this.bucketAddToReference.get(bucketIdx);
        if (!addRefEntry) return [];
        this.bucketAddToReference.delete(bucketIdx);
        const addCmd = { type: 'Add to reference' };
        let hasDelta = false;
        for (const [axis, delta] of Object.entries(addRefEntry)) {
            if (!Number.isFinite(delta) || delta === 0) continue;
            addCmd[axis] = delta;
            hasDelta = true;
        }
        return hasDelta ? [addCmd] : [];
    }

    _recordQueueStep(axis, state, interval, count, add, dir) {
        if (count <= 0) return;
        if (axis === 'E') {
            // Deposition starts with the first actual MCU pulse. Distributing
            // extrusion from the sequence's start would deposit material early.
            state.lastTick = recordAnchoredStepSequence({
                startTick: state.lastTick,
                intervalTicks: interval,
                count,
                addTicks: add,
                stepValue: dir * EXTRUDER_MM_PER_STEP_KLIPPER,
                bucketSize: this.ticksPerBucket,
                accumulate: (bucketIdx, delta) => this._recordBucketExtrusion(bucketIdx, delta),
                setMaxBucket: (bucketIdx) => { this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx); },
            });
        } else {
            const totalDurationTicks = computeQueueStepDurationTicks(interval, count, add);
            recordDistributedSequence({
                axis,
                startTick: state.lastTick,
                durationTicks: totalDurationTicks,
                totalValue: dir * count,
                bucketSize: this.ticksPerBucket,
                accumulateStepBucket: (bucketAxis, bucketIdx, delta) => this._recordBucketSteps(bucketAxis, bucketIdx, delta),
                accumulateExtrusionBucket: (bucketIdx, delta) => this._recordBucketExtrusion(bucketIdx, delta),
                setMaxBucket: (bucketIdx) => { this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx); },
            });
            state.lastTick += totalDurationTicks;
        }
        this._initializeAxisAngle(axis, state);
    }

    async _parseStream(stream, format = FileFormat.MCU_TEXT) {
        const lineIterator = format === FileFormat.MCU_SERIAL
            ? iterateSerialLines(stream, serialDecoder)
            : makeLineIterator(stream);

        for await (const rawLine of lineIterator) {
            const line = typeof rawLine === 'string' ? rawLine.trim() : '';
            if (!line || line.startsWith('#')) continue;

            if (line.startsWith('config_stepper')) {
                const kv = parseKvPairs(line.slice('config_stepper'.length));
                if (kv.oid == null) continue;
                const normalizedPin = kv.step_pin.includes('/') ? kv.step_pin.split('/').pop() : kv.step_pin;
                let axis = STEP_PIN_AXIS_MAP[normalizedPin] || STEP_PIN_AXIS_MAP[kv.step_pin];
                if (!axis || this.usedAxes.has(axis)) {
                    axis = DEFAULT_AXIS_ORDER.find((candidate) => !this.usedAxes.has(candidate)) || null;
                }
                if (axis) {
                    this.usedAxes.add(axis);
                    this.axisByOid.set(kv.oid, axis);
                    if (axis !== 'E' && !this.spoolAxisOrder.includes(axis)) this.spoolAxisOrder.push(axis);
                    this._ensureAxisState(axis);
                }
            } else if (line.startsWith('set_next_step_dir')) {
                const kv = parseKvPairs(line.slice('set_next_step_dir'.length));
                const axis = this.axisByOid.get(kv.oid);
                if (axis) this._ensureAxisState(axis).dir = Number(kv.dir) === 0 ? -1 : 1;
            } else if (line.startsWith('set_position')) {
                const kv = parseKvPairs(line.slice('set_position'.length));
                const axis = this.axisByOid.get(kv.oid);
                if (!axis) continue;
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
            } else if (line.startsWith('queue_step')) {
                const kv = parseKvPairs(line.slice('queue_step'.length));
                const axis = this.axisByOid.get(kv.oid);
                const count = Number(kv.count) || 0;
                if (!axis || count <= 0) continue;
                const state = this._ensureAxisState(axis);
                this._recordQueueStep(axis, state, Number(kv.interval) || 1, count, Number(kv.add) || 0, state.dir);
                await this._flushReadyBuckets();
            }
        }
    }

    // Rebases live API timestamps and feeds the same physics buckets as MCU logs.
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

            const isFirst = !this.axisStates.has(axis);
            const state = this._ensureAxisState(axis);
            if (isFirst) {
                state.baseAngle = axis === 'E' ? 0 : (Number(rebased.start_mcu_position) || 0) * STEP_ANGLE_RAD;
                if (axis !== 'E' && !this.spoolAxisOrder.includes(axis)) this.spoolAxisOrder.push(axis);
                this._initializeAxisAngle(axis, state);
            }
            state.lastTick = rebased.first_clock;
            for (const [interval, signedCount, add] of rebased.data) {
                const absCount = Math.abs(signedCount);
                if (absCount > 0) this._recordQueueStep(axis, state, interval || 1, absCount, add || 0, signedCount < 0 ? -1 : 1);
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
        if (pendingIdle > 0 && commands.length > 0) commands.push({ type: 'Idle', steps: pendingIdle });
        return commands;
    }

    async run(stream, format = FileFormat.MCU_TEXT) {
        this._resetState();
        await this._parseStream(stream, format);
        await this._flushReadyBuckets(true);
        await this.pacer.flushIdle();
    }
}

export function serveKlipperMcuCommandPlayer(scope) {
    serveFirmwarePlayer(scope, new KlipperMcuCommandPlayer({ sink: workerSink(scope) }), {
        label: 'KlipperMcuCommandPlayer',
        formatFor: (name, { fetched }) => {
            const format = detectFileFormat(name);
            return isKlipperFormat(format) ? format : (fetched ? FileFormat.MCU_TEXT : null);
        },
    });
}

if (isWorkerScope(globalThis.self)) {
    serveKlipperMcuCommandPlayer(globalThis.self);
}
