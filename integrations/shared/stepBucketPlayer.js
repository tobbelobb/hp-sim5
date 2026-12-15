import { PlaybackPacer } from './playbackPacer.js';

// Shared bucketed step-playback base class for firmware motion players (RRF CAN and Klipper MCU).
export class StepBucketPlayer {
    constructor({ sink, stepAngleRad } = {}) {
        this.pacer = new PlaybackPacer(sink);
        this.stepAngleRad = stepAngleRad;
        this.ticksPerBucket = 1;
        this._resetBaseState();
    }

    _resetBaseState() {
        this.axisStates = new Map();
        this.spoolAxisOrder = [];
        this.axisAngles = new Map();
        this.bucketSteps = new Map();
        this.bucketExtrusion = new Map();
        this.nextBucketToEmit = 0;
        this.maxBucketSeen = -1;
        this.usedAxes = new Set();
        this.pacer.reset();
    }

    _ensureBucketMap(axis) {
        let map = this.bucketSteps.get(axis);
        if (!map) {
            map = new Map();
            this.bucketSteps.set(axis, map);
        }
        return map;
    }

    _recordBucketSteps(axis, bucketIdx, delta) {
        if (!Number.isFinite(delta) || delta === 0) return;
        const map = this._ensureBucketMap(axis);
        map.set(bucketIdx, (map.get(bucketIdx) || 0) + delta);
        this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
    }

    _recordBucketExtrusion(bucketIdx, delta) {
        if (!Number.isFinite(delta) || delta === 0) return;
        this.bucketExtrusion.set(bucketIdx, (this.bucketExtrusion.get(bucketIdx) || 0) + delta);
        this.maxBucketSeen = Math.max(this.maxBucketSeen, bucketIdx);
    }

    _takeBucketPrefixCommands(_bucketIdx) {
        return [];
    }

    _readyBucketThreshold(force = false) {
        if (force) return this.maxBucketSeen + 1;
        // Each configured stepper can still write to the bucket at its current
        // clock. An idle stepper holds that boundary until another command or EOF.
        let upperBound = this.maxBucketSeen + 1;
        for (const { lastTick } of this.axisStates.values()) {
            upperBound = Math.min(upperBound, Math.floor(lastTick / this.ticksPerBucket));
        }
        return upperBound;
    }

    async _flushReadyBuckets(force = false) {
        const threshold = this._readyBucketThreshold(force);
        if (threshold == null) return;
        const upperBound = Math.min(threshold, this.maxBucketSeen + 1);
        while (this.nextBucketToEmit < upperBound) {
            await this._emitBucket(this.nextBucketToEmit);
            this.nextBucketToEmit += 1;
        }
        await this.pacer.flushIdle();
    }

    _buildBucketCommand(bucketIdx, { emitInitialNonZero = true, forceEmitMove = false } = {}) {
        const bucketCommands = this._takeBucketPrefixCommands(bucketIdx);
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
                this.axisAngles.set(axis, (this.axisAngles.get(axis) || 0) + deltaSteps * this.stepAngleRad);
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
        this.bucketExtrusion.delete(bucketIdx);

        if (emitInitialNonZero && !changed && bucketIdx === 0) {
            changed = this.spoolAxisOrder.some((axis) => (this.axisAngles.get(axis) || 0) !== 0);
        }
        if (changed || forceEmitMove) {
            bucketCommands.push(moveCmd);
        }
        return bucketCommands.length > 1
            ? { type: 'Frame', commands: bucketCommands }
            : bucketCommands[0] ?? null;
    }

    async _emitBucket(bucketIdx) {
        await this.pacer.beginStep();
        await this.pacer.endStep(this._buildBucketCommand(bucketIdx));
    }
}
