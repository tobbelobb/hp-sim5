import { MOTOR_AXIS_MAP, parseRrfDriveSpecifier, rrfMotorId } from './rrfFirmwareModel.js';
import {
    computeRelativeEncoderValues,
    formatEncoderReply,
    isEncoderQuery,
    parseM569Tokens,
    unpackEncoderResolverResult,
} from '../shared/firmwareBridgeUtils.js';
import { parseCanMotionRow, parseRrfDirectionRow } from './rrfCanCsv.js';
import { RrfCanPlayer } from './rrfCanPlayer.js';

export class RrfHttpBridge {
    constructor(options = {}) {
        this.baseUrl = options.baseUrl || 'http://localhost:8080';
        this.remoteSpoolSystem = options.remoteSpoolSystem || null;
        this.onGCodeReply = typeof options.onGCodeReply === 'function' ? options.onGCodeReply : null;
        this.driverToAxis = options.driverToAxis || new Map(MOTOR_AXIS_MAP);
        this.fetchImpl = options.fetchImpl || (typeof fetch !== 'undefined' ? fetch.bind(globalThis) : null);
        if (!this.fetchImpl) throw new Error('Fetch implementation is not available in this environment.');
        this.encoderResolver = typeof options.encoderResolver === 'function' ? options.encoderResolver : null;
        this.dt = Number.isFinite(options.dt) && options.dt > 0 ? options.dt : 1 / 500;
        this._encoderReferences = new Map();
        this._referenceGeneration = 0;
        this.player = this._createPlayer();
    }

    _createPlayer() {
        const generation = this._referenceGeneration;
        const emit = (cmd) => generation === this._referenceGeneration && this.remoteSpoolSystem?.addCommand(cmd, player.replyContext);
        const player = new RrfCanPlayer({
            sink: { command: emit, idle: (steps) => emit({ type: 'Idle', steps }) },
        });
        player.setDriverToAxis(this.driverToAxis);
        player.setDt(this.dt);
        player.pacer.setAsapMode(true);
        player.replies = Promise.resolve();
        return player;
    }

    resetSimulationReference() {
        this._referenceGeneration += 1;
        this.player = this._createPlayer();
        this._encoderReferences.clear();
    }

    _playReply(lines, context) {
        const { player } = this;
        const reply = player.replies.then(() => {
            player.replyContext = context;
            return player.playReply(lines);
        });
        player.replies = reply.catch(() => {});
        return reply;
    }

    _normalizeMotorDescriptor(raw) {
        if (raw == null) return null;
        if (typeof raw === 'object') {
            const addr = raw.can_address ?? raw.canAddress;
            if (Number.isFinite(addr)) return { canAddress: addr, driver: Number.isFinite(raw.driver) ? raw.driver : 0 };
            if (raw.driver !== undefined) return this._normalizeMotorDescriptor(raw.driver);
            if (Number.isFinite(raw.motorId)) return this._normalizeMotorDescriptor(raw.motorId);
            return null;
        }
        return parseRrfDriveSpecifier(raw);
    }

    async sendGCode(gcode, options = {}) {
        const { timeout = 30000, suppressCallbacks = false, context } = options;
        const simulatedEncoder = isEncoderQuery(gcode) && this.encoderResolver
            ? this._handleEncoderQuery(gcode, { timeout })
            : null;
        const generation = this._referenceGeneration;
        const controller = new AbortController();
        const timeoutId = setTimeout(() => controller.abort(), timeout);

        try {
            const response = await this.fetchImpl(`${this.baseUrl}/machine/code`, {
                method: 'POST',
                headers: { 'Content-Type': 'text/plain' },
                body: gcode,
                signal: controller.signal,
            });
            clearTimeout(timeoutId);
            if (!response.ok) throw new Error(`HTTP ${response.status}: ${response.statusText}`);

            const parsed = this._parseResponse(await response.text());
            if (parsed.motion.length > 0 && generation === this._referenceGeneration) {
                await this._playReply(parsed.rawMotionLines, context);
            }
            if (simulatedEncoder) {
                const directions = new Map();
                for (const line of parsed.rawMotionLines) {
                    const row = parseRrfDirectionRow(line);
                    if (row) directions.set(row.motorId, row.forwards);
                }
                const simulated = this._applyEncoderDirections(await simulatedEncoder, directions);
                if (simulated?.reply && !/^Error:\s*M569\.3:\s*Message not received/i.test(simulated.reply.trim())) {
                    parsed.reply = simulated.reply;
                    if (simulated.forceObservation && generation === this._referenceGeneration) {
                        parsed.forceObservation = simulated.forceObservation;
                    }
                }
            }
            if (!suppressCallbacks && this.onGCodeReply) {
                try { this.onGCodeReply(gcode, parsed.reply); } catch (_) {}
            }
            return parsed;
        } catch (error) {
            clearTimeout(timeoutId);
            if (error.name === 'AbortError') throw new Error(`G-code command timed out after ${timeout}ms`);
            throw error;
        }
    }

    async _handleEncoderQuery(gcode, { timeout = 30000 } = {}) {
        const { tokens, setReference } = parseM569Tokens(gcode, /^M569\.3\b/i, /P([0-9:\.]+)/i);
        const descriptors = tokens.map((p) => this._normalizeMotorDescriptor(p)).filter((d) => d && Number.isFinite(d.canAddress));
        if (descriptors.length === 0) return { reply: "Error: M569: missing parameter 'P'", motion: [], rawMotionLines: [] };

        const descriptorEntries = descriptors.map((descriptor) => ({
            descriptor,
            key: `${descriptor.canAddress}.${Number.isFinite(descriptor.driver) ? descriptor.driver : 0}`,
            axis: this.driverToAxis.get(rrfMotorId(descriptor.canAddress, descriptor.driver)),
        }));
        const axesForQuery = descriptorEntries.filter((e) => e.axis).map((e) => e.axis);
        if (axesForQuery.length === 0) return { reply: 'Error: M569.3: Message not received', motion: [], rawMotionLines: [] };

        let unpacked;
        try {
            const res = await this.encoderResolver({ axes: axesForQuery, timeoutMs: timeout, gcode });
            unpacked = unpackEncoderResolverResult(res, {
                setReference,
                expectedCount: descriptors.length,
                channels: descriptorEntries.filter((e) => e.axis).map(({ key, axis }) => ({ driver: key, axis })),
            });
        } catch (err) {
            return { reply: `Error: M569.3: ${err?.message || 'encoder read failed'}`, motion: [], rawMotionLines: [] };
        }
        if (!unpacked.anglesDeg?.length) return { reply: 'Error: M569.3: Message not received', motion: [], rawMotionLines: [] };

        const values = computeRelativeEncoderValues(descriptorEntries, unpacked.anglesDeg, this._encoderReferences, { setReference });
        return { values, descriptorEntries, forceObservation: unpacked.forceObservation, motion: [], rawMotionLines: [] };
    }

    _applyEncoderDirections(simulated, directions) {
        if (!simulated?.values) return simulated;
        const values = [];
        for (const [index, entry] of simulated.descriptorEntries.entries()) {
            const value = simulated.values[index];
            const motorId = rrfMotorId(entry.descriptor.canAddress, entry.descriptor.driver);
            if (entry.axis && !directions.has(motorId)) {
                return { reply: `Error: M569.3: the firmware did not report the direction of driver ${entry.key}`, motion: [], rawMotionLines: [] };
            }
            values.push(Number.isFinite(value) ? (directions.get(motorId) ? value : -value) : null);
        }
        return { ...simulated, reply: formatEncoderReply(values) };
    }

    _parseResponse(responseText) {
        const parts = responseText.split('---MOTION---');
        const result = { reply: parts[0].trim(), motion: [], rawMotionLines: [] };
        if (parts.length <= 1) return result;
        for (const rawLine of parts[1].trim().split('\n')) {
            const line = rawLine.trim();
            if (!line) continue;
            result.rawMotionLines.push(line);
            if (line.startsWith('{')) continue;
            if (line.startsWith('T,')) {
                const [, driver, torque] = line.split(',');
                const d = this._normalizeMotorDescriptor(driver);
                if (!d) continue;
                const torqueNm = parseFloat(torque);
                result.motion.push({
                    type: 'TorqueMode', can_address: d.canAddress, driver: d.driver,
                    motorId: rrfMotorId(d.canAddress, d.driver), torqueNm,
                    positionMode: Number.isFinite(torqueNm) && Math.abs(torqueNm) < 1e-12,
                });
                continue;
            }
            for (const m of parseCanMotionRow(line)) {
                result.motion.push({ ...m, type: 'Motion', timestamp: m.whenToExecute });
            }
        }
        return result;
    }

    _formatDriverSpecifier(input) {
        if (input == null) return '';
        if (typeof input === 'string') return input.trim();
        if (typeof input === 'number') {
            if (!Number.isFinite(input)) return '';
            const asInt = Math.round(input);
            return Math.abs(input - asInt) < 1e-9 && this.driverToAxis.has(asInt) ? `${asInt}.0` : `${input}`;
        }
        if (typeof input === 'object') {
            if (input.local === true || input.isLocal === true) {
                const local = Number.isFinite(input.driver) ? input.driver : (Number.isFinite(input.motorId) ? input.motorId : null);
                if (Number.isFinite(local)) return `${local}`;
            }
            const d = this._normalizeMotorDescriptor(input);
            if (d && Number.isFinite(d.canAddress)) return `${d.canAddress}.${Number.isFinite(d.driver) ? d.driver : 0}`;
        }
        return `${input}`;
    }

    async home() { return this.sendGCode('G28'); }
    async move(x, y, z, feedrate = 1000) {
        const parts = [x !== undefined && `X${x}`, y !== undefined && `Y${y}`, z !== undefined && `Z${z}`].filter(Boolean);
        return this.sendGCode(`G1 ${parts.join(' ')} F${feedrate}`);
    }
    async setTorqueMode(driver, directionForceN) { return this.sendGCode(`M569.4 P${this._formatDriverSpecifier(driver)} T${directionForceN}`); }
    async setPositionMode(driver) { return this.sendGCode(`M569.4 P${this._formatDriverSpecifier(driver)} T0`); }
    async getPosition() { return (await this.sendGCode('M114')).reply; }
    async getFirmwareInfo() { return this.sendGCode('M115'); }
}

export default RrfHttpBridge;
