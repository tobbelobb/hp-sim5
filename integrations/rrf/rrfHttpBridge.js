import {
  MOTOR_AXIS_MAP,
  parseRrfDriveSpecifier,
  parseRrfDriverDirectionCommand,
  reversedRrfMotorIds,
  rrfMotorId,
} from './rrfFirmwareModel.js';
import { replyClockSample } from '../shared/forceObservation.js';
import { parseCanMotionRow } from './rrfCanCsv.js';
import { RrfCanPlayer } from './rrfCanPlayer.js';

// Sends G-code to the RRF host simulator. The CAN motion each reply carries plays
// through the same decoder as a capture file (RrfCanPlayer), into remoteSpoolSystem.
export class RrfHttpBridge {
    constructor(options = {}) {
        this.baseUrl = options.baseUrl || 'http://localhost:8080';
        this.remoteSpoolSystem = options.remoteSpoolSystem || null;
        this.onGCodeReply = typeof options.onGCodeReply === 'function' ? options.onGCodeReply : null;
        this.driverToAxis = options.driverToAxis || new Map(MOTOR_AXIS_MAP);
        // M569 S of each CAN driver (motor id -> runs forwards). Seeded from
        // options.driverDirections, then read from the firmware (see
        // _refreshDriverDirections) unless options.readDriverDirections is false.
        this.driverDirections = new Map();
        this._mergeDriverDirections(options.driverDirections);
        this._driverDirectionsStale = options.readDriverDirections !== false;
        this._driverDirectionsRefresh = null;
        this.fetchImpl = options.fetchImpl || (typeof fetch !== 'undefined' ? fetch.bind(globalThis) : null);
        if (!this.fetchImpl) {
            throw new Error('Fetch implementation is not available in this environment.');
        }
        this.encoderResolver = typeof options.encoderResolver === 'function' ? options.encoderResolver : null;

        this.dt = Number.isFinite(options.dt) && options.dt > 0 ? options.dt : 1 / 500;
        this._encoderReferences = new Map();
        // Counts simulator resets; a reply to G-code sent before one belongs to the old world.
        this._referenceGeneration = 0;
        this.player = this._createPlayer();
    }

    // One decoder per simulator world. Its replies decode one at a time, in the order
    // received, and only while its world lasts. Each output carries the context of the
    // reply it decodes (see sendGCode). The decoder counts motor angles from zero.
    _createPlayer() {
        const generation = this._referenceGeneration;
        const current = () => generation === this._referenceGeneration;
        const emit = (command) => current() && this.remoteSpoolSystem?.addCommand(command, player.replyContext);
        const player = new RrfCanPlayer({
            sink: {
                command: emit,
                idle: (steps) => emit({ type: 'Idle', steps }),
            },
        });
        player.setDriverToAxis(this.driverToAxis);
        player.setDriverDirections(this.driverDirections);
        player.setDt(this.dt);
        player.pacer.setAsapMode(true);
        player.replies = Promise.resolve();
        return player;
    }

    // Direction is a property of the drivers the simulator stands in for: the decoder
    // (remote boards) reverses a reversed driver's steps, and an M569.3 reply negates its
    // encoder reading as RRF's ReadODrive3Encoder does. RRF itself already applies it
    // to M569.4 torque.
    setDriverDirections(directions) {
        this._mergeDriverDirections(directions);
        // Applies from the next reply on: replies still decoding keep the old directions.
        const { player } = this;
        const snapshot = new Map(this.driverDirections);
        player.replies = player.replies.then(() => player.setDriverDirections(snapshot));
    }

    // Reads every CAN driver's direction from the firmware's object model
    // (boards[].drivers[].config.direction): the setting RRF itself uses for encoder
    // replies and torque requests. Config files, macros and M569 sent by anyone all
    // land there. A firmware without this model keeps the directions already known.
    async _refreshDriverDirections() {
        const query = async (key) => {
            const response = await this.fetchImpl(
                `${this.baseUrl}/machine/model?key=${encodeURIComponent(key)}&flags=d99vn`);
            if (!response?.ok || typeof response.text !== 'function') {
                return undefined;
            }
            return JSON.parse(await response.text())?.result;
        };
        try {
            const directions = new Map();
            for (let index = 1; index <= 128; index += 1) {
                const canAddress = await query(`boards[${index}].canAddress`);
                if (!Number.isInteger(canAddress)) {
                    break;
                }
                const drivers = await query(`boards[${index}].drivers`);
                (Array.isArray(drivers) ? drivers : []).forEach((driver, driverIndex) => {
                    if (typeof driver?.config?.direction === 'boolean') {
                        directions.set(rrfMotorId(canAddress, driverIndex), driver.config.direction);
                    }
                });
            }
            if (directions.size > 0) {
                this.setDriverDirections(directions);
            }
        } catch (_error) {
            // Not an RRF object model: keep the directions already known.
        }
    }

    async _ensureDriverDirections() {
        if (this._driverDirectionsStale) {
            this._driverDirectionsStale = false;
            this._driverDirectionsRefresh = this._refreshDriverDirections();
        }
        await this._driverDirectionsRefresh;
    }

    _mergeDriverDirections(directions) {
        const entries = directions instanceof Map
            ? directions.entries()
            : Array.isArray(directions) ? directions : Object.entries(directions || {});
        for (const [driver, forwards] of entries) {
            const descriptor = parseRrfDriveSpecifier(driver);
            if (descriptor) {
                this.driverDirections.set(rrfMotorId(descriptor.canAddress, descriptor.driver), forwards !== false);
            }
        }
    }

    _isReversed(descriptor) {
        return reversedRrfMotorIds(this.driverDirections)
            .has(rrfMotorId(descriptor.canAddress, descriptor.driver));
    }

    // A reset world counts motor and encoder angles from zero with a fresh decoder; a
    // reply still decoding for the old world emits nothing more.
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
        // A reply that fails fails its own G-code, not the replies after it.
        player.replies = reply.catch(() => {});
        return reply;
    }

    async sendGCode(gcode, options = {}) {
        const {
            timeout = 30000,
            suppressCallbacks = false,
            // Handed back with every simulator command decoded from this G-code's reply.
            context,
        } = options;

        await this._ensureDriverDirections();
        const isEncoderQuery = this._isEncoderQuery(gcode);
        const simulatedEncoder = isEncoderQuery && this.encoderResolver
            ? this._handleEncoderQuery(gcode, { timeout, suppressCallbacks: true })
            : null;

        const generation = this._referenceGeneration;
        const controller = new AbortController();
        const timeoutId = setTimeout(() => controller.abort(), timeout);

        try {
            const response = await this.fetchImpl(`${this.baseUrl}/machine/code`, {
                method: 'POST',
                headers: {
                    'Content-Type': 'text/plain',
                },
                body: gcode,
                signal: controller.signal,
            });
            clearTimeout(timeoutId);

            if (!response.ok) {
                throw new Error(`HTTP ${response.status}: ${response.statusText}`);
            }

            const text = await response.text();
            const parsed = this._parseResponse(text);

            // Direction settings may have changed: read them again before the next G-code.
            // Until then, an accepted M569 S is taken at its word.
            if (/^\s*(?:M569(?![.\d])|M98\b|M999\b)/i.test(gcode)) {
                const directions = parseRrfDriverDirectionCommand(gcode);
                if (directions && !/^Error\b/i.test(parsed.reply)) {
                    this.setDriverDirections(directions);
                }
                this._driverDirectionsStale = this._driverDirectionsRefresh !== null;
            }

            if (parsed.motion.length > 0 && generation === this._referenceGeneration) {
                await this._playReply(parsed.rawMotionLines, context);
            }

            if (simulatedEncoder) {
                const simulated = await simulatedEncoder;
                if (simulated?.reply) {
                    const replyText = simulated.reply.trim();
                    const skipOverride = /^Error:\s*M569\.3:\s*Message not received/i.test(replyText);
                    if (!skipOverride) {
                        parsed.reply = simulated.reply;
                        if (simulated.forceObservation && generation === this._referenceGeneration) {
                            parsed.forceObservation = simulated.forceObservation;
                        }
                    }
                }
            }

            if (!suppressCallbacks && this.onGCodeReply) {
                try {
                    this.onGCodeReply(gcode, parsed.reply);
                } catch (_err) {
                    // Ignore listener errors
                }
            }

            return parsed;
        } catch (error) {
            clearTimeout(timeoutId);
            if (error.name === 'AbortError') {
                throw new Error(`G-code command timed out after ${timeout}ms`);
            }
            throw error;
        }
    }

    _getTorqueMotorDescriptor(event) {
        if (!event || event.type !== 'TorqueMode') {
            return null;
        }
        const canAddressCandidate = event.can_address ?? event.canAddress;
        if (Number.isFinite(canAddressCandidate)) {
            const driverIndex = Number.isFinite(event.driver) ? event.driver : 0;
            return {
                canAddress: canAddressCandidate,
                driver: driverIndex,
            };
        }
        const fallback = this._normalizeMotorDescriptorValue(event.driver ?? event.motorId);
        return fallback;
    }

    _normalizeMotorDescriptorValue(raw) {
        if (raw == null) {
            return null;
        }
        if (typeof raw === 'object') {
            const canAddressCandidate = raw.can_address ?? raw.canAddress ?? raw.motorId;
            const driverCandidate = raw.driver;
            if (Number.isFinite(canAddressCandidate)) {
                const driverIndex = Number.isFinite(driverCandidate) ? driverCandidate : 0;
                return {
                    canAddress: canAddressCandidate,
                    driver: driverIndex,
                };
            }
            if (Number.isFinite(driverCandidate)) {
                return this._normalizeMotorDescriptorValue(driverCandidate);
            }
            if (Number.isFinite(raw.motorId)) {
                return this._normalizeMotorDescriptorValue(raw.motorId);
            }
            return null;
        }

        return parseRrfDriveSpecifier(raw);
    }

    _motorDescriptorKey(descriptor) {
        if (!descriptor || !Number.isFinite(descriptor.canAddress)) {
            return null;
        }
        const driverIndex = Number.isFinite(descriptor.driver) ? descriptor.driver : 0;
        return `${descriptor.canAddress}.${driverIndex}`;
    }

    _getMotorDescriptorFromInput(input) {
        if (!input) {
            return null;
        }
        if (typeof input === 'object') {
            if (input.type === 'TorqueMode') {
                return this._getTorqueMotorDescriptor(input);
            }
            const canAddressCandidate = input.can_address ?? input.canAddress;
            if (Number.isFinite(canAddressCandidate)) {
                const driverIndex = Number.isFinite(input.driver) ? input.driver : 0;
                return {
                    canAddress: canAddressCandidate,
                    driver: driverIndex,
                };
            }
            if (Number.isFinite(input.motorId)) {
                return this._normalizeMotorDescriptorValue(input.motorId);
            }
            if (typeof input.driver !== 'undefined') {
                return this._normalizeMotorDescriptorValue(input.driver);
            }
            return null;
        }
        return this._normalizeMotorDescriptorValue(input);
    }

    _parseEncoderQuery(gcode) {
        if (typeof gcode !== 'string' || !/^M569\.3\b/i.test(gcode.trim())) {
            return { descriptors: [], setReference: false };
        }
        const pMatch = gcode.match(/P([0-9:\.]+)/i);
        const descriptors = pMatch
            ? pMatch[1]
                .split(':')
                .map((p) => this._normalizeMotorDescriptorValue(p))
                .filter((descriptor) => descriptor && Number.isFinite(descriptor.canAddress))
            : [];
        const setReference = /\bS(?:\s|$|-?[0-9])/i.test(gcode);
        return { descriptors, setReference };
    }

    _isEncoderQuery(gcode) {
        return typeof gcode === 'string' && /^M569\.3\b/i.test(gcode.trim());
    }

    async _handleEncoderQuery(gcode, options = {}) {
        const { timeout = 30000, suppressCallbacks = false } = options;
        const { descriptors, setReference } = this._parseEncoderQuery(gcode);
        if (!descriptors || descriptors.length === 0) {
            return { reply: "Error: M569: missing parameter 'P'", motion: [], rawMotionLines: [] };
        }

        const descriptorEntries = descriptors.map((descriptor) => ({
            descriptor,
            key: this._motorDescriptorKey(descriptor),
            axis: this.driverToAxis.get(rrfMotorId(descriptor.canAddress, descriptor.driver)),
        }));
        const axesForQuery = descriptorEntries
            .filter((entry) => entry.axis)
            .map((entry) => entry.axis);

        if (axesForQuery.length === 0) {
            return { reply: 'Error: M569.3: Message not received', motion: [], rawMotionLines: [] };
        }

        let anglesDeg = null;
        let forceObservation;
        try {
            const resolverResult = await this.encoderResolver({
                axes: axesForQuery,
                timeoutMs: timeout,
                gcode,
            });
            if (Array.isArray(resolverResult)) {
                anglesDeg = resolverResult;
            } else if (resolverResult && Array.isArray(resolverResult.anglesDeg)) {
                anglesDeg = resolverResult.anglesDeg;
                if (resolverResult.forceObservation && !setReference && !resolverResult.sessionError
                    && axesForQuery.length === descriptors.length
                    && anglesDeg.length === descriptors.length && anglesDeg.every(Number.isFinite)) {
                    const clockSample = replyClockSample(resolverResult.simulationClock);
                    forceObservation = { ...resolverResult.forceObservation,
                        encoder_channels: descriptorEntries.map(({ key, axis }) => ({ driver: key, axis })),
                        ...(clockSample && { clock_sample: clockSample }) };
                }
            }
        } catch (err) {
            const message = err?.message || 'encoder read failed';
            return { reply: `Error: M569.3: ${message}`, motion: [], rawMotionLines: [] };
        }

        if (!anglesDeg || anglesDeg.length === 0) {
            return { reply: 'Error: M569.3: Message not received', motion: [], rawMotionLines: [] };
        }

        const values = [];
        let encoderIdx = 0;
        for (const entry of descriptorEntries) {
            if (!entry.axis) {
                values.push(null);
                continue;
            }
            const rawValue = anglesDeg[encoderIdx++];
            if (setReference && entry.key && Number.isFinite(rawValue)) {
                this._encoderReferences.set(entry.key, rawValue);
            }
            const reference = entry.key && this._encoderReferences.has(entry.key)
                ? this._encoderReferences.get(entry.key)
                : 0;
            const relative = Number.isFinite(rawValue) ? rawValue - reference : null;
            const directionCorrected = Number.isFinite(relative) && this._isReversed(entry.descriptor)
                ? -relative
                : relative;
            values.push(Number.isFinite(directionCorrected) ? directionCorrected : null);
        }

        const reply = this._formatEncoderReply(values);
        if (!suppressCallbacks && this.onGCodeReply) {
            try {
                this.onGCodeReply(gcode, reply);
            } catch (_err) {
                // Ignore listener errors
            }
        }
        return { reply, forceObservation, motion: [], rawMotionLines: [] };
    }

    _formatEncoderReply(values) {
        if (!Array.isArray(values) || values.length === 0) {
            return '[ ]';
        }
        const formatValue = (value) => {
            if (!Number.isFinite(value)) {
                return 'nan';
            }
            return value.toFixed(2);
        };
        const content = values.map((v) => `${formatValue(v)}`).join(', ');
        return `[${content}, ]`;
    }

    _parseResponse(responseText) {
        const parts = responseText.split('---MOTION---');
        const result = {
            reply: parts[0].trim(),
            motion: [],
            rawMotionLines: [],
        };

        if (parts.length > 1) {
            const motionLines = parts[1].trim().split('\n');
            for (const rawLine of motionLines) {
                const line = rawLine.trim();
                if (!line) {
                    continue;
                }
                result.rawMotionLines.push(line);
                if (line.startsWith('{')) {
                    continue;
                }

                if (line.startsWith('T,')) {
                    const [, driver, torque] = line.split(',');
                    const descriptor = this._normalizeMotorDescriptorValue(driver);
                    if (!descriptor) {
                        continue;
                    }
                    const torqueNm = parseFloat(torque);
                    const positionMode = Number.isFinite(torqueNm) && Math.abs(torqueNm) < 1e-12;
                    result.motion.push({
                        type: 'TorqueMode',
                        can_address: descriptor.canAddress,
                        driver: descriptor.driver,
                        motorId: rrfMotorId(descriptor.canAddress, descriptor.driver),
                        torqueNm,
                        positionMode,
                    });
                    continue;
                }

                for (const movement of parseCanMotionRow(line)) {
                    result.motion.push({
                        ...movement,
                        type: 'Motion',
                        timestamp: movement.whenToExecute,
                    });
                }
            }
        }

        return result;
    }

    async home() {
        return this.sendGCode('G28');
    }

    async move(x, y, z, feedrate = 1000) {
        const parts = [];
        if (x !== undefined) parts.push(`X${x}`);
        if (y !== undefined) parts.push(`Y${y}`);
        if (z !== undefined) parts.push(`Z${z}`);
        return this.sendGCode(`G1 ${parts.join(' ')} F${feedrate}`);
    }

    async setTorqueMode(driver, directionForceN) {
        const target = this._formatDriverSpecifier(driver);
        return this.sendGCode(`M569.4 P${target} T${directionForceN}`);
    }

    async setPositionMode(driver) {
        const target = this._formatDriverSpecifier(driver);
        return this.sendGCode(`M569.4 P${target} T0`);
    }

    async getPosition() {
        const result = await this.sendGCode('M114');
        return result.reply;
    }

    async getFirmwareInfo() {
        return this.sendGCode('M115');
    }

    _formatDriverSpecifier(input) {
        if (input == null) {
            return '';
        }
        if (typeof input === 'string') {
            const trimmed = input.trim();
            return trimmed.length > 0 ? trimmed : '';
        }
        if (typeof input === 'number') {
            if (!Number.isFinite(input)) {
                return '';
            }
            const asInt = Math.round(input);
            const isInteger = Math.abs(input - asInt) < 1e-9;
            if (isInteger) {
                if (this.driverToAxis.has(asInt)) {
                    return `${asInt}.0`;
                }
                return `${asInt}`;
            }
            return `${input}`;
        }
        if (typeof input === 'object') {
            if (input.local === true || input.isLocal === true) {
                const localDriver = Number.isFinite(input.driver)
                    ? input.driver
                    : Number.isFinite(input.motorId)
                        ? input.motorId
                        : null;
                if (Number.isFinite(localDriver)) {
                    return `${localDriver}`;
                }
            }
            const descriptor = this._getMotorDescriptorFromInput(input);
            if (descriptor && Number.isFinite(descriptor.canAddress)) {
                const driverIndex = Number.isFinite(descriptor.driver) ? descriptor.driver : 0;
                return `${descriptor.canAddress}.${driverIndex}`;
            }
        }
        return `${input}`;
    }
}

export default RrfHttpBridge;
