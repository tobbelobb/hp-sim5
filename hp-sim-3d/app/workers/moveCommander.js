import { pos_to_motor_pos_samples_deg, spool_r_in_origin_first_guess, norm, subtract, add, scale } from './kinematics.js';
import { guessed_anchors } from './guessedData.js';
import { FileFormat } from '../../../integrations/shared/fileFormatUtils.js';
import { PlaybackPacer } from '../../../integrations/shared/playbackPacer.js';
import { isWorkerScope, serveFirmwarePlayer, workerSink } from '../../../integrations/shared/firmwarePlayerWorker.js';


async function* makeLineIterator(stream) {
    const reader = stream.pipeThrough(new TextDecoderStream()).getReader();
    let buffer = '';
    while (true) {
        const { done, value } = await reader.read();
        if (done) {
            if (buffer.length > 0) {
                yield buffer;
            }
            break;
        }
        buffer += value;
        let eolIndex;
        while ((eolIndex = buffer.indexOf('\n')) >= 0) {
            const line = buffer.slice(0, eolIndex);
            buffer = buffer.slice(eolIndex + 1);
            yield line;
        }
    }
}


// Interpolates G-code into one scheduled entry per physics step, delivered through
// its pacer to `sink` (see playbackPacer.js).
export class MoveCommander {
    constructor({ sink } = {}) {
        this.pacer = new PlaybackPacer(sink);
        this.pacer.setDt(1.0 / 200.0); // Fallback from Python version
        this.motorAxes = 'ABCDIJKLO'.slice(0, guessed_anchors.length).split('');
        this.last_speed_mm_per_min = 1000.0;
        this.current_angles_rad = guessed_anchors.map(() => 0);
        this.anchors_mm = guessed_anchors;
        this.current_pos_mm = { 'X': 0.0, 'Y': 0.0, 'Z': 0.0 };
        this.spool_radius_mm = spool_r_in_origin_first_guess;
        this.low_axis_max_force = 20.0;
        this.use_flex = false;
        this.spool_buildup_factor = 0.0;
        this._resetExtrusion();
    }

    get dt() {
        return this.pacer.dt;
    }

    setDt(dt) {
        this.pacer.setDt(dt);
    }

    _resetExtrusion() {
        this.absolute_extrusion = true;
        this.last_e = 0.0;
    }

    configure(configText) {
        const anchors = new Map();
        const params = {};
        for (const raw of configText.split(/\r?\n/)) {
            const line = raw.split(';')[0];
            if (/^M669\b/.test(line)) {
                for (const match of line.matchAll(/\b([ABCDIJKLO])([-+\d.]+:[-+\d.]+:[-+\d.]+)/g)) {
                    anchors.set(match[1], match[2].split(':').map(Number));
                }
            }
            if (/^M666\b/.test(line)) {
                for (const match of line.matchAll(/\b([QRULHO])([-+\d.:]+)/g)) {
                    params[match[1]] = match[2].split(':').map(Number);
                }
            }
        }
        this.motorAxes = [...'ABCDIJKLO'].filter(axis => anchors.has(axis));
        if (!this.motorAxes.length) throw new Error('Firmware configuration has no anchor coordinates');
        this.anchors_mm = this.motorAxes.map(axis => anchors.get(axis));
        this.current_angles_rad = this.motorAxes.map(() => 0);
        this.spool_radius_mm = params.R;
        this.spool_buildup_factor = params.Q?.[0] ?? 0;
        this.spoolParams = params;
        this._resetExtrusion();
    }

    _parse_g1_command(line) {
        const parts = line.trim().split(/\s+/);
        const command = { type: 'G1' };
        for (const part of parts) {
            const code = part.charAt(0).toUpperCase();
            const value = parseFloat(part.substring(1));
            if (code === 'X' || code === 'Y' || code === 'Z' || code === 'E') {
                command[code] = value;
            } else if (code === 'F') {
                this.last_speed_mm_per_min = value;
            }
        }
        command['speed'] = this.last_speed_mm_per_min;
        return command;
    }

    _parse_g92_command(line) {
        const parts = line.trim().split(/\s+/);
        const command = { type: 'G92' };
        let has_coords = false;
        for (const part of parts) {
            const code = part.charAt(0).toUpperCase();
            const value = parseFloat(part.substring(1));
            if (Number.isFinite(value) && (code === 'X' || code === 'Y' || code === 'Z' || code === 'E')) {
                command[code] = value;
                has_coords = true;
            }
        }
        return has_coords ? command : null;
    }

    _parse_g6_command(line) {
        const parts = line.trim().split(/\s+/);
        const command = { type: 'G6' };
        for (const part of parts) {
            const code = part.charAt(0).toUpperCase();
            const value = parseFloat(part.substring(1));
            if (this.motorAxes.includes(code)) {
                command[code] = value;
            } else if (code === 'F') {
                command['speed'] = value;
            }
        }
        return command;
    }

    async _emitStep(command) {
        await this.pacer.beginStep();
        await this.pacer.endStep(command);
    }

    async run(stream) {
        this.pacer.reset();
        this._resetExtrusion();
        const motorAxes = this.motorAxes;
        const axesXYZ = ['X', 'Y', 'Z'];

        const lineIterator = makeLineIterator(stream);
        for await (const rawLine of lineIterator) {
            await this.pacer.waitWhilePaused();

            const line = rawLine.split(';', 1)[0].trim();
            const code = line.split(/\s+/, 1)[0].toUpperCase();
            let command;
            if (code === 'M82' || code === 'M83') {
                this.absolute_extrusion = code === 'M82';
                continue;
            } else if (code === 'G1') {
                command = this._parse_g1_command(line);
            } else if (code === 'G6') {
                command = this._parse_g6_command(line);
            } else if (code === 'G92') {
                command = this._parse_g92_command(line);
            }

            if (!command) {
                continue;
            }

            if (command.type === 'G1') {
                const target_pos_mm = { ...this.current_pos_mm };
                let has_move = false;
                axesXYZ.forEach(axis => {
                    if (axis in command) {
                        target_pos_mm[axis] = command[axis];
                        has_move = true;
                    }
                });

                let extrusion_delta_mm = 0.0;
                if (Number.isFinite(command.E)) {
                    extrusion_delta_mm = this.absolute_extrusion ? command.E - this.last_e : command.E;
                    this.last_e = this.absolute_extrusion ? command.E : this.last_e + command.E;
                }

                if (!has_move && extrusion_delta_mm === 0.0) {
                    continue;
                }

                const start_pos_mm_arr = axesXYZ.map(ax => this.current_pos_mm[ax]);
                const target_pos_mm_arr = axesXYZ.map(ax => target_pos_mm[ax]);
                const distance_mm = norm(subtract(target_pos_mm_arr, start_pos_mm_arr));
                const speed_mm_per_s = command.speed / 60.0;
                const duration_s = (distance_mm > 1e-6 && speed_mm_per_s > 1e-6) ? distance_mm / speed_mm_per_s : 0;
                const num_steps = duration_s > 0 ? Math.ceil(duration_s / this.dt) : 0;

                if (num_steps > 0) {
                    // console.log(`worker: Executing G1 move to ${JSON.stringify(target_pos_mm)} (mm) over ${duration_s.toFixed(2)}s in ${num_steps} time steps.`);
                    const extrusion_per_step = extrusion_delta_mm / num_steps;
                    let final_angles_rad = null;

                    for (let i = 1; i <= num_steps; i++) {
                        await this.pacer.beginStep();
                        const t = i / num_steps;
                        const interp_pos_mm_arr = add(start_pos_mm_arr, scale(subtract(target_pos_mm_arr, start_pos_mm_arr), t));
                        const motor_positions_deg = pos_to_motor_pos_samples_deg(this.anchors_mm, [interp_pos_mm_arr], this.low_axis_max_force, this.use_flex, this.spool_buildup_factor, this.spool_radius_mm, this.spoolParams);
                        const interp_angles_rad = scale(motor_positions_deg[0], Math.PI / 180.0);
                        final_angles_rad = interp_angles_rad;

                        const interpolated_cmd = { type: 'Move' };
                        motorAxes.forEach((axis, idx) => interpolated_cmd[axis] = interp_angles_rad[idx]);

                        if (extrusion_per_step > 0.0) {
                            interpolated_cmd['E'] = extrusion_per_step;
                        }
                        await this.pacer.endStep(interpolated_cmd);
                    }

                    if (final_angles_rad) {
                        this.current_angles_rad = final_angles_rad;
                    }
                } else { // num_steps === 0
                    let target_angles_rad;
                    if (has_move) {
                        const pos_mm = [axesXYZ.map(ax => target_pos_mm[ax])];
                        const motor_positions_deg = pos_to_motor_pos_samples_deg(this.anchors_mm, pos_mm, this.low_axis_max_force, this.use_flex, this.spool_buildup_factor, this.spool_radius_mm, this.spoolParams);
                        target_angles_rad = scale(motor_positions_deg[0], Math.PI / 180.0);
                        this.current_angles_rad = target_angles_rad;
                    } else {
                        target_angles_rad = this.current_angles_rad;
                    }

                    const cmd = { type: 'Move' };
                    motorAxes.forEach((axis, idx) => cmd[axis] = target_angles_rad[idx]);

                    if (extrusion_delta_mm > 0.0) {
                        cmd['E'] = extrusion_delta_mm;
                    }

                    if (has_move || extrusion_delta_mm > 0.0) {
                        await this._emitStep(cmd);
                    }
                }
                this.current_pos_mm = target_pos_mm;

            } else if (command.type === 'G92') {
                if ('E' in command) {
                    this.last_e = command.E;
                }
                if (!axesXYZ.some(axis => axis in command)) {
                    continue;
                }
                const target_pos_mm = { ...this.current_pos_mm };
                axesXYZ.forEach(axis => {
                    if (axis in command) target_pos_mm[axis] = command[axis];
                });
                const pos_mm = [axesXYZ.map(ax => target_pos_mm[ax])];
                const target_angles_rad = scale(pos_to_motor_pos_samples_deg(this.anchors_mm, pos_mm, this.low_axis_max_force, this.use_flex, this.spool_buildup_factor, this.spool_radius_mm, this.spoolParams)[0], Math.PI / 180.0);
                const deltas_rad = subtract(target_angles_rad, this.current_angles_rad);
                this.current_angles_rad = target_angles_rad;
                this.current_pos_mm = target_pos_mm;

                const cmd = { type: 'Add to reference' };
                motorAxes.forEach((axis, idx) => cmd[axis] = deltas_rad[idx]);
                await this._emitStep(cmd);

            } else if (command.type === 'G6') {
                const line_deltas_mm = motorAxes.map(axis => command[axis] || 0);
                const delta_angles_rad = line_deltas_mm.map((delta, i) => delta / this.spool_radius_mm[i]
                    * (this.spoolParams?.U?.[i] ?? 1) * (this.spoolParams?.H?.[i] ?? 1)
                    / (this.spoolParams?.L?.[i] ?? 1));
                const target_angles_rad = add(this.current_angles_rad, delta_angles_rad);
                const line_distance_mm = norm(line_deltas_mm);
                const speed_mm_per_s = (command.speed || 1000.0) / 60.0;
                const duration_s = line_distance_mm / speed_mm_per_s;
                const num_steps = Math.ceil(duration_s / this.dt);

                // console.log(`worker: Executing G6 move with deltas ${line_deltas_mm} (mm) over ${duration_s.toFixed(2)}s in ${num_steps} time steps.`);

                const deltas_rad = subtract(target_angles_rad, this.current_angles_rad);
                if (num_steps > 0) {
                    for (let i = 1; i <= num_steps; i++) {
                        await this.pacer.beginStep();
                        const t = i / num_steps;
                        const interpolated_cmd = { type: 'Move' };
                        const interp_angles = add(this.current_angles_rad, scale(deltas_rad, t));
                        motorAxes.forEach((axis, idx) => interpolated_cmd[axis] = interp_angles[idx]);
                        await this.pacer.endStep(interpolated_cmd);
                    }
                }

                this.current_angles_rad = target_angles_rad;

                const cmd = { type: 'Add to reference' };
                motorAxes.forEach((axis, idx) => cmd[axis] = deltas_rad[idx]);
                await this._emitStep(cmd);
            }
        }
    }

    handleMessage(data) {
        if (data.type === 'set_kinematics_config') {
            this.configure(data.configText);
        }
    }
}

// The worker entry: serves a player over the worker message protocol.
export function serveMoveCommander(scope) {
    serveFirmwarePlayer(scope, new MoveCommander({ sink: workerSink(scope) }), {
        label: 'MoveCommander',
        formatFor: () => FileFormat.GCODE,
    });
}

if (isWorkerScope(globalThis.self)) {
    serveMoveCommander(globalThis.self);
}
