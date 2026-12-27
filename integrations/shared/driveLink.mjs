// ODrives for the headless simulator: the other end of the RRF host build's `--drive-link`
// (RRF/host/can/DriveLink.h) and of `simulation_link` in Klipper (klippy/extras/hangprinter_drives.py).
//
// The firmware sends real CANSimple frames stamped with its own clock. Before answering one, the
// physics is stepped up to that time, so the firmware's control loop is closed through the
// simulated machine exactly as it would be through motors on a bench.
import net from 'node:net';
import { EncoderComponent } from '../../src/js/cable_joints_3d/ecs.js';
import { StepperMotorComponent } from '../../hp-sim-3d/app/hangprinter_stepper_motor.js';
import { EXTRUDER_MM_PER_STEP_RRF, STEP_ANGLE_RAD, MOTOR_AXIS_MAP, computeTicksPerBucket } from '../rrf/rrfFirmwareModel.js';
import { parseCanMotionRow, parseRrfDirectionRow } from '../rrf/rrfCanCsv.js';
import { createMotionProfile, distributeEvenly, distributeWithProfile } from './motionUtils.js';

const GET_ENCODER_ESTIMATES = 0x09, SET_CONTROLLER_MODES = 0x0b, SET_INPUT_POS = 0x0c, SET_INPUT_TORQUE = 0x0e;
const TORQUE_CONTROL = 1, POSITION_CONTROL = 3;
const TURN = 2 * Math.PI;

export class SimulatedDrives {
  // sim: what createHeadlessWorld() returned. onStep(timeS, motion) runs after every physics step.
  // faults: what goes wrong on the bus, as [{ fault, afterS, address, command }]. The last two are
  // optional: a drive's CAN address and an ODrive command number. The faults are
  //   "silent"          the drive neither listens nor answers any more
  //   "undelivered"     one frame is not sent, and the firmware is told so
  //   "lost"            one frame does not reach the drive, and nobody notices
  //   "emergency stop"  M112 arrives while the firmware is talking to a drive. RRF only
  constructor({ world, remote, dt }, { onStep = null, faults = [] } = {}) {
    Object.assign(this, { world, remote, dt, onStep, faults: [...faults] });
    this.ticksPerStep = computeTicksPerBucket(dt);
    this.stepsDone = 0;
    this.commands = 0; // how many frames told a drive to do something
    this.motion = new Map(); // physics step -> Map(drive -> radians, 'E' -> mm)
    this.lastMotionStep = -1;
    this.directions = new Map(); // CAN address -> [{ when, forwards }]
    this.drives = new Map();
    for (const [address, axis] of MOTOR_AXIS_MAP) {
      const entity = [remote.axisToEntity[axis] ?? []].flat()[0];
      if (entity === undefined || !world.getComponent(entity, EncoderComponent)) continue;
      this.drives.set(address, {
        axis, mode: POSITION_CONTROL, torqueNm: 0, angle: 0, // the position setpoint, rad
        encoder: world.getComponent(entity, EncoderComponent),
        motor: world.getComponent(entity, StepperMotorComponent),
      });
    }
  }

  get timeS() { return this.stepsDone * this.dt; }

  advanceTo(ticks) {
    const target = Math.floor(ticks / this.ticksPerStep);
    while (this.stepsDone < target) this.step();
  }

  // Optional controller on the receiving side of the step stream. In the
  // servo's position loop Kp * (target - position), adding velocity/Kp
  // to the target supplies the planned velocity before tracking error builds.
  // Keep the nominal step count separate so this lead never accumulates.
  enableVelocityFeedforward() {
    const allClosed = this.world.getResource?.('closedLoopMotorsEnabled');
    const speedup = this.world.getResource?.('closedLoopServoSpeedup') ?? 1;
    for (const drive of this.drives.values()) {
      const { servoPosGain, servoTorqueConstant, closedLoop } = drive.motor;
      if ((allClosed || closedLoop) && servoTorqueConstant > 0 && servoPosGain > 0 && Number.isFinite(speedup)) {
        drive.leadScale = 1 / (this.dt * servoPosGain * speedup);
      }
    }
    this.leading = new Set();
  }

  step() {
    const turns = this.motion.get(this.stepsDone);
    if (turns || this.leading?.size) {
      this.motion.delete(this.stepsDone);
      const move = { type: 'Move' };
      // Zero velocity on a missing axis or the first idle tick. This is
      // a controller update, not another step or an extrusion event.
      if (this.leading) {
        for (const drive of this.leading) move[drive.axis] = drive.angle;
        this.leading.clear();
      }
      for (const [drive, value] of turns ?? []) {
        if (drive === 'E') move.E = value;
        else {
          drive.angle += value;
          move[drive.axis] = drive.angle;
          if (drive.leadScale && drive.mode === POSITION_CONTROL) {
            move[drive.axis] += value * drive.leadScale;
            this.leading.add(drive);
          }
        }
      }
      this.remote.addCommand(move);
    }
    this.world.update(this.dt);
    this.stepsDone++;
    this.onStep?.(this.timeS, turns);
  }

  // Finish all motion received so far, and let the machine come to rest
  settle(seconds = 0) {
    const steps = Math.round(seconds / this.dt);
    while (this.stepsDone <= this.lastMotionStep || this.leading?.size) this.step();
    for (let i = 0; i < steps; i++) this.step();
  }

  // One line from the firmware. Returns the answer, or null if the line expects none.
  handle(line) {
    const [kind, ...rest] = line.split(' ');
    if (kind === 'C') { this._row(rest.join(' ')); return null; }
    if (kind === 'S') { this._turn(...rest.map(Number)); return null; }
    if (kind !== 'F' && kind !== 'R') throw new Error(`Unknown drive link line: ${line}`);
    if (kind === 'F') this.commands++;
    this.advanceTo(Number(rest[0]));
    const id = parseInt(rest[1], 16), drive = this.drives.get(id >> 5);
    const at = this.faults.findIndex(({ afterS, address, command }) => this.timeS >= afterS
      && (address ?? id >> 5) === id >> 5 && (command ?? id & 31) === (id & 31));
    if (at >= 0) {
      const { fault } = this.faults[at];
      if (fault === 'silent') return '-';
      this.faults.splice(at, 1);
      return fault === 'lost' ? '' : fault;
    }
    if (!drive) return '-';
    return kind === 'R' ? this._read(drive, id & 31) : this._write(drive, id & 31, Buffer.from(rest[2] ?? '', 'hex'));
  }

  _read(drive, command) {
    if (command !== GET_ENCODER_ESTIMATES) return '-';
    this.lastEncoderStep = this.stepsDone;
    const reply = Buffer.alloc(8);
    reply.writeFloatLE(drive.encoder.angle / TURN, 0);
    return reply.toString('hex');
  }

  _write(drive, command, data) {
    if (command === SET_INPUT_TORQUE) {
      drive.torqueNm = data.readFloatLE(0);
      if (drive.mode === TORQUE_CONTROL) this._pull(drive);
    } else if (command === SET_INPUT_POS) {
      drive.angle = data.readFloatLE(0) * TURN;
      if (drive.mode === POSITION_CONTROL) this._hold(drive);
    } else if (command === SET_CONTROLLER_MODES) {
      drive.mode = data.readUInt32LE(0);
      if (drive.mode === TORQUE_CONTROL) this._pull(drive);
      else if (drive.mode === POSITION_CONTROL) this._hold(drive);
      else throw new Error(`Simulated ODrive has no control mode ${drive.mode}`);
    }
    return '';
  }

  _pull({ axis, torqueNm }) { this.remote.addCommand({ type: 'SetTorqueMode', axis, torqueNm }); }

  _hold({ axis, motor, angle }) {
    this.remote.addCommand({ type: 'SetPositionMode', axis });
    motor.commandedAngle = angle;
    motor.deltaAngle = 0;
  }

  // Turn a drive by this many radians in the given physics step, or in the next one if that has passed
  _queue(drive, step, amount) {
    const at = Math.max(step, this.stepsDone);
    const entry = this.motion.get(at) ?? new Map();
    this.motion.set(at, entry.set(drive, (entry.get(drive) ?? 0) + amount));
    this.lastMotionStep = Math.max(this.lastMotionStep, at);
  }

  // Steps from Klipper: how much one drive turned during the time up to `ticks`
  _turn(ticks, address, turns) {
    const drive = this.drives.get(address);
    if (drive) this._queue(drive, Math.ceil(ticks / this.ticksPerStep) - 1, turns * TURN);
  }

  // Moves from ReprapFirmware
  _row(row) {
    const turned = parseRrfDirectionRow(row);
    if (turned) {
      const address = parseInt(turned.driver, 10);
      this.directions.set(address, [...(this.directions.get(address) ?? []), turned]);
      return;
    }
    for (const move of parseCanMotionRow(row)) {
      const drive = move.isExtruder ? 'E' : this.drives.get(move.canAddress);
      if (!drive || move.steps === 0) continue;
      const directions = this.directions.get(move.canAddress) ?? [];
      const forwards = directions.findLast(d => d.when <= move.whenToExecute)?.forwards ?? true;
      const amount = move.steps * (forwards ? 1 : -1) * (move.isExtruder ? EXTRUDER_MM_PER_STEP_RRF : STEP_ANGLE_RAD);
      const setMaxBucket = step => { this.lastMotionStep = Math.max(this.lastMotionStep, step); };
      const add = (step, value) => this._queue(drive, step, value);
      const profile = createMotionProfile(move);
      const common = { startTick: move.whenToExecute, bucketSize: this.ticksPerStep, setMaxBucket };
      if (profile?.totalTicks > 0) {
        distributeWithProfile({ ...common, profile, accumulateNormalized: (step, part) => add(step, amount * part) });
      } else {
        distributeEvenly({ ...common, durationTicks: move.accelTicks + move.steadyTicks + move.decelTicks, totalValue: amount, accumulate: add });
      }
    }
  }
}

// Serve the drives on a Unix socket path. Resolves to the net.Server; errors in the
// simulation reach onError, since the firmware only notices that its connection closed.
export async function serveDriveLink(drives, path, onError = error => { throw error; }) {
  const server = net.createServer(socket => {
    let pending = '';
    socket.setEncoding('latin1');
    socket.on('error', () => {});
    socket.on('data', chunk => {
      pending += chunk;
      let end;
      try {
        while ((end = pending.indexOf('\n')) >= 0) {
          const answer = drives.handle(pending.slice(0, end));
          pending = pending.slice(end + 1);
          if (answer !== null) socket.write(`${answer}\n`);
        }
      } catch (error) {
        socket.destroy();
        onError(error);
      }
    });
  });
  await new Promise((resolve, reject) => { server.once('error', reject); server.listen(path, resolve); });
  return server;
}
