//! Position and torque control, servo dynamics, static friction and encoder observations.

use super::*;
use super::spool::{spool_angle, spool_axis, spool_compose, spool_frame};
use super::stepper::swept;

/// Closed-loop servos integrate their error with this time constant (s): slow
/// enough not to hunt in the soft sag modes of a cable robot, fast enough to
/// pull a loaded motor back to its target within seconds.
const SERVO_INTEGRAL_TIME: f64 = 1.0;
/// The largest voltage vector a field-oriented drive applies, per volt of
/// bus: ODrive limits the modulation depth to 80% of the inscribed circle
/// of space vector modulation, (2/3)·0.8·(√3/2) (`foc.cpp`).
const SERVO_MODULATION: f64 = 0.8 / 1.732_050_807_568_877_2;
/// An ODrive's control period (8 kHz) and the factor its velocity
/// integrator decays by in each period while the current is limited.
const SERVO_TICK: f64 = 125e-6;
const SERVO_INTEGRATOR_DECAY: f64 = 0.99;

/// A closed-loop motor's field-oriented servo drive (`ent::SERVO_*`), with
/// its gains, bandwidth and limits sped up by `opt::SERVO_SPEEDUP`.
/// Motor-side torques (N·m) and speeds (rad/s).
#[derive(Clone, Copy, Debug)]
struct ServoDrive {
    kt: f64,
    gear: f64,
    current: f64,
    resistance: f64,
    inductance: f64,
    poles: f64,
    voltage: f64,
    bandwidth: f64,
    velocity: f64,
    pos_gain: f64,
    vel_gain: f64,
    integrator: f64,
}
impl ServoDrive {
    fn of(e: &Entity, speedup: f64) -> Option<ServoDrive> {
        let kt = e[ent::SERVO_TORQUE_CONSTANT];
        if !(kt.is_finite() && kt > 0.0) {
            return None;
        }
        let or = |x: f64, default: f64| if x.is_nan() { default } else { x.max(0.0) };
        let s = speedup;
        Some(ServoDrive {
            kt,
            gear: or(e[ent::SERVO_GEAR_RATIO], 1.0).max(1e-9),
            current: or(e[ent::SERVO_CURRENT_LIMIT], f64::INFINITY) * s,
            resistance: or(e[ent::SERVO_PHASE_RESISTANCE], 0.0),
            inductance: or(e[ent::SERVO_PHASE_INDUCTANCE], 0.0),
            poles: or(e[ent::SERVO_POLE_PAIRS], 1.0),
            voltage: or(e[ent::SERVO_BUS_VOLTAGE], f64::INFINITY) * s,
            bandwidth: or(e[ent::SERVO_CURRENT_BANDWIDTH], f64::INFINITY) * s,
            velocity: or(e[ent::SERVO_VELOCITY_LIMIT], f64::INFINITY) * s,
            pos_gain: or(e[ent::SERVO_POS_GAIN], 0.0) * s,
            vel_gain: or(e[ent::SERVO_VEL_GAIN], 0.0) * s,
            integrator: or(e[ent::SERVO_VEL_INTEGRATOR_GAIN], 0.0) * s * s,
        })
    }
    /// The least and most torque the drive can make turning at `w`: its
    /// current limit, and the q-axis currents (d = 0) whose voltage
    /// R·i + k_e·w across the resistance and back-EMF, with p·w·L·i across
    /// the inductance, fits within the modulation limit. k_e = k_t/1.5 in
    /// ODrive's amplitude-invariant dq frame. Where no current fits (above
    /// the no-load speed), the drive's voltage brings the nearest current.
    fn bounds(&self, w: f64) -> (f64, f64) {
        let limit = self.current;
        let most = SERVO_MODULATION * self.voltage;
        let back = self.kt / 1.5 * w;
        let reactance = self.poles * w * self.inductance;
        let a = self.resistance * self.resistance + reactance * reactance;
        if !most.is_finite() || a <= 0.0 {
            return (-limit * self.kt, limit * self.kt);
        }
        let b = 2.0 * self.resistance * back;
        let c = back * back - most * most;
        let disc = b * b - 4.0 * a * c;
        let (lo, hi) = if disc < 0.0 {
            let i = -b / (2.0 * a);
            (i, i)
        } else {
            ((-b - disc.sqrt()) / (2.0 * a), (-b + disc.sqrt()) / (2.0 * a))
        };
        ((-limit).clamp(lo, hi) * self.kt, limit.clamp(lo, hi) * self.kt)
    }
    /// The current loop as a first-order lag: the mean, over a step dt, of a
    /// torque approaching a held command from τ0 is (1 − g)·command + g·τ0,
    /// and τ0's weight at the end is `decay`.
    fn lag(&self, dt: f64) -> (f64, f64) {
        let x = self.bandwidth * dt;
        if !x.is_finite() {
            (0.0, 0.0)
        } else if x < 1e-9 {
            (1.0, 1.0)
        } else {
            (-(-x).exp_m1() / x, (-x).exp())
        }
    }
    /// The velocity loop's command: the position loop's velocity, limited,
    /// against the measured velocity, plus the integrator (motor side).
    fn velocity_command(&self, error: f64) -> f64 {
        (self.pos_gain * self.gear * error).clamp(-self.velocity, self.velocity)
    }
}
/// A closed-loop motor's servo drive torque limits (N·m at the spool) with
/// the spool turning at `speed` (rad/s), sped up by `speedup`: its current
/// limit, and above that the bus voltage. None without a servo drive.
pub fn servo_torque_limits(e: &Entity, speedup: f64, speed: f64) -> Option<(f64, f64)> {
    ServoDrive::of(e, speedup).map(|s| {
        let (lo, hi) = s.bounds(s.gear * speed);
        (s.gear * lo, s.gear * hi)
    })
}
/// A servo drive in torque mode: the requested spool torque at the motor,
/// held within the velocity limit (ODrive's torque-mode velocity limit,
/// vel_gain·(±limit − w)) and the current and voltage limits. Returns the
/// motor torque and, where the velocity limit holds it, its damping
/// (N·m·s/rad at the motor, per spool rad/s ÷ gear).
fn servo_torque_command(s: &ServoDrive, target: f64, omega: f64) -> (f64, f64) {
    let w = s.gear * omega;
    let wanted = target / s.gear;
    let (slow, fast) = if s.velocity.is_finite() {
        (s.vel_gain * (-s.velocity - w), s.vel_gain * (s.velocity - w))
    } else {
        (f64::NEG_INFINITY, f64::INFINITY)
    };
    let (lo, hi) = s.bounds(w);
    let held = wanted.clamp(slow, fast);
    let command = held.clamp(lo, hi);
    let damper = if held != wanted && command == held { s.vel_gain } else { 0.0 };
    (command, damper)
}
/// The speed (rad/s) at which a rotor held by its static friction creeps
/// when loaded to its breakaway torque.
const STICK_CREEP: f64 = 1e-9;

// Starting conditions for testing the open-loop drive after the cable solve.
pub(super) struct OpenLoopTrial {
    id: usize,
    // The rotor's phase against the field when the step starts, and how far
    // the field turns during the step.
    phase: f64,
    shift: f64,
    limit: f64,
    inertia: f64,
    // Torque needed to stop without cable load, and static friction limit.
    sticking: Option<(f64, f64)>,
    // Windings driven by a voltage-limited chopper, with the rotor angle,
    // field start and phase currents the step starts from.
    windings: Option<(Windings, f64, f64, (f64, f64))>,
}

// A position motor's state when the last step ended: its target and rotor
// angle and, for windings, its phase currents (NaN: none).
#[derive(Clone, Copy)]
pub(super) struct FieldStart {
    pub(super) target: f64,
    pub(super) angle: f64,
}
pub(super) const NO_FIELD: FieldStart = FieldStart { target: f64::NAN, angle: f64::NAN };

impl PhysicsWorld {
    pub(super) fn check_open_loop(&mut self, dt: f64) -> bool {
        let mut retry = false;
        for trial in &self.open_loop {
            let OpenLoopTrial { id, phase, shift, limit, inertia, sticking, windings } = *trial;
            let e = &self.entities[id];
            let (orientation, _, _) = spool_frame(&self.entities, id);
            let speed = dot(v(e, ent::ANGULAR_VELOCITY), spool_axis(e, orientation));
            // The windings over the rotor's actual path, and the currents the
            // step ends with.
            let actual = windings.map(|(w, angle, start, current)| {
                drive(&w, current, angle, speed * dt, start, start + shift, dt)
            });
            if let Some(d) = actual {
                self.end_currents.push((id, d.current));
            }
            if let Some((stop, breakaway)) = sticking {
                // A trial that held the shaft tells us what the cable actually
                // pulled at rest. Use that load to estimate sliding friction.
                let load = e[ent::CABLE_LOAD_TORQUE];
                if (stop - load).abs() > breakaway {
                    self.breakaway_loads.push((id, load));
                    retry = true;
                    continue;
                }
            }
            if limit == 0.0 || self.saturated.iter().any(|s| s.0 == id) {
                continue;
            }
            // With a fixed command the field releases mean torque × sweep.
            // End-speed integration dissipates ½I(Δω)². Check the drive work
            // alone so a falling load can still accelerate the rotor. A
            // turning field is averaged over the phase the rotor sweeps
            // against it.
            // Windings are checked the same way against their mean torque
            // over the actual path.
            let sweep = speed * dt;
            let (mean, limit, damping) = match actual {
                Some(d) => (d.mean, d.bound, 0.0),
                None => (swept(limit, e[ent::POLE_PAIRS], phase, sweep - shift).0, limit, e[ent::MOTOR_DAMPING]),
            };
            let loss = 0.5 * inertia * (speed - e[ent::START_SPEED]).powi(2);
            if (e[ent::DRIVE_TORQUE] - mean) * sweep > loss + 1e-14 && !self.conservative.contains(&id) {
                self.conservative.push(id);
                retry = true;
                continue;
            }
            // Only the electromagnetic part is limited by holding torque.
            let field = e[ent::DRIVE_TORQUE] + damping * speed;
            if field.abs() > limit {
                self.saturated.push((id, limit.copysign(field)));
                retry = true;
            }
        }
        retry
    }

    fn reaction(&mut self, id: usize, axis: V, value: f64, dt: f64, rotation: bool, rotor: f64) {
        let parent = self.entities[id][ent::PARENT];
        if parent < 0.0 || value.abs() <= 1e-12 {
            return;
        }
        let body = parent as usize;
        let moi = self.aggregate_inertia(body);
        if rotation {
            let inertia = axis_inertia(&moi, q(&moi, ent::ORIENTATION), axis);
            if self.entities[body][ent::HAS_ORIENTATION] != 0.0 && inertia > 1e-12 && rotor > 1e-12 {
                let orient = qnorm(mul(
                    axis_angle(axis, -value * (rotor / inertia)),
                    q(&self.entities[body], ent::ORIENTATION),
                ));
                put_q(&mut self.entities[body], ent::ORIENTATION, orient);
            }
        } else if has(&self.entities[body], OMEGA) {
            let omega = add(
                v(&self.entities[body], ent::ANGULAR_VELOCITY),
                world_inverse(&moi, scale(axis, -value * dt)),
            );
            put_v(&mut self.entities[body], ent::ANGULAR_VELOCITY, omega);
        }
    }
    fn servo_speedup(&self) -> f64 {
        let s = self.options[opt::SERVO_SPEEDUP];
        if s.is_nan() { 1.0 } else { s.max(1.0) }
    }
    pub(super) fn motors(&mut self, dt: f64, torque_mode: bool) {
        let speedup = self.servo_speedup();
        for id in 0..self.entities.len() {
            if !torque_mode {
                self.entities[id][ent::SERVO_PRESCRIBED] = 0.0;
            }
            let e = &self.entities[id];
            if !has(e, MOTOR)
                || !has(e, SPOOL)
                || !has(e, OMEGA)
                || !has(e, INERTIA)
                || e[ent::HAS_ORIENTATION] == 0.0
                || (e[ent::TORQUE_MODE] != 0.0) != torque_mode
            {
                continue;
            }
            let e = *e;
            let (orientation, reference, local) = spool_frame(&self.entities, id);
            let angle = spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL));
            let axis = spool_axis(&e, orientation);
            let omega = dot(v(&e, ent::ANGULAR_VELOCITY), axis);
            let inertia = axis_inertia(&e, orientation, axis);
            let closed = e[ent::CLOSED_LOOP] != 0.0 || self.options[opt::ALL_CLOSED_LOOP] != 0.0;
            if inertia <= if torque_mode { 0.0 } else { 1e-12 } {
                continue;
            }
            let valid_dt = dt.is_finite() && dt > 0.0;
            let target = e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE];
            let perfect = closed && speedup == f64::INFINITY;
            let servo_drive = if closed && !perfect { ServoDrive::of(&e, speedup) } else { None };
            if perfect && !torque_mode {
                // Perfect tracking: the rotor turns to its target through the
                // step at an even rate, and the cable solve cannot turn it
                // (`ent::SERVO_PRESCRIBED`, as a torque-mode rotor). Its drive
                // torque is what that takes (`servo_states`).
                let turn = if valid_dt { (target - unwrap(target, angle)) / dt } else { 0.0 };
                let next = add(v(&e, ent::ANGULAR_VELOCITY), scale(axis, turn - omega));
                let m = &mut self.entities[id];
                put_v(m, ent::ANGULAR_VELOCITY, next);
                m[ent::SERVO_PRESCRIBED] = 1.0;
                m[ent::SERVO_ENGAGED] = 0.0;
                m[ent::START_SPEED] = omega;
                m[ent::MOTOR_STIFFNESS] = 0.0;
                m[ent::PASSIVE_DAMPING_DT2] = 0.0;
                m[ent::DRIVE_STIFFNESS] = 0.0;
                if valid_dt {
                    self.reaction(id, axis, inertia * (turn - omega) / dt, dt, false, inertia);
                }
                if e[ent::PARENT] >= 0.0 {
                    let new = spool_compose(reference, v(&e, ent::SPOOL_AXIS_LOCAL), angle + dot(next, axis) * dt);
                    put_q(&mut self.entities[id], ent::LOCAL_ORIENTATION, new);
                    let orient = qnorm(mul(q(&self.entities[e[ent::PARENT] as usize], ent::ORIENTATION), new));
                    put_q(&mut self.entities[id], ent::ORIENTATION, orient);
                }
                continue;
            }
            // The driver issues its steps through the step, not all at its
            // start: the field turns at an even rate from last step's target
            // to this one. Without one (a new world, a motor leaving torque
            // mode, a rotor the host has moved) it is at this one throughout.
            let last = match self.field_starts.get(id) {
                Some(&f) if valid_dt && f.target.is_finite() && f.angle == angle => f,
                _ => FieldStart { target, ..NO_FIELD },
            };
            let start = last.target;
            let housing = if e[ent::PARENT] >= 0.0 {
                let moi = self.aggregate_inertia(e[ent::PARENT] as usize);
                dot(axis, world_inverse(&moi, axis)).max(0.0)
            } else {
                0.0
            };
            // Angle per torque over one step for the rotor against its housing.
            let compliance = dt * dt * (1.0 / inertia + housing);
            // Passive rotor losses (M4–M6) act in every mode; only the drive
            // differs. Absent attributes are NaN and take these defaults.
            let or = |x: f64, default: f64| if x.is_nan() { default } else { x };
            let windage = or(e[ent::WINDAGE], e[ent::MOTOR_DAMPING] * 1e-3);
            let coulomb = or(e[ent::COULOMB_FRICTION], 0.002 * e[ent::HOLDING_TORQUE]);
            let stiction = or(e[ent::STICTION_TORQUE], 0.003 * e[ent::HOLDING_TORQUE]);
            let stribeck = or(e[ent::STICTION_SPEED], 1.0);
            let (cog, periods) = (or(e[ent::COGGING_TORQUE], 0.01 * e[ent::HOLDING_TORQUE]), or(e[ent::COGGING_PERIODS], e[ent::POLE_PAIRS]));
            // The drive's torque k_t·I and, in position modes, its stiffness
            // ∂τ/∂θ, which the spool's step and the cable solve both treat
            // implicitly. The servo's current limit is applied below.
            let mut trial_windings = None;
            // A servo drive's velocity limit in torque mode, as a damper (N·m·s/rad at the spool).
            let mut limiting = 0.0;
            let (drive, stiffness) = if torque_mode {
                self.entities[id][ent::SERVO_ENGAGED] = 0.0;
                if perfect {
                    (e[ent::TARGET_TORQUE], 0.0)
                } else if let Some(s) = servo_drive {
                    let (command, damper) = servo_torque_command(&s, e[ent::TARGET_TORQUE], omega);
                    let (g, _) = s.lag(dt);
                    let held = if e[ent::SERVO_TORQUE].is_finite() { e[ent::SERVO_TORQUE] } else { 0.0 };
                    limiting = s.gear * s.gear * (1.0 - g) * damper;
                    (s.gear * ((1.0 - g) * command + g * held), 0.0)
                } else {
                    // Back-EMF: the current, and so the torque, falls with speed.
                    let speed = e[ent::MAX_SPEED].max(1e-6);
                    let droop = (1.0 - omega.abs() / speed).clamp(0.0, 1.0);
                    (e[ent::TARGET_TORQUE] * droop - (e[ent::HOLDING_TORQUE] / speed) * omega, 0.0)
                }
            } else if let Some(s) = servo_drive {
                self.servo_drive(id, &s, target, angle, omega, dt)
            } else if closed {
                self.servo(id, target, angle, inertia, dt)
            } else {
                self.entities[id][ent::SERVO_ENGAGED] = 0.0;
                // Open loop: the rotor sits in a detent of the stator field and
                // skips to the next one when pulled past its holding torque.
                // The detent torque is averaged over the electrical phase the
                // rotor sweeps against the turning field this step: sampled
                // once per step, a slipping rotor would alias the field into a
                // net drive and spin away, and a field jumped to its end would
                // pull a fast rotor back by the steps it takes during the step.
                let sweep = if valid_dt { omega * dt - (target - start) } else { 0.0 };
                let limit = e[ent::HOLDING_TORQUE].max(0.0) * self.options[opt::OPEN_LOOP_TORQUE_SCALE].max(0.0);
                let poles = e[ent::POLE_PAIRS];
                let phase = wrap(angle - start);
                // Windings on a voltage-limited driver replace the ideal
                // current source and the damping that stood in for back-EMF.
                let windings = if valid_dt { self.windings(id, limit) } else { None };
                let predicted = windings.map(|w| {
                    // The windings' currents are state (and so in checkpoints):
                    // they do not jump when the host moves the rotor.
                    let stored = (e[ent::WINDING_CURRENT], e[ent::WINDING_CURRENT + 1]);
                    let current = if stored.0.is_finite() && stored.1.is_finite() { stored } else { w.commanded(start) };
                    (w, current, drive(&w, current, angle, omega * dt, start, target, dt))
                });
                let (field, k) = if let Some(&(_, bounded)) = self.saturated.iter().find(|s| s.0 == id) {
                    (bounded, 0.0)
                } else if let Some((w, current, d)) = predicted {
                    if self.conservative.contains(&id) {
                        // As below, with the field the currents make now.
                        let k = 0.5 * d.bound * poles.abs();
                        let p = w.poles * angle;
                        (w.kt * (current.1 * cos(p) - current.0 * sin(p)) - k * sweep, k)
                    } else {
                        (d.mean, d.stiffness)
                    }
                } else if self.conservative.contains(&id) {
                    // |dτ/dθ| ≤ limit·p, so the exact mean over any sweep s
                    // differs from the initial torque by at most limit·p·|s|/2.
                    // The resulting work cannot exceed the field energy released.
                    let k = 0.5 * limit * poles.abs();
                    (-limit * sin(poles * phase) - k * sweep, k)
                } else {
                    // Linearize the midpoint phase: it moves half as far
                    // as the endpoint. Keep the predicted sinc factor fixed.
                    let (mean, slope) = swept(limit, poles, phase, sweep);
                    (mean, 0.5 * slope)
                };
                if let Some((w, current, _)) = predicted {
                    trial_windings = Some((w, angle, start, current));
                    (field, k)
                } else {
                    // Damping must oppose the accepted speed even on a reversal.
                    let damping = if valid_dt { e[ent::MOTOR_DAMPING] / dt } else { 0.0 };
                    (field - e[ent::MOTOR_DAMPING] * omega, k + damping)
                }
            };
            let (delta, drive) = if torque_mode {
                self.entities[id][ent::DRIVE_TORQUE] = drive;
                let drive = drive - cog * sin(periods * angle);
                // The cable, velocity limit and windage are implicit in the
                // end speed. Freeze only the Stribeck magnitude, never the
                // sign of the drag: its work must be non-positive even if
                // the motor stops or the load reverses it within one step.
                let stiffness = e[ent::CABLE_LOAD_STIFFNESS].max(0.0);
                let damping = if stiffness > 0.0 { e[ent::CABLE_LOAD_DAMPING] } else { 0.0 };
                let torque = drive + e[ent::CABLE_LOAD_TORQUE] + (damping + limiting) * omega;
                let drag = windage * omega.abs();
                let effective = inertia + dt * (damping + limiting + drag + dt * stiffness);
                let free = (inertia * omega + dt * torque) / effective;
                let dry = coulomb + if stribeck > 0.0 { stiction * (-omega.abs() / stribeck).exp() } else { 0.0 };
                // Solve x + (dt/effective) dry x/(x + eps) = |free|.
                // Use the conjugate root near rest to avoid cancellation.
                let eps = 1e-3;
                let b = eps + dt * dry / effective - free.abs();
                let root = (b * b + 4.0 * eps * free.abs()).sqrt();
                let speed = if b > 0.0 { 2.0 * eps * free.abs() / (root + b) } else { (root - b) * 0.5 };
                let end = speed.copysign(free);
                let delta = end - omega;
                let drive = drive - (drag + dry / (speed + eps)) * end - limiting * delta;
                if let Some(s) = servo_drive {
                    // The current the step ends with, and the drive's mean torque.
                    let (command, _) = servo_torque_command(&s, e[ent::TARGET_TORQUE], omega + delta);
                    let (g, decay) = s.lag(dt);
                    let m = &mut self.entities[id];
                    let held = if m[ent::SERVO_TORQUE].is_finite() { m[ent::SERVO_TORQUE] } else { 0.0 };
                    m[ent::DRIVE_TORQUE] = s.gear * ((1.0 - g) * command + g * held);
                    m[ent::SERVO_TORQUE] = command + (held - command) * decay;
                }
                (delta, drive)
            } else {
                // Linearly implicit Euler on the rotor's angle relative to its
                // housing: the cable solve sees the same stiffness (see
                // `constraints`), so steady torque balance is exact, and a stiff
                // motor stays stable even when its housing is a light body.
                // The losses are a damper c whose c/dt joins the stiffness: they
                // are −c·ω at the new speed, in this step and in the cable solve,
                // so they never drive the rotor. c is their law's secant at the
                // speed the rotor ends the step with, given last step's cable
                // torque (`ent::CABLE_LOAD_TORQUE`), or a stiff damper while they can hold it
                // (stiction).
                let sweep = if valid_dt { omega * dt } else { 0.0 };
                let (cogging, _) = swept(cog, periods, angle, sweep);
                let measured = self.breakaway_loads.iter().find(|s| s.0 == id);
                let load = measured.map_or(e[ent::CABLE_LOAD_TORQUE], |s| s.1);
                let losses = |drive: f64, k: f64| {
                    if !valid_dt {
                        return 0.0;
                    }
                    let reach = compliance / (1.0 + k * compliance);
                    let free = omega + reach * (drive + cogging + load) / dt;
                    damper(windage * omega.abs(), coulomb, stiction, stribeck, free, reach / dt)
                };
                let mut c = losses(drive, stiffness);
                let (drive, stiffness) = if closed {
                    // The current limit applies to the drive torque at the end
                    // of the step, with the losses, cogging and the cable's
                    // torque. Then the rotor's velocity change is continuous
                    // where the limit engages: a strong servo (stiffness ·
                    // compliance ≳ 4, e.g. 1 Nm at 2 ms) testing its command
                    // instead jumps across its linear band in one step and
                    // limit-cycles between the two current limits.
                    // A servo drive's limits (`servo_drive`), or the holding torque.
                    let limit = e[ent::HOLDING_TORQUE].max(0.0);
                    let (lo, hi) = if servo_drive.is_some() {
                        (self.entities[id][ent::SERVO_DRIVE_MIN], self.entities[id][ent::SERVO_DRIVE_MAX])
                    } else {
                        (-limit, limit)
                    };
                    (self.entities[id][ent::SERVO_DRIVE_MIN], self.entities[id][ent::SERVO_DRIVE_MAX]) = (lo, hi);
                    let k = stiffness + if valid_dt { c / dt } else { 0.0 };
                    let end = drive
                        - stiffness * compliance * (drive + cogging - c * omega + e[ent::CABLE_LOAD_TORQUE])
                            / (1.0 + k * compliance);
                    let forced = self.saturated.iter().find(|s| s.0 == id).map(|s| s.1);
                    let saturated = forced.is_some() || end < lo || end > hi;
                    let end = forced.unwrap_or(end).clamp(lo, hi);
                    // Integrate only while the current is not limited (anti-windup).
                    // A servo drive's integrator follows the step (`servo_states`).
                    if !saturated && valid_dt && servo_drive.is_none() {
                        let e = &mut self.entities[id];
                        let ki = limit * e[ent::POLE_PAIRS] / SERVO_INTEGRAL_TIME;
                        e[ent::SERVO_INTEGRAL_TORQUE] = (e[ent::SERVO_INTEGRAL_TORQUE] + ki * e[ent::SERVO_ERROR] * dt).clamp(-limit, limit);
                    }
                    if saturated {
                        c = losses(end, 0.0);
                        (end, 0.0)
                    } else {
                        (drive, stiffness)
                    }
                } else {
                    (drive, stiffness)
                };
                if !closed && valid_dt {
                    let breakaway = (coulomb + stiction).max(0.0);
                    let sticking = if measured.is_none() && breakaway > 0.0 && c == breakaway / STICK_CREEP {
                        let at_rest = drive + stiffness * sweep - cog * sin(periods * angle);
                        Some((-omega * dt / compliance - at_rest, breakaway))
                    } else {
                        None
                    };
                    self.open_loop.push(OpenLoopTrial {
                        id, inertia, sticking,
                        phase: wrap(angle - start),
                        shift: target - start,
                        limit: e[ent::HOLDING_TORQUE].max(0.0) * self.options[opt::OPEN_LOOP_TORQUE_SCALE].max(0.0),
                        windings: trial_windings,
                    });
                }
                let passive = if valid_dt { c / dt } else { 0.0 };
                let stiffness = if valid_dt { stiffness + passive } else { 0.0 };
                let e = &mut self.entities[id];
                e[ent::MOTOR_STIFFNESS] = stiffness;
                // Passive angular damping persists when the drive saturates.
                e[ent::PASSIVE_DAMPING_DT2] = passive * dt * dt;
                // The drive's torque at the end of the step is read back after
                // the solve (`ent::DRIVE_TORQUE`, see `readback`).
                e[ent::DRIVE_TORQUE] = drive;
                e[ent::DRIVE_STIFFNESS] = if valid_dt { stiffness - passive } else { 0.0 };
                e[ent::START_SPEED] = omega;
                // Cogging is its mean over the angle the rotor will sweep this
                // step, the cable's torque included (a fixed point), and has no
                // tangent: then its work is its potential's change (with
                // θ += ω_end·dt a free rotor's step loses ½I·Δω², never gains),
                // and a rotor held by the cable feels it at its angle.
                // Where the fixed point does not settle (strong, fine cogging
                // on a light rotor), bisection finds it: the mean is within
                // ±cog, so base ± cog brackets it.
                let effective = inertia * (1.0 + stiffness * compliance);
                let base = drive - c * omega;
                let residual = |torque: f64| {
                    let sweep = (omega + (torque + e[ent::CABLE_LOAD_TORQUE]) * dt / effective) * dt;
                    base + swept(cog, periods, angle, sweep).0 - torque
                };
                let tolerance = 1e-15 * cog.abs();
                let mut torque = base + cogging;
                let mut settled = false;
                for _ in 0..8 {
                    let step = residual(torque);
                    torque += step;
                    settled = step.abs() <= tolerance;
                    if settled {
                        break;
                    }
                }
                if !settled {
                    let (mut lo, mut hi) = (base - cog.abs(), base + cog.abs());
                    while hi - lo > tolerance {
                        torque = 0.5 * (lo + hi);
                        if torque <= lo || torque >= hi {
                            break;
                        }
                        if residual(torque) > 0.0 {
                            lo = torque;
                        } else {
                            hi = torque;
                        }
                    }
                }
                (torque * dt / effective, torque)
            };
            let next = add(v(&self.entities[id], ent::ANGULAR_VELOCITY), scale(axis, delta));
            put_v(&mut self.entities[id], ent::ANGULAR_VELOCITY, next);
            // The housing on a moving body takes the torque the rotor received.
            let applied = if torque_mode || !valid_dt { drive } else { delta * inertia / dt };
            self.reaction(id, axis, applied, dt, false, inertia);
            if e[ent::PARENT] >= 0.0 {
                let new = spool_compose(reference, v(&e, ent::SPOOL_AXIS_LOCAL), angle + dot(next, axis) * dt);
                put_q(&mut self.entities[id], ent::LOCAL_ORIENTATION, new);
                let orient = qnorm(mul(q(&self.entities[e[ent::PARENT] as usize], ent::ORIENTATION), new));
                put_q(&mut self.entities[id], ent::ORIENTATION, orient);
            }
        }
    }
    /// An open-loop motor's windings and driver, making `holding` at its
    /// chopper current, or None for an ideal current source.
    fn windings(&self, id: usize, holding: f64) -> Option<Windings> {
        let e = &self.entities[id];
        Windings::of(holding, e[ent::POLE_PAIRS], e[ent::DRIVE_CURRENT], e[ent::PHASE_RESISTANCE], e[ent::PHASE_INDUCTANCE], e[ent::SUPPLY_VOLTAGE])
            .map(|w| w.with_core_loss(e[ent::CORE_LOSS_RESISTANCE]))
    }
    /// A closed-loop stepper: a current-limited PID servo on the multi-turn
    /// encoder angle, tuned from the motor itself. Full current (the holding
    /// torque) is reached about one electrical radian off target, the rotor
    /// alone is critically damped, and the integrator pulls a loaded motor back
    /// to target. Overpowered, it yields and later returns: it never loses
    /// steps. Returns the commanded torque and its stiffness ∂τ/∂θ; `motors`
    /// limits the current and advances the integrator.
    fn servo(&mut self, id: usize, target: f64, angle: f64, inertia: f64, dt: f64) -> (f64, f64) {
        let measured = self.servo_measure(id, target, angle);
        let e = &mut self.entities[id];
        let error = target - measured;
        let kp = e[ent::HOLDING_TORQUE].max(0.0) * e[ent::POLE_PAIRS];
        let kd = 2.0 * (kp * inertia).sqrt();
        let valid_dt = dt.is_finite() && dt > 0.0;
        let rate = if valid_dt { (error - e[ent::SERVO_ERROR]) / dt } else { 0.0 };
        let command = kp * error + e[ent::SERVO_INTEGRAL_TORQUE] + kd * rate;
        e[ent::SERVO_ERROR] = error;
        (command, if valid_dt { kp + kd / dt } else { 0.0 })
    }
    /// A closed-loop motor's measured angle: its multi-turn encoder, or its
    /// rotor's angle nearest the target.
    fn servo_measure(&mut self, id: usize, target: f64, angle: f64) -> f64 {
        let encoded = self.entities[id][ent::HAS_ENCODER] != 0.0 && self.entities[id][ent::ENCODER_ANGLE].is_finite();
        if self.entities[id][ent::SERVO_ENGAGED] == 0.0 {
            // Engaging calibrates the encoder to the step position the rotor
            // holds, to the nearest electrical cycle, then tracks it multi-turn.
            let e = &mut self.entities[id];
            let cycle = TAU / (e[ent::POLE_PAIRS] + 0.5).floor().abs().max(1.0);
            e[ent::MISSED_STEP_ENCODER_OFFSET] = if encoded { ((e[ent::ENCODER_ANGLE] - target) / cycle + 0.5).floor() * cycle } else { 0.0 };
            e[ent::SERVO_INTEGRAL_TORQUE] = 0.0;
            e[ent::SERVO_ERROR] = 0.0;
            e[ent::SERVO_ENGAGED] = 1.0;
        }
        let e = &self.entities[id];
        if encoded { e[ent::ENCODER_ANGLE] - e[ent::MISSED_STEP_ENCODER_OFFSET] } else { unwrap(target, angle) }
    }
    /// A closed-loop motor on a servo drive, in position mode: the position
    /// loop's velocity (P, limited) drives the velocity loop (PI) whose torque
    /// the current loop follows with a lag. As an ODrive taking step and
    /// direction, without feedforward. Returns its mean torque over the step
    /// (at the spool) with the rotor keeping its speed, and its stiffness
    /// ∂τ/∂θ for the step's end angle, whose speed changes by its change
    /// over dt; records its limits for `motors`.
    fn servo_drive(&mut self, id: usize, s: &ServoDrive, target: f64, angle: f64, omega: f64, dt: f64) -> (f64, f64) {
        let measured = self.servo_measure(id, target, angle);
        let e = &mut self.entities[id];
        let error = target - measured;
        e[ent::SERVO_ERROR] = error;
        let held = if e[ent::SERVO_TORQUE].is_finite() { e[ent::SERVO_TORQUE] } else { 0.0 };
        let (lo, hi) = s.bounds(s.gear * omega);
        let valid_dt = dt.is_finite() && dt > 0.0;
        let (g, _) = if valid_dt { s.lag(dt) } else { (1.0, 1.0) };
        let mean = |torque: f64| s.gear * ((1.0 - g) * torque + g * held);
        (e[ent::SERVO_DRIVE_MIN], e[ent::SERVO_DRIVE_MAX]) = (mean(lo), mean(hi));
        if !valid_dt {
            return (mean(held), 0.0);
        }
        // Linearized about the rotor keeping its speed through the step,
        // as `motors` integrates it: the stiffness takes the rest.
        // The integrator integrates over the step (backward Euler, as the
        // drive's own much shorter period): it joins the velocity gain.
        let coasting = error - omega * dt;
        let tracking = (s.pos_gain * s.gear * coasting).abs() <= s.velocity;
        let gain = s.vel_gain + s.integrator * dt;
        let command = gain * (s.velocity_command(coasting) - s.gear * omega) + e[ent::SERVO_INTEGRAL_TORQUE];
        let stiffness = s.gear * s.gear * (1.0 - g) * gain * (if tracking { s.pos_gain } else { 0.0 } + 1.0 / dt);
        (mean(command), stiffness)
    }
    /// After a step: a servo drive's current and velocity integrator follow
    /// the rotor's end state (ODrive's integrator decays while the current
    /// is limited), and a perfect servo reports the torque it took.
    pub(super) fn servo_states(&mut self, dt: f64) {
        if !(dt.is_finite() && dt > 0.0) {
            return;
        }
        let speedup = self.servo_speedup();
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if !has(e, MOTOR) || !has(e, SPOOL) || !has(e, OMEGA) || !has(e, INERTIA)
                || e[ent::HAS_ORIENTATION] == 0.0 || e[ent::TORQUE_MODE] != 0.0
                || !(e[ent::CLOSED_LOOP] != 0.0 || self.options[opt::ALL_CLOSED_LOOP] != 0.0)
            {
                continue;
            }
            let e = *e;
            let (orientation, reference, local) = spool_frame(&self.entities, id);
            let axis = spool_axis(&e, orientation);
            let omega = dot(v(&e, ent::ANGULAR_VELOCITY), axis);
            if e[ent::SERVO_PRESCRIBED] != 0.0 {
                let inertia = axis_inertia(&e, orientation, axis);
                self.entities[id][ent::DRIVE_TORQUE] = inertia * (omega - e[ent::START_SPEED]) / dt - e[ent::CABLE_LOAD_TORQUE];
                continue;
            }
            let Some(s) = ServoDrive::of(&e, speedup) else { continue };
            if e[ent::SERVO_ENGAGED] == 0.0 {
                continue;
            }
            let target = e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE];
            let angle = spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL));
            let encoded = e[ent::HAS_ENCODER] != 0.0 && e[ent::ENCODER_ANGLE].is_finite();
            let measured = if encoded { e[ent::ENCODER_ANGLE] - e[ent::MISSED_STEP_ENCODER_OFFSET] } else { unwrap(target, angle) };
            let slip = s.velocity_command(target - measured) - s.gear * omega;
            let command = (s.vel_gain + s.integrator * dt) * slip + e[ent::SERVO_INTEGRAL_TORQUE];
            let (lo, hi) = s.bounds(s.gear * omega);
            let limited = command.abs() > s.current * s.kt;
            let command = command.clamp(lo, hi);
            let (_, decay) = s.lag(dt);
            let m = &mut self.entities[id];
            let held = if m[ent::SERVO_TORQUE].is_finite() { m[ent::SERVO_TORQUE] } else { 0.0 };
            m[ent::SERVO_TORQUE] = command + (held - command) * decay;
            m[ent::SERVO_INTEGRAL_TORQUE] = if limited {
                m[ent::SERVO_INTEGRAL_TORQUE] * SERVO_INTEGRATOR_DECAY.powf(dt / SERVO_TICK)
            } else {
                m[ent::SERVO_INTEGRAL_TORQUE] + s.integrator * dt * slip
            };
        }
    }
    /// A position motor's drive torque at the end of the step (`ent::DRIVE_TORQUE`):
    /// evaluate its linear law at the accepted end angle.
    pub(super) fn readback(&mut self, dt: f64) {
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if !has(e, MOTOR) || e[ent::TORQUE_MODE] != 0.0 || e[ent::DRIVE_STIFFNESS] == 0.0 {
                continue;
            }
            let (orientation, _, _) = spool_frame(&self.entities, id);
            let omega = dot(v(e, ent::ANGULAR_VELOCITY), spool_axis(e, orientation));

            let e = &mut self.entities[id];
            e[ent::DRIVE_TORQUE] -= e[ent::DRIVE_STIFFNESS] * (omega - e[ent::START_SPEED]) * dt;
        }
    }
    pub(super) fn encoders(&mut self) {
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if e[ent::HAS_ORIENTATION] == 0.0 || e[ent::HAS_ENCODER] == 0.0 {
                continue;
            }
            let e = *e;
            let (axis, angle) = if has(&e, SPOOL) {
                let (orientation, reference, local) = spool_frame(&self.entities, id);
                (
                    spool_axis(&e, orientation),
                    spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL)),
                )
            } else {
                let mut axis = v(&e, ent::ENCODER_AXIS);
                if dot(axis, axis) <= 1e-12 {
                    axis = v(&self.options, opt::DEFAULT_PLANE_NORMAL);
                }
                axis = norm(axis);
                (
                    axis,
                    orientation_angle(
                        world_quat(&self.entities, id).unwrap_or(q(&e, ent::ORIENTATION)),
                        axis,
                        1e-12,
                    ),
                )
            };
            // Like a fast-sampled encoder: follow the shaft pose turn by turn.
            if angle.is_finite() {
                self.entities[id][ent::ENCODER_ANGLE] = unwrap(e[ent::ENCODER_ANGLE], angle);
                put_v(&mut self.entities[id], ent::ENCODER_AXIS, axis);
            }
        }
    }
    pub(super) fn diagnostics(&mut self) {
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if !has(e, MOTOR) || !has(e, SPOOL) {
                continue;
            }
            let e = *e;
            // MISSED_STEPS counts slips (electrical cycles the rotor fell into
            // another detent, in either direction); CURRENT_MISSED_STEPS is the
            // signed net offset.
            let old = if e[ent::MISSED_STEPS].is_finite() {
                (e[ent::MISSED_STEPS] + 0.5).floor().max(0.0)
            } else {
                0.0
            };
            // Torque mode and closed-loop servos do not lose steps.
            if e[ent::TORQUE_MODE] != 0.0 || e[ent::CLOSED_LOOP] != 0.0 || self.options[opt::ALL_CLOSED_LOOP] != 0.0 {
                self.entities[id][ent::CURRENT_MISSED_STEPS] = 0.0;
                self.entities[id][ent::MISSED_STEPS] = old;
                continue;
            }
            let target = e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE];
            let measured = if e[ent::HAS_ENCODER] != 0.0 && e[ent::ENCODER_ANGLE].is_finite() {
                if !e[ent::MISSED_STEP_ENCODER_OFFSET].is_finite() {
                    self.entities[id][ent::MISSED_STEP_ENCODER_OFFSET] = ((e[ent::ENCODER_ANGLE] - target) / TAU + 0.5).floor() * TAU;
                }
                e[ent::ENCODER_ANGLE] - self.entities[id][ent::MISSED_STEP_ENCODER_OFFSET]
            } else {
                let (_, reference, local) = spool_frame(&self.entities, id);
                unwrap(target, spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL)))
            };
            let pairs = (e[ent::POLE_PAIRS] + 0.5).floor().abs().max(1.0);
            let offset = ((measured - target) / (TAU / pairs) + 0.5).floor();
            let previous = if e[ent::CURRENT_MISSED_STEPS].is_finite() { e[ent::CURRENT_MISSED_STEPS] } else { 0.0 };
            self.entities[id][ent::CURRENT_MISSED_STEPS] = offset;
            self.entities[id][ent::MISSED_STEPS] = old + (offset - previous).abs();
        }
    }
}

/// A rotor's losses as a damper c, so that −c·ω is their torque at the speed
/// ω it ends the step with: `free` without them, less `mobility` per unit
/// torque. Windage is the damper k·|ω₀| at the step's start speed, which
/// integrates it exactly when alone. Below breakaway (Coulomb plus Stribeck
/// at rest) they hold the rotor, as a damper stiff enough that it creeps by at
/// most STICK_CREEP.
fn damper(viscous: f64, coulomb: f64, stiction: f64, stribeck: f64, free: f64, mobility: f64) -> f64 {
    let breakaway = (coulomb + stiction).max(0.0);
    if free.abs() <= mobility * breakaway {
        return breakaway / STICK_CREEP;
    }
    let decay = |w: f64| if stribeck > 0.0 { (-w / stribeck).exp() } else { 0.0 };
    let law = |w: f64| viscous * w + coulomb + stiction * decay(w);
    // The law is convex in speed, so Newton from the free speed converges
    // monotonically to the one end speed w + mobility·law(w) = |free|.
    let mut w = free.abs();
    for _ in 0..8 {
        let fall = if stribeck > 0.0 { stiction / stribeck * decay(w) } else { 0.0 };
        let slope = 1.0 + mobility * (viscous - fall);
        w -= (w + mobility * law(w) - free.abs()) / slope;
    }
    law(w) / w.max(STICK_CREEP)
}
