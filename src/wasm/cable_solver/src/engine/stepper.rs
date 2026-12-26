//! Open-loop stepper windings and field integration.

use super::*;

/// An open-loop stepper's two windings and its chopper driver (M1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Windings {
    /// Torque per ampere of the current vector's amplitude (N·m/A). It is
    /// also the back-EMF constant (V·s/rad, peak per phase).
    pub kt: f64,
    /// The chopper's peak phase current (A): √2 times its RMS setting.
    pub peak: f64,
    pub resistance: f64,
    pub inductance: f64,
    /// The most the driver can put across a phase (V).
    pub volts: f64,
    pub poles: f64,
    /// Iron losses (eddy and hysteresis currents in the laminations): a
    /// resistance (Ω) across each winding's induced voltage L·di_m/dt + e.
    /// Infinite: none.
    pub core: f64,
}
impl Windings {
    /// The motor's windings, or None for an ideal current source (any
    /// attribute missing): its torque, `holding` at the chopper's current,
    /// then does not fall with speed.
    pub fn of(holding: f64, poles: f64, rms: f64, resistance: f64, inductance: f64, volts: f64) -> Option<Windings> {
        let ok = |x: f64| x.is_finite() && x > 0.0;
        if !(ok(holding) && ok(poles) && ok(rms) && ok(resistance) && ok(inductance) && ok(volts)) {
            return None;
        }
        let peak = std::f64::consts::SQRT_2 * rms;
        Some(Windings { kt: holding / peak, peak, resistance, inductance, volts, poles, core: f64::INFINITY })
    }
    /// The same windings with iron losses: a core-loss resistance (Ω) across
    /// each phase's induced voltage. Missing or not positive: none.
    pub fn with_core_loss(self, core: f64) -> Windings {
        Windings { core: if core.is_finite() && core > 0.0 { core } else { f64::INFINITY }, ..self }
    }
    /// The commanded current vector (A, phases a and b) at a motor angle.
    pub fn commanded(&self, angle: f64) -> (f64, f64) {
        (self.peak * cos(self.poles * angle), self.peak * sin(self.poles * angle))
    }
}
/// What the windings do through one step.
#[derive(Clone, Copy, Debug)]
pub struct Drive {
    /// Mean torque on the rotor (N·m) over the step.
    pub mean: f64,
    /// −∂mean/∂(end angle) with the rotor's path stretched to the new end
    /// (its angle and, where the back-EMF or iron losses brake, its speed), ≥ 0.
    pub stiffness: f64,
    /// Phase currents when the step ends (A).
    pub current: (f64, f64),
    /// kt times the largest current amplitude in the step: the most torque
    /// the field can make at any rotor angle.
    pub bound: f64,
}
/// Integrates the phase currents through a step of `dt`, in which the rotor
/// turns evenly from `angle` by `sweep` and the commanded field evenly from
/// `start` to `target` (motor angles, rad), from `current` (A).
///
/// The driver regulates each phase's current to its microstep sine, as a
/// chopper does, but can put at most ±volts across the phase: the winding
/// obeys L·di/dt = v − R·i − e, with back-EMF e = kt·ω·(−sin pθ, cos pθ).
/// While the voltage suffices, the current follows the command and the
/// back-EMF does nothing. At speed, L·di/dt and the back-EMF use up the
/// supply: the current falls short of the command and lags it, so the pull-out
/// torque falls, and the back-EMF drives a current that brakes the rotor.
/// Each substep solves the winding exactly for a constant voltage, the
/// deadbeat voltage clamped to the supply.
pub fn drive(w: &Windings, current: (f64, f64), angle: f64, sweep: f64, start: f64, target: f64, dt: f64) -> Drive {
    let field = w.poles * (target - start);
    // The field turns evenly: rotate the command by a fixed angle per call.
    let (mut c, mut s) = (cos(w.poles * start), sin(w.poles * start));
    let mut turn = None;
    drive_with(w, current, angle, sweep, field, dt, |t| {
        // Called at t = 1/n, 2/n, ...: the first call fixes the turn.
        let (tc, ts) = *turn.get_or_insert_with(|| (cos(field * t), sin(field * t)));
        (c, s) = (c * tc - s * ts, s * tc + c * ts);
        (w.peak * c, w.peak * s)
    })
}
/// `drive` with any command: the current vector the driver wants at each
/// fraction of the step, called once per substep in order, as the field
/// turns by about `field` electrical radians.
pub fn drive_with(w: &Windings, current: (f64, f64), angle: f64, sweep: f64, field: f64, dt: f64, mut command: impl FnMut(f64) -> (f64, f64)) -> Drive {
    let p = w.poles;
    let rotor = p * sweep;
    // Substeps resolve the electrical angle (both the rotor's and the
    // field's) to 0.2 rad and the winding's time constant to a quarter.
    // Iron losses: the core-loss resistance R_c across the induced voltage
    // v_ind = L·di_m/dt + e. The chopper senses i = i_m + v_ind/R_c; the
    // magnetizing current i_m makes the torque and the back-EMF. Then
    // L·di_m/dt = α·(v − R·i_m) − e and i = β·v + α·i_m, with α = R_c/(R + R_c)
    // and β = 1/(R + R_c). Without iron losses α = 1 and β = 0.
    let (alpha, beta) = if w.core.is_finite() { (w.core / (w.resistance + w.core), 1.0 / (w.resistance + w.core)) } else { (1.0, 0.0) };
    let tau = w.inductance / (alpha * w.resistance);
    let n = [1.0, rotor.abs() / 0.2, field.abs() / 0.2, 4.0 * dt / tau]
        .into_iter()
        .fold(0.0, f64::max)
        .ceil()
        .min(4096.0);
    let h = dt / n;
    let x = h / tau;
    let decay = (-x).exp();
    // Current change per volt over the substep, and the mean current's.
    let gain = h / w.inductance * if x < 1e-8 { 1.0 } else { -(-x).exp_m1() / x };
    let mean_gain = h / w.inductance * if x < 1e-4 { 0.5 - x / 6.0 } else { (x - 1.0 + decay) / (x * x) };
    let mean_hold = if x < 1e-8 { 1.0 } else { -(-x).exp_m1() / x };
    let speed = if dt > 0.0 { sweep / dt } else { 0.0 };
    let half = 0.5 * rotor / n;
    let sinc = if half == 0.0 { 1.0 } else { sin(half) / half };
    let (mut a, mut b) = current;
    let mut bound = a.hypot(b);
    let (mut torque, mut stiffness) = (0.0, 0.0);
    // ∂/∂speed of each phase's current, and of the mean torque: the
    // back-EMF and the iron losses make the torque depend on the speed too.
    let (mut da, mut db, mut damping) = (0.0, 0.0, 0.0);
    // The rotor's electrical angle at each substep's middle, by rotation.
    let (mut s, mut c) = (sin(p * angle + half), cos(p * angle + half));
    let (ts, tc) = (sin(2.0 * half), cos(2.0 * half));
    let deadbeat = beta + alpha * alpha * gain;
    for k in 0..n as usize {
        let mid = (k as f64 + 0.5) / n;
        if k > 0 {
            (s, c) = (s * tc + c * ts, c * tc - s * ts);
        }
        let emf = (-w.kt * speed * s, w.kt * speed * c);
        let goal = command((k as f64 + 1.0) / n);
        // The voltage that brings the sensed current to the goal by the
        // substep's end, clamped to the supply; then the magnetizing
        // current's end and mean, and their derivatives by the speed (from
        // the current's `di` and the back-EMF's `de`).
        let phase = |i: f64, e: f64, goal: f64, di: f64, de: f64| {
            let wanted = (goal - alpha * (decay * i - gain * e)) / deadbeat;
            let v = wanted.clamp(-w.volts, w.volts);
            let dv = if v == wanted { (alpha * gain * de - alpha * decay * di) / deadbeat } else { 0.0 };
            let (drive, ddrive) = (alpha * v - e, alpha * dv - de);
            (decay * i + gain * drive, mean_hold * i + mean_gain * drive, decay * di + gain * ddrive, mean_hold * di + mean_gain * ddrive)
        };
        let (na, ma, nda, mda) = phase(a, emf.0, goal.0, da, -w.kt * s);
        let (nb, mb, ndb, mdb) = phase(b, emf.1, goal.1, db, w.kt * c);
        torque += w.kt * sinc * (mb * c - ma * s);
        stiffness += mid * p * w.kt * sinc * (ma * c + mb * s);
        damping -= w.kt * sinc * (mdb * c - mda * s);
        (a, b, da, db) = (na, nb, nda, ndb);
        bound = bound.max(a.hypot(b));
    }
    // Stretching the path also speeds the rotor up (sweep/dt): where the
    // back-EMF or the iron losses brake, that adds to the stiffness. Where
    // they would push (a voltage-limited drive can), the step leaves it out.
    let damping = if dt > 0.0 { (damping / n).max(0.0) / dt } else { 0.0 };
    Drive { mean: torque / n, stiffness: (stiffness / n).max(0.0) + damping, current: (a, b), bound: w.kt * bound }
}
/// A torque −amplitude·sin(periods·θ) averaged over the angle swept from
/// `angle`, and the slope of that mean, ∂τ/∂θ ≥ 0 where it restores.
/// Both are the midpoint's sine and cosine times sinc(half the phase), which
/// keeps the mean exact (its work the potential's change) for any sweep.
pub(super) fn swept(amplitude: f64, periods: f64, angle: f64, sweep: f64) -> (f64, f64) {
    let half = 0.5 * periods * sweep;
    let mid = periods * angle + half;
    let sinc = if half == 0.0 { 1.0 } else { sin(half) / half };
    (-amplitude * sin(mid) * sinc, (amplitude * periods * cos(mid) * sinc).max(0.0))
}
