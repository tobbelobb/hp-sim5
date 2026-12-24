//! An open-loop stepper's torque falls with speed (M1): its chopper driver
//! cannot push the phase current through the winding's inductance and
//! back-EMF once the supply runs out. A motor driven past its pull-out torque
//! at speed loses steps; just below it, it does not.
mod common;
use common::*;
use hp_sim5_cable_solver::engine::{drive, drive_with, Windings};
use std::f64::consts::TAU;

const DT: f64 = 0.002;

/// The SOYO SY57STH56-2804A (Pololu #1474): 1.26 N·m at 2.8 A, 0.9 Ω and
/// 2.5 mH per phase. https://www.pololu.com/file/0J674/SY57STH56-2804A.pdf
fn sy57(rms: f64, volts: f64) -> Windings {
    Windings::of(1.26 * rms / 2.8, 50.0, rms, 0.9, 2.5e-3, volts).unwrap()
}

/// The shipped scenes' motor: that one set to 2.222 A RMS for 1.0 N·m, on 24 V.
fn scene() -> Windings {
    Windings::of(1.0, 50.0, 2.222, 0.9, 2.5e-3, 24.0).unwrap()
}

/// The scenes' core-loss resistance (Ω): Sato's field iron loss (below)
/// at 600 r/min, scaled to the SY57STH56's iron volume.
const CORE: f64 = 62.0;

/// The shipped scenes' motor with its iron losses.
fn scene_iron() -> Windings {
    scene().with_core_loss(CORE)
}

/// Field iron loss (W) of a conventional 60 mm × 60 mm, 1.2 N·m, 50-pole-pair
/// hybrid stepper turned from outside at `rpm`, measured with a torque meter:
/// Y. Sato, "Lower-Loss Technology for a Stepping Motor", Power Transmission
/// Engineering, April 2009, Eq. 4.
fn sato_field_iron_loss(rpm: f64) -> f64 {
    7.84e-4 * rpm.powf(1.44)
}

/// The SY57STH56's iron volume relative to Sato's motor: frame area times
/// length, 56.4² · 56 against 60² · 60 mm³.
const IRON_VOLUME: f64 = 56.4 * 56.4 * 56.0 / (60.0 * 60.0 * 60.0);

/// Mean torque of a rotor turning steadily at `speed` (rad/s), `lag`
/// electrical radians behind a field turning with it, once the currents have
/// settled.
fn steady_torque(w: &Windings, speed: f64, lag: f64) -> f64 {
    let mut current = w.commanded(0.0);
    let (settle, average) = (150, 100);
    let mut sum = 0.0;
    for k in 0..settle + average {
        let start = speed * k as f64 * DT;
        let d = drive(w, current, start - lag / w.poles, speed * DT, start, start + speed * DT, DT);
        current = d.current;
        if k >= settle {
            sum += d.mean;
        }
    }
    sum / average as f64
}

/// The most torque the motor makes at a steady speed: its pull-out torque.
fn pull_out(w: &Windings, speed: f64) -> f64 {
    (0..=180).map(|i| steady_torque(w, speed, PI * i as f64 / 180.0)).fold(f64::MIN, f64::max)
}

/// As `steady_torque`, on a half-step driver with `amps` in each energized
/// phase (how the datasheet's curve was measured).
fn half_step_torque(w: &Windings, amps: f64, speed: f64, lag: f64) -> f64 {
    let level = |x: f64| if x > 0.5 { amps } else if x < -0.5 { -amps } else { 0.0 };
    let command = |field: f64| {
        let step = (w.poles * field / (PI / 4.0)).round() * PI / 4.0;
        (level(step.cos()), level(step.sin()))
    };
    let mut current = command(0.0);
    let (settle, average) = (150, 100);
    let mut sum = 0.0;
    for k in 0..settle + average {
        let start = speed * k as f64 * DT;
        let d = drive_with(w, current, start - lag / w.poles, speed * DT, w.poles * speed * DT, DT, |t| command(start + speed * DT * t));
        current = d.current;
        if k >= settle {
            sum += d.mean;
        }
    }
    sum / average as f64
}

fn half_step_pull_out(w: &Windings, amps: f64, speed: f64) -> f64 {
    (0..=180).map(|i| half_step_torque(w, amps, speed, PI * i as f64 / 180.0)).fold(f64::MIN, f64::max)
}

/// The two-phase winding on a sine-wave voltage of amplitude V at electrical
/// speed pω: the classical voltage-driven pull-out torque, kt·V/|Z| − kt²·R·ω/|Z|².
fn voltage_driven(w: &Windings, volts: f64, speed: f64) -> f64 {
    let z2 = w.resistance.powi(2) + (w.poles * speed * w.inductance).powi(2);
    w.kt * volts / z2.sqrt() - w.kt * w.kt * w.resistance * speed / z2
}

#[test]
fn torque_falls_with_speed_as_the_supply_runs_out() {
    let w = scene();
    // At low speed the chopper holds its current: the full holding torque.
    let slow = pull_out(&w, 1.0);
    assert!((slow - 1.0).abs() < 0.01, "{slow}");
    // It falls monotonically with speed.
    let speeds = [1.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0];
    let curve: Vec<f64> = speeds.iter().map(|&s| pull_out(&w, s)).collect();
    for (pair, s) in curve.windows(2).zip(speeds.windows(2)) {
        assert!(pair[1] < pair[0] + 1e-3, "{:?} at {s:?} rad/s", pair);
    }
    // Far above the corner the drive is saturated all cycle: a square-wave
    // voltage, whose fundamental is between V and 4V/π.
    for s in [80.0, 100.0] {
        let t = pull_out(&w, s);
        let (lo, hi) = (voltage_driven(&w, w.volts, s), voltage_driven(&w, 4.0 / PI * w.volts, s));
        assert!(t > lo && t < hi, "{s} rad/s: {t} not in [{lo}, {hi}]");
    }
    // With an unlimited supply the torque does not fall.
    let stiff = Windings { volts: 1e9, ..w };
    assert!((pull_out(&stiff, 100.0) - 1.0).abs() < 0.01, "{}", pull_out(&stiff, 100.0));
}

#[test]
fn back_emf_brakes_a_rotor_slipping_past_a_saturated_field() {
    // Rotor spinning, field held: the windings brake it, as a short does.
    let w = scene();
    let d = (0..50).fold((w.commanded(0.0), 0.0), |(current, _), k| {
        let speed = 100.0;
        let d = drive(&w, current, speed * k as f64 * DT, speed * DT, 0.0, 0.0, DT);
        (d.current, d.mean)
    });
    // Averaged over many slips, the field's pull cancels: what is left brakes.
    let mean: f64 = (0..200)
        .scan(d.0, |current, k| {
            let d = drive(&w, *current, 100.0 * (50 + k) as f64 * DT, 100.0 * DT, 0.0, 0.0, DT);
            *current = d.current;
            Some(d.mean)
        })
        .sum::<f64>()
        / 200.0;
    assert!(mean < 0.0, "{mean}");
}

/// The datasheet's pull-out curve: 30 V AC rectified, 2.8 A, half step;
/// (half steps per second, N·cm) read off its plot.
const DATASHEET: [(f64, f64); 10] = [
    (307.0, 72.0), (610.0, 72.0), (1200.0, 70.5), (1900.0, 70.0), (2800.0, 67.0),
    (3300.0, 61.0), (4000.0, 54.0), (4600.0, 46.0), (5100.0, 38.5), (6700.0, 8.0),
];

#[test]
#[ignore]
fn print_pull_out_curves() {
    // 30 V AC through a bridge rectifier: about 30·√2 − 1.4 = 41 V.
    let w = sy57(2.8, 41.0);
    println!("SY57STH56-2804A, 41 V: rev/s | microstep 2.8 A RMS N·m | half step 2.8 A N·m | datasheet N·m | each / its first point");
    let first = 2.0 * PI * DATASHEET[0].0 / 400.0;
    let (m0, h0) = (pull_out(&w, first), half_step_pull_out(&w, 2.8, first));
    for (pps, ncm) in DATASHEET {
        let speed = 2.0 * PI * pps / 400.0;
        let (m, h) = (pull_out(&w, speed), half_step_pull_out(&w, 2.8, speed));
        println!("{:6.2} | {:6.3} | {:6.3} | {:6.3} | {:5.2} {:5.2} {:5.2}", pps / 400.0, m, h, ncm / 100.0, m / m0, h / h0, ncm / 72.0);
    }
    let w = scene();
    println!("Scene motor, 24 V, 2.222 A RMS: rev/s, rad/s, pull-out N·m");
    for rev in [0.5, 1.0, 2.0, 3.0, 4.0, 4.5, 5.0, 5.5, 6.0, 6.37, 7.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 24.0, 28.0] {
        let speed = 2.0 * PI * rev;
        println!("{rev:5.2} {speed:6.1} {:6.3}", pull_out(&w, speed));
    }
}

const R: f64 = 0.03;
const HYBRID: f64 = 3.0;

/// The scene motor (1.0 N·m, 5e-5 kg·m², no losses) lifting a mass that
/// loads it with `load` N·m, on a stiff 20 m line. Its field speeds up at
/// `accel` to `top` (rad/s) and cruises for 0.5 s. Returns the slips.
fn lift(load: f64, top: f64, accel: f64, windings: bool) -> f64 {
    lift_at(load, top, accel, windings, DT)
}
/// `lift` in steps of `dt`.
fn lift_at(load: f64, top: f64, accel: f64, windings: bool, dt: f64) -> f64 {
    lift_with(load, top, accel, windings, f64::NAN, dt)
}
/// `lift_at` with a core-loss resistance `core` (Ω, NaN: none).
fn lift_with(load: f64, top: f64, accel: f64, windings: bool, core: f64, dt: f64) -> f64 {
    let mut s = wheel(0, [0.0; 3], R, 0.0, 5e-5, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = 1.0;
    s[ent::POLE_PAIRS] = 50.0;
    // The windings' back-EMF replaces the damping that stood in for it.
    s[ent::MOTOR_DAMPING] = if windings { 0.011 } else { 0.0 };
    s[ent::MAX_SPEED] = 1e12;
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]);
    if windings {
        s[ent::DRIVE_CURRENT..=ent::SUPPLY_VOLTAGE].copy_from_slice(&[2.222, 0.9, 2.5e-3, 24.0]);
        s[ent::CORE_LOSS_RESISTANCE] = core;
    }
    let m = mass(1, [R, -20.0, 0.0], load / (R * G));
    // Hung at its static stretch, so it does not drop onto the line.
    let segs = [Seg { a: 0, b: 1, rest: 20.0 * (1.0 - load / R / 1e6), pa: [R, 0.0, 0.0], pb: [R, -20.0, 0.0] }];
    let links = [(HYBRID, false, 0.0), (ATTACHMENT, false, 0.0)];
    let mut w = world(vec![s, m], vec![path(&links, &segs, 1e6, 10.0)]);
    for _ in 0..(0.5 / dt) as usize {
        w.step(dt).unwrap();
    }
    assert_eq!(w.entities[0][ent::MISSED_STEPS], 0.0);
    let start = w.entities[0][ent::COMMANDED_ANGLE];
    let ramp = top / accel;
    let mut angle = start;
    for i in 1..=((ramp + 0.5) / dt) as usize {
        angle += (accel * i as f64 * dt).min(top) * dt;
        w.entities[0][ent::COMMANDED_ANGLE] = angle;
        w.step(dt).unwrap();
    }
    w.entities[0][ent::MISSED_STEPS]
}

#[test]
fn a_motor_loses_steps_only_above_its_pull_out_speed() {
    // 0.8 N·m of load: the scene motor's pull-out torque crosses it between
    // 55 and 100 rad/s (8.8 and 16 rev/s). Speeding up at 30 rad/s² adds
    // 0.07 N·m of inertia.
    let (load, accel) = (0.8, 30.0);
    let w = scene();
    let (below, above) = (pull_out(&w, 55.0), pull_out(&w, 100.0));
    assert!(below > load + 0.1 && above < load, "{below} {above}");
    assert_eq!(lift(load, 55.0, accel, true), 0.0, "below its pull-out speed");
    assert!(lift(load, 100.0, accel, true) > 0.0, "above its pull-out speed");
    // Not an artifact of the 2 ms step.
    assert_eq!(lift_at(load, 55.0, accel, true, 0.0005), 0.0, "below, 0.5 ms");
    assert!(lift_at(load, 100.0, accel, true, 0.0005) > 0.0, "above, 0.5 ms");
    // An ideal current source without that damping keeps its torque and
    // its steps.
    assert_eq!(lift(load, 100.0, accel, false), 0.0, "ideal current source");
}


/// The rotor of inertia `j` (kg·m²) follows a field that speeds up at
/// 100 rev/s² to `speed` (rad/s), commanded by `command`; then a load torque
/// grows at 1 N·m/s until the rotor slips (lags by more than 1.5 electrical
/// turns). Returns the load it carried last: the motor's pull-out torque
/// with its rotor free to oscillate, as on a dynamometer. `electrics` steps
/// the windings through `dt` (from current, rotor angle and sweep, field start
/// and its electrical sweep) and returns the mean torque and the end current.
fn dynamometer(
    poles: f64,
    speed: f64,
    j: f64,
    dt: f64,
    start: (f64, f64),
    mut electrics: impl FnMut((f64, f64), f64, f64, f64, f64) -> (f64, (f64, f64)),
) -> f64 {
    let accel = 2.0 * PI * 100.0;
    let settle = speed / accel + 0.1;
    let (mut current, mut theta, mut omega, mut field, mut t) = (start, 0.0, 0.0, 0.0, 0.0);
    let mut carried: f64 = 0.0;
    loop {
        let turning = (accel * (t + 0.5 * dt)).min(speed);
        let load = (t - settle).max(0.0);
        let (torque, end) = electrics(current, theta, omega * dt, field, turning * dt);
        current = end;
        omega += (torque - load) / j * dt;
        theta += omega * dt;
        field += turning * dt;
        t += dt;
        if ((field - theta) * poles).abs() > 3.0 * PI || load > 2.0 {
            return carried;
        }
        carried = load;
    }
}

/// `dynamometer` with the engine's windings and deadbeat chopper.
fn dynamic_pull_out(w: &Windings, command: &dyn Fn(f64) -> (f64, f64), speed: f64, j: f64) -> f64 {
    const DT: f64 = 20e-6;
    dynamometer(w.poles, speed, j, DT, command(0.0), |current, angle, sweep, field, turn| {
        let d = drive_with(w, current, angle, sweep, w.poles * turn, DT, |t| command(field + turn * t));
        (d.mean, d.current)
    })
}

/// A microstepping driver's command: the sine of the field angle.
fn microstep(w: &Windings) -> impl Fn(f64) -> (f64, f64) + '_ {
    move |field| w.commanded(field)
}

/// A half-step driver's command with `amps` in each energized phase (one and
/// two phases on in turn).
fn half_step(w: &Windings, amps: f64) -> impl Fn(f64) -> (f64, f64) + '_ {
    let level = move |x: f64| if x > 0.5 { amps } else if x < -0.5 { -amps } else { 0.0 };
    move |field| {
        let step = (w.poles * field / (PI / 4.0)).round() * PI / 4.0;
        (level(step.cos()), level(step.sin()))
    }
}

/// A half-step driver's command from a sine table of peak `amps` (the two
/// phases share the current at the half steps).
fn sine_half_step(w: &Windings, amps: f64) -> impl Fn(f64) -> (f64, f64) + '_ {
    move |field| {
        let step = (w.poles * field / (PI / 4.0)).round() * PI / 4.0;
        (amps * step.cos(), amps * step.sin())
    }
}

/// How a switching chopper drives one phase towards its reference.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Chopper {
    /// Full supply up while below the reference, full supply down above it.
    FastDecay,
    /// TMC5160 spreadCycle: on (at least the blanking time) until the
    /// reference, slow decay for the off time, fast decay to the reference
    /// less the hysteresis, slow decay again.
    SpreadCycle,
    /// Fixed off time with slow decay (the winding shorted).
    SlowDecay,
    /// Fixed off time with its first 31.25% in fast decay.
    MixedDecay,
}

/// A switching chopper's phase state.
#[derive(Clone, Copy)]
struct Switch {
    current: f64,
    state: u8,
    timer: f64,
}

/// RRF's default TMC5160 chopper (Duet 3 MB6HC, `TMC51xx.cpp`
/// `DefaultChopConfReg`: TOFF 3, TBL 1, HSTRT 5, HEND 0) at the 12 MHz clock:
/// off time (24 + 32·TOFF)/f_clk = 10 µs, blanking 24/f_clk = 2 µs. The
/// hysteresis, (HSTRT + 1 + HEND − 3)/248 of full scale ≈ 1%, is taken as 0.05 A.
const OFF_TIME: f64 = 10e-6;
const BLANKING: f64 = 2e-6;
const HYSTERESIS: f64 = 0.05;

/// The voltage the chopper puts across a phase for the next `h`. A zero
/// reference turns the bridge off: the current decays through the diodes.
fn chop(mode: Chopper, p: &mut Switch, reference: f64, emf: f64, volts: f64, h: f64) -> f64 {
    if reference == 0.0 {
        p.state = 0;
        p.timer = 0.0;
        return if p.current.abs() < 1e-3 { emf } else { -volts * p.current.signum() };
    }
    let sign = reference.signum();
    let (above, below) = (p.current * sign >= reference.abs(), p.current * sign <= reference.abs() - HYSTERESIS);
    let (state, timer) = (p.state, p.timer);
    let mut next = |state: u8| {
        p.state = state;
        p.timer = 0.0;
    };
    let v = match (mode, state) {
        (Chopper::FastDecay, _) => if above { -volts } else { volts },
        (_, 0) if timer >= BLANKING && above => {
            next(1);
            0.0
        }
        (_, 0) => volts,
        (Chopper::SpreadCycle, 1) if timer >= OFF_TIME => {
            next(2);
            -volts
        }
        (Chopper::SpreadCycle, 2) if timer >= BLANKING && below => {
            next(3);
            0.0
        }
        (Chopper::SpreadCycle, 2) => -volts,
        (_, _) if timer >= OFF_TIME => {
            next(0);
            volts
        }
        (Chopper::MixedDecay, 1) if timer < 0.3125 * OFF_TIME => -volts,
        _ => 0.0,
    };
    p.timer += h;
    v * sign
}

/// `dynamometer` with a switching chopper, resolved to 0.25 µs.
fn switching_pull_out(w: &Windings, mode: Chopper, command: &dyn Fn(f64) -> (f64, f64), speed: f64, j: f64) -> f64 {
    const H: f64 = 0.25e-6;
    const SUB: usize = 80;
    let decay = (-H * w.resistance / w.inductance).exp();
    let gain = (1.0 - decay) / w.resistance;
    let start = command(0.0);
    let mut phases = [Switch { current: start.0, state: 0, timer: 0.0 }, Switch { current: start.1, state: 0, timer: 0.0 }];
    dynamometer(w.poles, speed, j, H * SUB as f64, start, |_, angle, sweep, field, turn| {
        let omega = sweep / (H * SUB as f64);
        let mut torque = 0.0;
        for k in 0..SUB {
            let (s, c) = (w.poles * (angle + sweep * (k as f64 + 0.5) / SUB as f64)).sin_cos();
            let emf = [-w.kt * omega * s, w.kt * omega * c];
            let goal = command(field + turn * (k as f64 + 1.0) / SUB as f64);
            for (i, p) in phases.iter_mut().enumerate() {
                let v = chop(mode, p, [goal.0, goal.1][i], emf[i], w.volts, H);
                p.current = decay * p.current + gain * (v - emf[i]);
            }
            torque += w.kt * (phases[1].current * c - phases[0].current * s);
        }
        (torque / SUB as f64, (phases[0].current, phases[1].current))
    })
}

#[test]
fn iron_losses_match_the_measured_field_iron_loss() {
    // The core-loss resistance takes P = kt²·ω²/R_c from a rotor turned with
    // the windings open. At 600 r/min it is Sato's measured field iron loss
    // scaled to this motor's iron.
    let w = scene_iron();
    let omega = 600.0 * TAU / 60.0;
    let modelled = w.kt * w.kt * omega * omega / w.core;
    let measured = IRON_VOLUME * sato_field_iron_loss(600.0);
    assert!((modelled / measured - 1.0).abs() < 0.01, "{modelled} W vs {measured} W");
    // A constant R_c makes the loss grow as N², the measurement as N^1.44:
    // within a third of it from 360 to 1000 r/min (6 to 16.7 rev/s).
    for rpm in [360.0, 1000.0] {
        let omega = rpm * TAU / 60.0;
        let ratio = w.kt * w.kt * omega * omega / w.core / (IRON_VOLUME * sato_field_iron_loss(rpm));
        assert!((0.7..1.4).contains(&ratio), "{rpm} r/min: {ratio}");
    }
}

#[test]
fn iron_losses_take_torque_at_speed_but_not_at_rest() {
    let (ideal, iron) = (scene(), scene_iron());
    // At rest nothing changes: the holding torque.
    let slow = pull_out(&iron, 0.05);
    assert!((slow - 1.0).abs() < 0.01, "{slow}");
    // Where the chopper still holds its current, the field iron loss's drag
    // kt²·ω/R_c comes off the pull-out torque.
    for speed in [10.0, 25.0] {
        let drag = iron.kt * iron.kt * speed / iron.core;
        let lost = pull_out(&ideal, speed) - pull_out(&iron, speed);
        assert!((lost - drag).abs() < 0.2 * drag, "{speed} rad/s: lost {lost}, drag {drag}");
    }
    // Above the corner the supply, not the chopper, sets the current: the
    // supply also feeds the core-loss current, so less of the drag comes off.
    let speed = 80.0;
    let (drag, lost) = (iron.kt * iron.kt * speed / iron.core, pull_out(&ideal, speed) - pull_out(&iron, speed));
    assert!(lost > 0.3 * drag && lost < drag, "lost {lost}, drag {drag}");
}

#[test]
fn the_deadbeat_driver_is_a_fast_decay_chopper_and_close_to_spread_cycle() {
    // The engine's deadbeat chopper against a switching one resolved to
    // 0.25 µs, both on a free rotor (the scene's 5e-5 kg·m²), scene motor on
    // the TMC5160 microstep sine.
    let w = scene();
    let command = microstep(&w);
    for rev in [4.0, 8.0] {
        let speed = TAU * rev;
        let deadbeat = dynamic_pull_out(&w, &command, speed, 5e-5);
        let fast = switching_pull_out(&w, Chopper::FastDecay, &command, speed, 5e-5);
        let spread = switching_pull_out(&w, Chopper::SpreadCycle, &command, speed, 5e-5);
        assert!((fast / deadbeat - 1.0).abs() < 0.01, "{rev} rev/s: fast decay {fast}, deadbeat {deadbeat}");
        // spreadCycle's off times and blanking cost a few percent.
        assert!(spread < deadbeat && spread > 0.95 * deadbeat, "{rev} rev/s: spreadCycle {spread}, deadbeat {deadbeat}");
    }
}

#[test]
fn mid_band_instability_slips_a_loaded_motor_below_its_steady_pull_out() {
    // At 12 rev/s the scene motor's steady pull-out torque (the rotor turning
    // evenly) is 0.72 N·m with its iron losses. A loaded rotor that can
    // oscillate loses synchronism well below that (between 0.3 and 0.5 N·m),
    // as voltage-limited steppers do at mid band; a lighter load keeps its
    // steps. The 2 ms engine step and a 20 µs one agree.
    let speed = TAU * 12.0;
    let steady = pull_out(&scene_iron(), speed);
    assert!(steady > 0.7, "{steady}");
    let accel = 30.0 * TAU;
    for dt in [DT, 20e-6] {
        assert_eq!(lift_with(0.3, speed, accel, true, CORE, dt), 0.0, "0.3 N·m at {dt} s");
        assert!(lift_with(0.5, speed, accel, true, CORE, dt) > 0.0, "0.5 N·m at {dt} s");
    }
    // An ideal current source carries it.
    assert_eq!(lift(0.5, speed, accel, false), 0.0, "ideal current source");
}

/// The datasheet's pull-out torque, as `print_pull_out_curves` compares with.
#[test]
#[ignore]
fn print_dynamometer_curves() {
    // Datasheet conditions: 30 V AC rectified (41 V), 2.8 A, half step;
    // rotor plus dynamometer 1e-4 kg·m² (the SY57STH56's own rotor is about
    // 3e-5).
    let j = 1e-4;
    let (ideal, iron) = (sy57(2.8, 41.0), sy57(2.8, 41.0).with_core_loss(CORE));
    println!("Datasheet conditions, dynamometer pull-out (N·m) by rev/s:");
    let mut header = String::from("                                  ");
    for (pps, _) in DATASHEET {
        header += &format!(" {:6.2}", pps / 400.0);
    }
    println!("{header}");
    let row = |name: &str, f: &dyn Fn(f64) -> f64| {
        let mut line = format!("{name:34}");
        for (pps, _) in DATASHEET {
            line += &format!(" {:6.3}", f(TAU * pps / 400.0));
        }
        println!("{line}");
    };
    row("datasheet", &|s| DATASHEET.iter().find(|d| (TAU * d.0 / 400.0 - s).abs() < 1e-9).unwrap().1 / 100.0);
    for (name, amps_each) in [("1/2-phase on 2.8 A", true), ("sine-table half step 2.8 A peak", false)] {
        fn pick(w: &Windings, amps_each: bool) -> Box<dyn Fn(f64) -> (f64, f64) + '_> {
            if amps_each { Box::new(half_step(w, 2.8)) } else { Box::new(sine_half_step(w, 2.8)) }
        }
        let cmd = |w| pick(w, amps_each);
        println!("{name}:");
        row("  steady rotor, no iron loss", &|s| if amps_each { half_step_pull_out(&ideal, 2.8, s) } else { f64::NAN });
        row("  deadbeat, no iron loss", &|s| dynamic_pull_out(&ideal, &*cmd(&ideal), s, j));
        row("  deadbeat, iron loss 62 ohm", &|s| dynamic_pull_out(&iron, &*cmd(&iron), s, j));
        for mode in [Chopper::FastDecay, Chopper::SpreadCycle, Chopper::MixedDecay, Chopper::SlowDecay] {
            row(&format!("  {mode:?}, no iron loss"), &|s| switching_pull_out(&ideal, mode, &*cmd(&ideal), s, j));
        }
    }
    println!("Scene motor (2.222 A RMS microstep, 24 V), rotor 5e-5 kg·m²: rev/s | steady ideal | steady iron | dynamic iron | dynamic spreadCycle, no iron");
    let (ideal, iron) = (scene(), scene_iron());
    for rev in [1.0, 4.0, 6.37, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0] {
        let s = TAU * rev;
        println!(
            "{rev:5.2} | {:5.3} | {:5.3} | {:5.3} | {:5.3}",
            pull_out(&ideal, s),
            pull_out(&iron, s),
            dynamic_pull_out(&iron, &microstep(&iron), s, 5e-5),
            switching_pull_out(&ideal, Chopper::SpreadCycle, &microstep(&ideal), s, 5e-5)
        );
    }
}
