//! An open-loop stepper's torque falls with speed (M1): its chopper driver
//! cannot push the phase current through the winding's inductance and
//! back-EMF once the supply runs out. A motor driven past its pull-out torque
//! at speed loses steps; just below it, it does not.
mod common;
use common::*;
use hp_sim5_cable_solver::engine::{drive, drive_with, Windings};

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

