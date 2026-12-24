//! A closed-loop motor on a field-oriented servo drive (M2), as Hangprinter
//! v4's ODrives: cascaded position (P), velocity (PI) and current loops,
//! the current limit, the bus voltage against back-EMF, the velocity limit
//! and the current loop's bandwidth. `opt::SERVO_SPEEDUP` makes it faster
//! and stronger; +∞ tracks perfectly.
mod common;
use common::*;
use hp_sim5_cable_solver::engine::servo_torque_limits;

const DT: f64 = 0.002;
const R: f64 = 0.03;
const HYBRID: f64 = 3.0;
/// The scenes' gearing: HP4's 255:20 on a 75.5 mm spool, at the scenes' 30 mm.
const GEAR: f64 = 12.75 * 0.03 / 0.0755;

/// The scenes' servo drive: tobbelobb/hangprinter firmware/ODrive/odrive-config-AB.json.
fn odrive(e: &mut Entity) {
    e[ent::SERVO_TORQUE_CONSTANT..=ent::SERVO_VEL_INTEGRATOR_GAIN].copy_from_slice(&[
        8.27 / 330.0, GEAR, 20.0, 0.0378, 2.33e-5, 7.0, 24.0, 1000.0, 58.0 * std::f64::consts::TAU, 47.0,
        0.09 / std::f64::consts::TAU, 0.2 / std::f64::consts::TAU,
    ]);
}

/// A closed-loop spool lifting `load` (N·m) through a 20 m line.
fn rig(load: f64, speedup: f64, servo: bool) -> PhysicsWorld {
    let mut s = wheel(0, [0.0; 3], R, 0.0, 5e-5, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = 1.0;
    s[ent::POLE_PAIRS] = 50.0;
    s[ent::MAX_SPEED] = 1e12;
    s[ent::CLOSED_LOOP] = 1.0;
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]);
    if servo {
        odrive(&mut s);
    }
    let m = mass(1, [R, -20.0, 0.0], load / (R * G));
    let segs = [Seg { a: 0, b: 1, rest: 20.0 * (1.0 - load / R / 1e6), pa: [R, 0.0, 0.0], pb: [R, -20.0, 0.0] }];
    let links = [(HYBRID, false, 0.0), (ATTACHMENT, false, 0.0)];
    let mut w = world(vec![s, m], vec![path(&links, &segs, 1e6, 10.0)]);
    w.options[opt::SERVO_SPEEDUP] = speedup;
    for _ in 0..(0.5 / DT) as usize {
        w.step(DT).unwrap();
    }
    w
}

/// The rotor's angle (its multi-turn encoder) less its target.
fn lag(w: &PhysicsWorld) -> f64 {
    // A perfect servo never engages its encoder calibration.
    let e = &w.entities[0];
    let offset = if e[ent::MISSED_STEP_ENCODER_OFFSET].is_nan() { 0.0 } else { e[ent::MISSED_STEP_ENCODER_OFFSET] };
    e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE] - (e[ent::ENCODER_ANGLE] - offset)
}

/// Accelerates the target at `accel` to `top` (rad/s) and holds it for
/// `hold` s; returns the lag at each step.
fn run(w: &mut PhysicsWorld, top: f64, accel: f64, hold: f64) -> Vec<f64> {
    let start = w.entities[0][ent::COMMANDED_ANGLE];
    let mut angle = start;
    let mut lags = Vec::new();
    for i in 1..=((top / accel + hold) / DT) as usize {
        angle += (accel * i as f64 * DT).min(top) * DT;
        w.entities[0][ent::COMMANDED_ANGLE] = angle;
        w.step(DT).unwrap();
        lags.push(lag(w));
    }
    lags
}

#[test]
fn the_position_loop_lags_a_moving_target_by_its_speed_over_the_position_gain() {
    // Without feedforward (step and direction), the velocity the position
    // loop asks for comes from its error: ω = pos_gain · error. The
    // integrator carries the load, so the lag does not depend on it.
    for load in [0.05, 0.5] {
        let mut w = rig(load, 1.0, true);
        let lags = run(&mut w, 20.0, 200.0, 0.5);
        let lag = *lags.last().unwrap();
        assert!((lag - 20.0 / 47.0).abs() < 0.01 * 20.0 / 47.0, "load {load}: lag {lag}");
        assert_eq!(w.entities[0][ent::MISSED_STEPS], 0.0);
    }
}

#[test]
fn the_velocity_limit_caps_the_servo_speed() {
    // 58 turn/s at the motor is 71.9 rad/s at the spool; asked for 100, the
    // rotor turns at the limit and falls behind.
    let mut w = rig(0.05, 1.0, true);
    let lags = run(&mut w, 100.0, 1000.0, 0.3);
    let speed = w.entities[0][ent::ANGULAR_VELOCITY + 2].abs();
    let limit = 58.0 * std::f64::consts::TAU / GEAR;
    assert!((speed - limit).abs() < 0.01 * limit, "speed {speed}, limit {limit}");
    let n = lags.len();
    assert!(lags[n - 1] - lags[n - 51] > 0.9 * (100.0 - limit) * 0.1, "{} {}", lags[n - 51], lags[n - 1]);
}

#[test]
fn torque_is_current_limited_and_falls_where_the_bus_runs_out() {
    let mut e = wheel(0, [0.0; 3], R, 0.0, 5e-5, None);
    odrive(&mut e);
    let kt = 8.27 / 330.0;
    let (lo, hi) = servo_torque_limits(&e, 1.0, 0.0).unwrap();
    assert!((hi - 20.0 * kt * GEAR).abs() < 1e-12 && (lo + hi).abs() < 1e-12);
    // At 24 V the current limit holds to past the velocity limit.
    let limit = 58.0 * std::f64::consts::TAU / GEAR;
    assert_eq!(servo_torque_limits(&e, 1.0, limit).unwrap().1, hi);
    // At 6 V the voltage runs out first: the most torque falls with speed
    // and is zero at the no-load speed, where the back-EMF k_t/1.5 · ω is
    // the drive's largest voltage, 0.462 of its bus.
    e[ent::SERVO_BUS_VOLTAGE] = 6.0;
    let no_load = 0.8 / 3f64.sqrt() * 6.0 / (kt / 1.5) / GEAR;
    let mut last = hi;
    for i in 1..=20 {
        let speed = no_load * i as f64 / 20.0;
        let (lo, most) = servo_torque_limits(&e, 1.0, speed).unwrap();
        assert!(most <= last + 1e-12 && lo <= most, "{speed}: {lo} {most}");
        last = most;
    }
    assert!(last.abs() < 1e-9, "at the no-load speed: {last}");
    assert!(servo_torque_limits(&e, 1.0, 0.9 * no_load).unwrap().1 < 0.5 * hi);
    // Faster and stronger: the limits scale.
    let (_, sped) = servo_torque_limits(&e, 10.0, 0.9 * no_load).unwrap();
    assert!(sped > 9.0 * servo_torque_limits(&e, 1.0, 0.9 * no_load).unwrap().1);
}

#[test]
fn the_current_loop_lags_a_torque_command() {
    // Torque mode on a free spool: the current follows a step in its
    // command as a first-order lag with the loop's bandwidth, 1000 rad/s.
    for (speedup, expected) in [(1.0, 1.0 - (1.0 - (-2.0f64).exp()) / 2.0), (f64::INFINITY, 1.0)] {
        let mut w = rig(0.0, speedup, true);
        w.entities[0][ent::TORQUE_MODE] = 1.0;
        w.entities[0][ent::TARGET_TORQUE] = 0.01;
        w.entities[0][ent::SERVO_TORQUE] = 0.0;
        w.step(DT).unwrap();
        let torque = w.entities[0][ent::DRIVE_TORQUE];
        assert!((torque - 0.01 * expected).abs() < 1e-3 * 0.01, "speedup {speedup}: {torque}");
    }
}

#[test]
fn faster_servos_track_better_and_a_perfect_one_exactly() {
    // A fast move, at the scenes' gearing within the velocity limit.
    let rms = |speedup: f64| {
        let mut w = rig(0.3, speedup, true);
        let lags = run(&mut w, 40.0, 400.0, 0.2);
        (lags.iter().map(|x| x * x).sum::<f64>() / lags.len() as f64).sqrt()
    };
    let errors: Vec<f64> = [1.0, 10.0, 100.0, 1000.0].iter().map(|&s| rms(s)).collect();
    eprintln!("tracking RMS (rad) at speedup 1, 10, 100, 1000: {errors:?}");
    for pair in errors.windows(2) {
        assert!(pair[1] < 0.5 * pair[0], "{errors:?}");
    }
    assert!(rms(f64::INFINITY) < 1e-9, "{}", rms(f64::INFINITY));
    // So does a closed-loop motor without a servo drive.
    let mut w = rig(0.3, f64::INFINITY, false);
    let lags = run(&mut w, 40.0, 400.0, 0.2);
    assert!(lags.iter().all(|x| x.abs() < 1e-9));
}

#[test]
fn a_perfect_servo_reports_the_torque_it_takes() {
    let mut w = rig(0.3, f64::INFINITY, true);
    // Held, it carries the load.
    let held = w.entities[0][ent::DRIVE_TORQUE];
    assert!((held.abs() - 0.3).abs() < 0.01 * 0.3, "{held}");
    // Lifting at a steady speed, too.
    run(&mut w, 20.0, 200.0, 0.3);
    let lifting = w.entities[0][ent::DRIVE_TORQUE];
    assert!((lifting.abs() - 0.3).abs() < 0.03 * 0.3, "{lifting}");
}

#[test]
#[ignore]
fn print_servo_envelope() {
    // cargo test --release --test servo_drive print_servo_envelope -- --ignored --nocapture
    let mut e = wheel(0, [0.0; 3], R, 0.0, 5e-5, None);
    odrive(&mut e);
    let limit = 58.0 * std::f64::consts::TAU / GEAR;
    for volts in [24.0, 12.0] {
        e[ent::SERVO_BUS_VOLTAGE] = volts;
        println!("bus {volts} V: spool rad/s, motor turn/s, most torque at the spool (N·m), line force at 30 mm (N)");
        for speed in [0.0, 10.0, 20.0, 40.0, 60.0, limit, 80.0, 100.0, 120.0, 140.0] {
            let (_, hi) = servo_torque_limits(&e, 1.0, speed).unwrap();
            let note = if speed > limit + 1e-9 { " (beyond the velocity limit)" } else { "" };
            println!("  {speed:7.2} {:6.1} {hi:7.3} {:7.1}{note}", speed * GEAR / std::f64::consts::TAU, hi / R);
        }
    }
    // A fast move: the spool's lag behind its target.
    for (top, accel) in [(20.0, 200.0), (40.0, 400.0), (80.0, 800.0)] {
        let mut w = rig(0.3, 1.0, true);
        let lags = run(&mut w, top, accel, 0.3);
        let worst = lags.iter().fold(0.0f64, |m, x| m.max(x.abs()));
        let rms = (lags.iter().map(|x| x * x).sum::<f64>() / lags.len() as f64).sqrt();
        println!("move to {top} rad/s at {accel} rad/s² lifting 0.3 N·m: lag at the end {:.3} rad ({:.1} mm of line), worst {worst:.3} rad, RMS {rms:.3} rad",
            lags.last().unwrap(), lags.last().unwrap() * R * 1000.0);
    }
}
