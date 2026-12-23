//! A motor spool on a cable: the cable torque the solve hands the motor
//! (`ent::CABLE_LOAD_TORQUE`) for its current limit and torque-mode integration.
mod common;
use common::*;

const R: f64 = 0.03;
const HYBRID: f64 = 3.0;

/// A motor spool at the origin, axis z, whose line leaves its top towards an
/// anchor 1 m away along +x, pretensioned to 10 N. The line pulls the spool
/// about −z: its torque on the spool is −R·T.
fn spool_on_line(kind: f64, inertia: f64, torque_mode: bool, damping: f64) -> PhysicsWorld {
    let mut s = wheel(0, [0.0; 3], R, 0.0, inertia, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = 1.0;
    s[ent::POLE_PAIRS] = 50.0;
    s[ent::MOTOR_DAMPING] = 0.0;
    s[ent::MAX_SPEED] = 1e12; // maxSpeedRad: no back-EMF
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]); // no losses
    if torque_mode {
        s[ent::TORQUE_MODE] = 1.0;
        s[ent::TARGET_TORQUE] = 10.0 * R;
    }
    let anchor = fixed(1, [1.0, R, 0.0], 0.0);
    let segs = [Seg { a: 0, b: 1, rest: 0.999, pa: [0.0, R, 0.0], pb: [1.0, R, 0.0] }];
    let links = [(kind, false, 0.0), (ATTACHMENT, false, 0.0)];
    let mut w = world(vec![s, anchor], vec![path(&links, &segs, 1e4, damping)]);
    w.options[opt::GRAVITY + 1] = 0.0;
    w
}

#[test]
fn rolling_and_hybrid_ends_load_the_motor_with_the_cable_torque() {
    for kind in [ROLLING, HYBRID] {
        let mut w = spool_on_line(kind, 1e-5, false, 0.0);
        for _ in 0..400 {
            w.step(0.002).unwrap();
        }
        let t = tension(&mut w, 0, 0);
        let e = w.entities[0];
        assert!(t > 8.0, "{t}");
        // The drive holds the cable: equal and opposite torques at rest.
        assert!((e[ent::CABLE_LOAD_TORQUE] + R * t).abs() < 1e-3 * R * t, "kind {kind}: {} != {}", e[ent::CABLE_LOAD_TORQUE], -R * t);
        assert!((e[ent::DRIVE_TORQUE] + e[ent::CABLE_LOAD_TORQUE]).abs() < 1e-3 * R * t, "kind {kind}: {} vs {}", e[ent::DRIVE_TORQUE], e[ent::CABLE_LOAD_TORQUE]);
    }
}

#[test]
fn torque_mode_spool_settles_against_its_damped_line() {
    // A drive of R·10 N holds the line at 10 N. Kicked, the spool rings on
    // the line's stiffness and the line's damping settles it: the cable
    // torque pulls back on either kind of end, and its damping damps.
    for kind in [ROLLING, HYBRID] {
        let mut w = spool_on_line(kind, 1e-3, true, 50.0);
        w.entities[0][ent::ANGULAR_VELOCITY + 2] = 0.5;
        for _ in 0..2000 {
            w.step(0.0005).unwrap();
        }
        let t = tension(&mut w, 0, 0);
        assert!(w.entities[0][ent::ANGULAR_VELOCITY + 2].abs() < 1e-4, "kind {kind}: {}", w.entities[0][ent::ANGULAR_VELOCITY + 2]);
        assert!((t - 10.0).abs() < 0.01, "kind {kind}: {t}");
    }
}

/// A closed-loop motor spool (holding torque 0.05 N·m) whose line pays out
/// from its hybrid end to a mass hanging 1 m below, against Coulomb 0.01 and
/// Stribeck 0.02 N·m (Stribeck speed 0.5 rad/s) and windage 1e-4 N·m·s².
fn hanging(load: f64) -> PhysicsWorld {
    let mut s = wheel(0, [0.0; 3], R, 0.0, 1e-4, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = 0.05;
    s[ent::POLE_PAIRS] = 50.0;
    s[ent::MOTOR_DAMPING] = 0.0;
    s[ent::MAX_SPEED] = 1e12;
    s[ent::CLOSED_LOOP] = 1.0;
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[1e-4, 0.01, 0.02, 0.5, 0.0, 1.0]);
    let m = mass(1, [R, -1.0, 0.0], load / (R * G));
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [R, 0.0, 0.0], pb: [R, -1.0, 0.0] }];
    let links = [(HYBRID, false, 2.0), (ATTACHMENT, false, 0.0)];
    world(vec![s, m], vec![path(&links, &segs, 1e4, 10.0)])
}
fn kinetic(w: f64) -> f64 {
    1e-4 * w * w + 0.01 + 0.02 * (-w / 0.5).exp()
}

#[test]
fn yielding_motor_keeps_its_friction() {
    for substeps in [1, 4] {
        let dt = 0.002 / substeps as f64;
        // 5 mN·m more than the drive: the servo winds up to its limit while
        // the line slips, then static friction holds it.
        let mut w = hanging(0.055);
        for _ in 0..500 * substeps {
            w.step(dt).unwrap();
        }
        let held = w.entities[0][ent::ENCODER_ANGLE];
        for _ in 0..2000 * substeps {
            w.step(dt).unwrap();
        }
        assert!((w.entities[0][ent::ENCODER_ANGLE] - held).abs() < 1e-7, "{substeps}: {}", w.entities[0][ent::ENCODER_ANGLE] - held);
        // 50 mN·m more: the drive saturates after the solve and the line runs
        // out at the speed where the friction takes the excess.
        let mut w = hanging(0.1);
        for _ in 0..750 * substeps {
            w.step(dt).unwrap();
        }
        let e = w.entities[0];
        let excess = R * tension(&mut w, 0, 0) - 0.05;
        assert!(e[ent::ANGULAR_VELOCITY + 2].abs() > 0.1 && e[ent::DRIVE_TORQUE] == 0.05, "{substeps}: {} {}", e[ent::ANGULAR_VELOCITY + 2], e[ent::DRIVE_TORQUE]);
        assert!((kinetic(e[ent::ANGULAR_VELOCITY + 2].abs()) - excess).abs() < 1e-5, "{substeps}: {} at {} != {excess}", kinetic(e[ent::ANGULAR_VELOCITY + 2].abs()), e[ent::ANGULAR_VELOCITY + 2]);
    }
}

#[test]
fn servo_drive_stays_within_its_current_limit_when_the_load_steps() {
    // A closed-loop motor (holding torque 0.05 N·m) holds a soft line at
    // 1.4 N (0.042 N·m). Its target steps 0.00465 rad as the anchor moves
    // 2.78 mm away: the cable torque rises past last step's, and the drive the
    // solve ends with must still respect the current limit.
    let mut s = wheel(0, [0.0; 3], R, 0.0, 1e-5, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = 0.05;
    s[ent::POLE_PAIRS] = 50.0;
    s[ent::MOTOR_DAMPING] = 0.0;
    s[ent::MAX_SPEED] = 1e12;
    s[ent::CLOSED_LOOP] = 1.0;
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]); // no losses
    let anchor = fixed(1, [1.0, R, 0.0], 0.0);
    let segs = [Seg { a: 0, b: 1, rest: 1.0 / 1.014, pa: [0.0, R, 0.0], pb: [1.0, R, 0.0] }];
    let links = [(HYBRID, false, 0.0), (ATTACHMENT, false, 0.0)];
    let mut w = world(vec![s, anchor], vec![path(&links, &segs, 100.0, 0.0)]);
    w.options[opt::GRAVITY + 1] = 0.0;
    for _ in 0..1000 {
        w.step(0.002).unwrap();
    }
    w.entities[0][ent::COMMANDED_ANGLE] += 0.00465;
    w.entities[1][ent::POSITION] += 0.00278;
    // The host views these buffers, so the re-run must not move them.
    let buffers = (w.entities.as_ptr(), w.path_data(0).as_ptr());
    for i in 0..200 {
        w.step(0.002).unwrap();
        let drive = w.entities[0][ent::DRIVE_TORQUE];
        assert!(drive.abs() <= 0.05, "step {i}: drive {drive} N·m");
        assert!(buffers == (w.entities.as_ptr(), w.path_data(0).as_ptr()), "step {i}: buffers moved");
    }
    // The line ends under the limit and the drive holds it.
    let e = w.entities[0];
    assert!((e[ent::DRIVE_TORQUE] + e[ent::CABLE_LOAD_TORQUE]).abs() < 1e-5, "{} vs {}", e[ent::DRIVE_TORQUE], e[ent::CABLE_LOAD_TORQUE]);
}


/// A closed-loop motor spool A at the origin (axis z) pays a line out over
/// the top of a closed-loop motor wheel B, half a metre on and 0.1 m lower,
/// to an anchor 1 m away: in series, B holds the tension difference across
/// it. Both rotors are light (1e-7 kg·m²), so their drives follow a load
/// step within a step.
fn series(limits: [f64; 2]) -> PhysicsWorld {
    let motor = |id: usize, p: [f64; 3], limit: f64| {
        let mut s = wheel(id, p, R, 0.0, 1e-7, None);
        s[ent::COMPONENTS] += f64::from(comp::MOTOR);
        s[ent::HOLDING_TORQUE] = limit;
        s[ent::POLE_PAIRS] = 50.0;
        s[ent::MOTOR_DAMPING] = 0.0;
        s[ent::MAX_SPEED] = 1e12;
        s[ent::CLOSED_LOOP] = 1.0;
        s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]); // no losses
        s
    };
    let b = [0.5, -0.1, 0.0];
    let tangent = [0.5, R - 0.1, 0.0];
    let segs = [
        Seg { a: 0, b: 1, rest: 0.5, pa: [0.0, R, 0.0], pb: tangent },
        Seg { a: 1, b: 2, rest: 0.5, pa: tangent, pb: [1.0, R, 0.0] },
    ];
    let links = [(HYBRID, false, 0.0), (ROLLING, true, 0.0), (ATTACHMENT, false, 0.0)];
    let entities = vec![motor(0, [0.0; 3], limits[0]), motor(1, b, limits[1]), fixed(2, [1.0, R, 0.0], 0.0)];
    let mut w = world(entities, vec![path(&links, &segs, 1e4, 0.0)]);
    w.options[opt::GRAVITY + 1] = 0.0;
    w
}

#[test]
fn coupled_servos_all_stay_within_their_current_limits() {
    // The line settles at about 0.5 N, well inside both limits (A 0.062,
    // B 0.015 N·m). The anchor jumps 11–14 mm away and the line rings: B's
    // drive ends a step over its limit, and saturated, B yields and loads A
    // past its own, which a single re-run of the step left there.
    for jump in [0.011, 0.0125, 0.014] {
        let mut w = series([0.062, 0.015]);
        for _ in 0..2000 {
            w.step(0.002).unwrap();
        }
        w.entities[2][ent::POSITION] += jump;
        let buffers = (w.entities.as_ptr(), w.path_data(0).as_ptr());
        for i in 0..50 {
            w.step(0.002).unwrap();
            for k in 0..2 {
                let (drive, limit) = (w.entities[k][ent::DRIVE_TORQUE], w.entities[k][ent::HOLDING_TORQUE]);
                assert!(drive.abs() <= limit * (1.0 + 1e-9), "jump {jump}, step {i}: motor {k} drive {drive} > {limit} N·m");
            }
            assert!(buffers == (w.entities.as_ptr(), w.path_data(0).as_ptr()), "step {i}: buffers moved");
        }
    }
}

#[test]
fn overloaded_open_loop_motor_leaves_its_detent() {
    // At 0.1 N m the hanging load exceeds both 0.05 N m holding torque
    // and breakaway friction. The rotor must pay out past an electrical
    // period under a bounded electromagnetic torque, at either timestep.
    for dt in [0.002, 0.001] {
        let mut w = hanging(0.1);
        w.entities[0][ent::CLOSED_LOOP] = 0.0;
        for _ in 0..(0.4 / dt) as usize {
            w.step(dt).unwrap();
            assert!(w.entities[0][ent::DRIVE_TORQUE].abs() <= 0.05 + 1e-12);
        }
        assert!(w.entities[0][ent::ENCODER_ANGLE].abs() > 2.0 * PI / 50.0);
    }
}

#[test]
fn a_loaded_open_loop_motor_bounds_the_field_separately_from_damping() {
    let mut w = hanging(0.1);
    w.entities[0][ent::CLOSED_LOOP] = 0.0;
    w.entities[0][ent::MOTOR_DAMPING] = 0.011;
    for _ in 0..200 {
        w.step(0.002).unwrap();
        let e = &w.entities[0];
        let field = e[ent::DRIVE_TORQUE] + e[ent::MOTOR_DAMPING] * e[ent::ANGULAR_VELOCITY + 2];
        assert!(field.abs() <= e[ent::HOLDING_TORQUE] + 1e-12, "{field} N m");
    }
    assert!(w.entities[0][ent::ENCODER_ANGLE].abs() > 2.0 * PI / 50.0);
}

#[test]
fn an_unexpected_cable_load_breaks_static_friction_in_the_same_step() {
    // At rest the last reported torque is zero. The first cable solve
    // pulls with 0.30 N m if held, far above 0.005 N m of breakaway.
    let mut w = spool_on_line(HYBRID, 5e-5, false, 0.0);
    let s = &mut w.entities[0];
    s[ent::MOTOR_DAMPING] = 0.011;
    s[ent::COULOMB_FRICTION] = 0.002;
    s[ent::STICTION_TORQUE] = 0.003;
    w.step(0.002).unwrap();
    let e = &w.entities[0];
    assert!(e[ent::ANGULAR_VELOCITY + 2] < -0.1);
    assert!(e[ent::CABLE_LOAD_TORQUE] < -0.005);
}

#[test]
fn an_open_loop_motor_follows_a_target_that_turns_steps_per_frame() {
    // At 40 rad/s (6.4 rev/s) the target turns 0.08 rad, 2.5 full steps,
    // per 2 ms step. A driver issues those steps through the step, so a
    // motor with torque to spare (0.2 N m against at most 0.07 N m of load,
    // friction and acceleration) follows the trapezoid, lifting or lowering.
    let (accel, top, cruise, dt) = (200.0, 40.0, 0.1, 0.002);
    let ramp = top / accel;
    let profile = |t: f64| {
        let total = 2.0 * ramp + cruise;
        let t = t.clamp(0.0, total);
        let up = 0.5 * accel * t.min(ramp).powi(2) + top * (t - ramp).clamp(0.0, cruise);
        let down = (t - ramp - cruise).max(0.0);
        up + top * down - 0.5 * accel * down.powi(2)
    };
    for sign in [1.0, -1.0] {
        let mut w = hanging(0.02);
        let s = &mut w.entities[0];
        s[ent::CLOSED_LOOP] = 0.0;
        s[ent::HOLDING_TORQUE] = 0.2;
        s[ent::WINDAGE] = 0.0;
        for _ in 0..100 {
            w.step(dt).unwrap();
        }
        let start = w.entities[0][ent::COMMANDED_ANGLE];
        for i in 1..=350 {
            w.entities[0][ent::COMMANDED_ANGLE] = start + sign * profile(i as f64 * dt);
            w.step(dt).unwrap();
        }
        let e = w.entities[0];
        assert_eq!(e[ent::MISSED_STEPS], 0.0, "sign {sign}: slipped {} electrical cycles", e[ent::MISSED_STEPS]);
        assert!((e[ent::COMMANDED_ANGLE] - start - sign * profile(1.0)).abs() < 1e-12);
    }
}
