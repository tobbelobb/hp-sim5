use hp_sim5_cable_solver::{
    engine::{PhysicsWorld, HEADER, LINK, SEGMENT},
    layout::{component as comp, entity as ent, link, options as opt, path as hdr, segment as seg},
    Entity,
};

fn entity(id: f64, x: f64) -> Entity {
    let mut e = [0.0; ent::LEN];
    e[ent::POSITION] = x;
    for i in [6, 13, 20, 24, 82, 89, 96, 100] {
        e[i] = 1.0;
    }
    e[ent::PARENT] = -1.0;
    e[ent::HAS_POSITION..=ent::HAS_PREV_ORIENTATION].fill(1.0);
    e[ent::SPOOL_AXIS_LOCAL..ent::SPOOL_AXIS_LOCAL + 3].copy_from_slice(&[0.0, 0.0, 1.0]);
    e[ent::PHYSICAL_MASS] = f64::NAN;
    e[ent::WINDAGE..=ent::COGGING_PERIODS].fill(f64::NAN);
    e[ent::MISSED_STEP_ENCODER_OFFSET] = f64::NAN;
    e[ent::WINDING_CURRENT..ent::WINDING_CURRENT + 2].fill(f64::NAN);
    e[ent::ECS_ID] = id;
    e
}
fn world(entities: Vec<Entity>, paths: Vec<Vec<f64>>) -> PhysicsWorld {
    let mut w = PhysicsWorld::new(entities, paths);
    w.options[opt::LAYERING..=opt::CLAMP_REST_LENGTH].fill(1.0);
    w.options[opt::HYBRID_LINK_STATES] = 1.0;
    w.options[9] = -1.0;
    w.options[opt::HYSTERESIS_FRACTION] = 1e8;
    w.options[opt::HYSTERESIS_RECOVERY_TIME..=opt::OPEN_LOOP_TORQUE_SCALE].fill(1.0);
    w.options[opt::DEFAULT_PLANE_NORMAL + 2] = 1.0;
    w
}

#[test]
fn continuing_native_world_integrates_and_accepts_edits() {
    let mut e = entity(0.0, 0.0);
    e[ent::COMPONENTS] = (comp::VEL | comp::GRAVITY | comp::MASS) as f64; // velocity, gravity, mass
    e[ent::MASS] = 1.0;
    let mut w = world(vec![e], vec![]);
    w.options[opt::GRAVITY + 2] = -9.81;
    for _ in 0..100 {
        w.step(0.002).unwrap();
    }
    assert!((w.entities[0][ent::VELOCITY + 2] + 1.962).abs() < 1e-11);
    assert!((w.entities[0][ent::POSITION + 2] + 0.198162).abs() < 1e-11);
    w.entities[0][ent::POSITION] = 5.0;
    w.entities[0][ent::VELOCITY] = 2.0;
    w.step(0.002).unwrap();
    assert!((w.entities[0][ent::POSITION] - 5.004).abs() < 1e-12);
}

#[test]
fn native_cable_solve_retains_lengths_and_forces() {
    let mut a = entity(0.0, 0.0);
    let mut b = entity(1.0, 3.0);
    for e in [&mut a, &mut b] {
        e[ent::COMPONENTS] = f64::from(comp::MASS);
        e[ent::MASS] = 1.0;
    }
    // One segment and two attachment links, using the current packed ABI.
    let segment = HEADER + 2 * LINK;
    let mut path = vec![0.0; segment + SEGMENT];
    path[hdr::COUNT] = 1.0;
    path[hdr::ID] = 3.0;
    path[hdr::STIFFNESS_PER_LENGTH] = f64::INFINITY;
    path[hdr::TOTAL_REST_LENGTH] = 1.0;
    for li in 0..2 {
        path[HEADER + li * LINK + link::KNOT_ANGLE] = f64::NAN;
    }
    path[segment + seg::ID] = 2.0;
    path[segment + seg::ENTITY_A] = 0.0;
    path[segment + seg::ENTITY_B] = 1.0;
    path[segment + seg::REST] = 1.0;
    path[segment + seg::POINT_B] = 3.0;
    let mut w = world(vec![a, b], vec![path]);
    w.step(1.0).unwrap();
    assert_eq!(w.entities[0][ent::POSITION], 1.0);
    assert_eq!(w.entities[1][ent::POSITION], 2.0);
    let data = w.path_data(0);
    assert_eq!(data[segment + seg::REST], 1.0);
    assert_eq!(data[segment + seg::TENSION], 1.0);
    assert_eq!(data[hdr::TOTAL_REST_LENGTH], 1.0);
    for _ in 0..10 {
        w.step(1.0).unwrap();
    }
    assert_eq!(w.entities[0][ent::POSITION], 1.0);
}

#[test]
fn native_position_and_torque_motors_use_the_same_core() {
    let mut e = entity(0.0, 0.0);
    e[ent::COMPONENTS] = (comp::OMEGA | comp::SPOOL | comp::MOTOR | comp::INERTIA) as f64;
    e[ent::INERTIA..ent::INERTIA + 9].copy_from_slice(&[0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1]);
    e[ent::INV_INERTIA..ent::INV_INERTIA + 9].copy_from_slice(&[10.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 10.0]);
    e[ent::HOLDING_TORQUE] = 0.5;
    e[ent::POLE_PAIRS] = 50.0;
    e[ent::MOTOR_DAMPING] = 0.01;
    e[ent::MAX_SPEED] = 600.0;
    e[ent::CLOSED_LOOP] = 1.0;
    e[ent::HAS_ENCODER] = 1.0;
    let mut w = world(vec![e], vec![]);
    // A closed-loop servo engages where the rotor is, then moves the unloaded
    // rotor to its commanded angle.
    w.step(0.002).unwrap();
    w.entities[0][ent::COMMANDED_ANGLE] = 0.1;
    for _ in 0..5000 {
        w.step(0.002).unwrap();
    }
    assert!((w.entities[0][ent::ENCODER_ANGLE] - 0.1).abs() < 1e-4);
    w.entities[0][ent::TORQUE_MODE] = 1.0;
    w.entities[0][ent::TARGET_TORQUE] = 0.2;
    w.step(0.002).unwrap();
    assert!(w.entities[0][ent::ANGULAR_VELOCITY + 2] > 0.0);
    let mut independent = world(vec![entity(0.0, 0.0)], vec![]);
    independent.step(0.002).unwrap();
    assert_eq!(independent.entities[0][ent::ENCODER_ANGLE], 0.0);
}

#[test]
fn encoder_steps_with_large_accumulated_angles() {
    let mut e = entity(0.0, 0.0);
    e[ent::COMPONENTS] = f64::from(comp::SPOOL); // spool
    e[ent::HAS_ENCODER] = 1.0; // encoder
    let mut w = world(vec![e], vec![]);
    for angle in [1e6, -1e6, 1e18, -1e18] {
        w.entities[0][ent::ENCODER_ANGLE] = angle;
        w.step(0.002).unwrap();
        assert!(w.entities[0][ent::ENCODER_ANGLE].is_finite());
        assert!((w.entities[0][ent::ENCODER_ANGLE] - angle).abs() <= std::f64::consts::PI);
    }
}

#[test]
fn encoder_unwrap_preserves_turns_across_phase_boundary() {
    let mut e = entity(0.0, 0.0);
    e[ent::COMPONENTS] = f64::from(comp::SPOOL);
    e[ent::HAS_ENCODER] = 1.0;
    let mut w = world(vec![e], vec![]);
    let pi = std::f64::consts::PI;
    let tau = 2.0 * pi;
    for reference in [-100.0, -tau, 0.0, tau, 100.0] {
        for angle in [-pi + 0.01, -0.2, 0.0, 0.2, pi - 0.01] {
            w.entities[0][ent::ENCODER_ANGLE] = reference;
            w.entities[0][ent::ORIENTATION..ent::ORIENTATION + 4].copy_from_slice(&[0.0, 0.0, (angle / 2.0).sin(), (angle / 2.0).cos()]);
            let mut expected = angle;
            while expected - reference > pi { expected -= tau; }
            while expected - reference < -pi { expected += tau; }
            w.step(0.002).unwrap();
            assert!((w.entities[0][ent::ENCODER_ANGLE] - expected).abs() < 1e-12);
        }
    }
}

// One motor model in every mode (PHYSICS_implementation_map.md, A3): the
// rotor's passive losses are the same, only the drive differs, and the drive
// reads back its own torque k_t·I (`ent::DRIVE_TORQUE`), not the losses.
const DT: f64 = 0.002;
fn motor(inertia: f64) -> Entity {
    let mut e = entity(0.0, 0.0);
    e[ent::COMPONENTS] = (comp::OMEGA | comp::SPOOL | comp::MOTOR | comp::INERTIA) as f64;
    for i in [25, 29, 33] {
        e[i] = inertia;
        e[i + 9] = 1.0 / inertia;
    }
    e[ent::HAS_ENCODER] = 1.0;
    e[ent::HOLDING_TORQUE] = 0.5;
    e[ent::POLE_PAIRS] = 50.0;
    e[ent::MOTOR_DAMPING] = 0.02;
    e[ent::MAX_SPEED] = 600.0; // maxSpeedRad
    e
}
fn friction(e: &Entity, w: f64) -> f64 {
    (e[ent::COULOMB_FRICTION] + e[ent::STICTION_TORQUE] * (-w.abs() / e[ent::STICTION_SPEED]).exp()) * w / (w.abs() + 1e-3)
}

#[test]
fn open_loop_motor_lags_against_its_friction() {
    let speed = 2.0;
    for coulomb in [0.0, 1.0] {
        let mut e = motor(1e-3);
        e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.01, 0.02, 0.5, 0.0, f64::NAN]);
        e[ent::COULOMB_FRICTION] *= coulomb;
        e[ent::STICTION_TORQUE] *= coulomb;
        let mut w = world(vec![e], vec![]);
        for _ in 0..3000 {
            w.entities[0][ent::COMMANDED_ANGLE] += speed * DT;
            w.step(DT).unwrap();
        }
        let e = w.entities[0];
        // The field turns with the rotor through each step, so the rotor
        // keeps a fixed lag behind the target, where the detent torque
        // balances the drive's damping and the friction.
        let load = friction(&e, speed) + e[ent::MOTOR_DAMPING] * speed;
        let mid = (load / e[ent::HOLDING_TORQUE]).asin() / e[ent::POLE_PAIRS];
        let lag = e[ent::COMMANDED_ANGLE] - e[ent::ENCODER_ANGLE];
        assert!((lag - mid).abs() < 1e-3 * mid, "{lag} != {mid}");
        // The drive reads back what it supplies, not the losses themselves.
        assert!((e[ent::DRIVE_TORQUE] - friction(&e, speed)).abs() < 1e-4, "{}", e[ent::DRIVE_TORQUE]);
    }
}

#[test]
fn open_loop_motor_holds_where_detent_and_cogging_balance() {
    // Without friction exactly at the balance; with the default friction
    // (breakaway 0.005·H) wherever the rotor stops within it.
    for (friction, band) in [(0.0, 1e-9), (1.0, 0.0025f64)] {
        for target in [0.003, 0.25, 1.0] {
            let mut e = motor(1e-4);
            e[ent::COULOMB_FRICTION] = 0.001 * friction;
            e[ent::STICTION_TORQUE] = 0.0015 * friction;
            e[ent::COGGING_TORQUE] = 0.05; // coggingTorque
            e[ent::COGGING_PERIODS] = 3.0; // coggingFreq
            e[ent::COMMANDED_ANGLE] = target;
            e[ent::ORIENTATION..ent::ORIENTATION + 4].copy_from_slice(&[0.0, 0.0, (target / 2.0).sin(), (target / 2.0).cos()]);
            let mut w = world(vec![e], vec![]);
            for _ in 0..3000 {
                w.step(DT).unwrap();
            }
            // H·sin(p(θ − t)) + C·sin(fθ) = 0, by Newton from the target.
            let residual = |x: f64| 0.5 * (50.0 * (x - target)).sin() + 0.05 * (3.0 * x).sin();
            let mut x = target;
            for _ in 0..20 {
                x -= residual(x) / (25.0 * (50.0 * (x - target)).cos() + 0.15 * (3.0 * x).cos());
            }
            let angle = w.entities[0][ent::ENCODER_ANGLE];
            assert!(residual(angle).abs() <= band.max(1e-7), "{} at {angle} ({x})", residual(angle));
            if friction == 0.0 {
                assert!((angle - x).abs() < band, "{angle} != {x}");
            }
        }
    }
}

#[test]
fn held_rotor_does_not_creep_and_a_stiff_one_does_not_chatter() {
    for (holding, inertia) in [(0.5, 1e-4), (50.0, 1e-5)] {
        let mut e = motor(inertia);
        e[ent::HOLDING_TORQUE] = holding;
        e[ent::COGGING_TORQUE] = 0.0;
        e[ent::ANGULAR_VELOCITY..ent::ANGULAR_VELOCITY + 3].copy_from_slice(&[0.0, 0.0, 3.0]);
        let mut w = world(vec![e], vec![]);
        for _ in 0..1000 {
            w.step(DT).unwrap();
        }
        // Static friction (breakaway 0.005·H) holds it within its band of
        // the target, where it stays.
        let held = w.entities[0][ent::ENCODER_ANGLE];
        assert!(held.abs() <= 0.005 / 50.0, "{held}");
        for _ in 0..100 {
            w.step(DT).unwrap();
            assert!((w.entities[0][ent::ENCODER_ANGLE] - held).abs() < 1e-9, "{}", w.entities[0][ent::ENCODER_ANGLE]);
            assert!(w.entities[0][ent::ANGULAR_VELOCITY + 2].abs() < 1e-9, "{}", w.entities[0][ent::ANGULAR_VELOCITY + 2]);
        }
    }
}

#[test]
fn torque_mode_balances_losses_and_reads_back_its_electric_torque() {
    for omega in [-50.0, -0.3, 0.0, 2e-4, 7.0] {
        let mut e = motor(1e-3);
        e[ent::TORQUE_MODE] = 1.0;
        e[ent::TARGET_TORQUE] = 0.2;
        e[ent::ANGULAR_VELOCITY..ent::ANGULAR_VELOCITY + 3].copy_from_slice(&[0.0, 0.0, omega]);
        let mut w = world(vec![e], vec![]);
        w.step(DT).unwrap();
        let e = w.entities[0];
        // Check the impulse balance using the measured end speed. Electric
        // torque readback must exclude the passive losses.
        let end = e[ent::ANGULAR_VELOCITY + 2];
        let angle = omega * DT;
        let electric = 0.2 * (1.0 - omega.abs() / 600.0) - 0.5 / 600.0 * omega;
        let windage = -0.02 * 1e-3 * end * omega.abs();
        let stribeck = -(0.001 + 0.0015 * (-omega.abs()).exp()) * (end / (end.abs() + 1e-3));
        let cogging = -0.005 * (50.0 * angle).sin();
        let expected = omega + (electric + windage + stribeck + cogging) / 1e-3 * DT;
        assert!((e[ent::ANGULAR_VELOCITY + 2] - expected).abs() < 1e-12 * (1.0 + omega.abs()), "{} != {expected}", e[ent::ANGULAR_VELOCITY + 2]);
        assert!((e[ent::DRIVE_TORQUE] - electric).abs() < 1e-15, "{} != {electric}", e[ent::DRIVE_TORQUE]);
    }
}

#[test]
fn servo_reads_back_the_torque_it_needs_against_friction() {
    let speed = 2.0;
    let mut e = motor(1e-3);
    e[ent::CLOSED_LOOP] = 1.0; // closedLoop
    e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.01, 0.02, 0.5, 0.0, f64::NAN]);
    let mut w = world(vec![e], vec![]);
    for _ in 0..5000 {
        w.entities[0][ent::COMMANDED_ANGLE] += speed * DT;
        w.step(DT).unwrap();
    }
    let e = w.entities[0];
    // The integrator removes the lag at the step's start; the current it
    // holds is the friction.
    let lag = e[ent::COMMANDED_ANGLE] - (e[ent::ENCODER_ANGLE] - speed * DT);
    assert!(lag.abs() < 1e-6, "{lag}");
    assert!((e[ent::DRIVE_TORQUE] - friction(&e, speed)).abs() < 1e-4, "{}", e[ent::DRIVE_TORQUE]);
}

#[test]
fn servo_drive_stays_within_its_current_limit() {
    // A 1 rad step, with the default losses: the drive the rotor ends each
    // step with (`ent::DRIVE_TORQUE`) never exceeds the holding torque.
    for substeps in [1, 4] {
        let dt = DT / substeps as f64;
        for inertia in [1e-5, 1e-4] {
            let mut e = motor(inertia);
            e[ent::CLOSED_LOOP] = 1.0;
            let mut w = world(vec![e], vec![]);
            w.step(dt).unwrap();
            w.entities[0][ent::COMMANDED_ANGLE] = 1.0;
            let mut peak = 0.0f64;
            for _ in 0..500 * substeps {
                w.step(dt).unwrap();
                peak = peak.max(w.entities[0][ent::DRIVE_TORQUE].abs());
            }
            assert!(peak <= 0.5 * (1.0 + 1e-9), "{substeps} substeps, {inertia}: {peak}");
            assert!((w.entities[0][ent::ENCODER_ANGLE] - 1.0).abs() < 1e-3, "{}", w.entities[0][ent::ENCODER_ANGLE]);
        }
    }
}

/// A closed-loop motor driven at its current limit towards a far target,
/// against Coulomb 0.01 and Stribeck 0.02 N·m (breakaway 0.03 N·m, Stribeck
/// speed 0.5 rad/s) and windage 1e-4 N·m·s²: a constant torque on a
/// frictional rotor.
fn saturated(holding: f64) -> PhysicsWorld {
    let mut e = motor(1e-4);
    e[ent::CLOSED_LOOP] = 1.0;
    e[ent::HOLDING_TORQUE] = holding;
    e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[1e-4, 0.01, 0.02, 0.5, 0.0, f64::NAN]);
    let mut w = world(vec![e], vec![]);
    w.step(DT).unwrap();
    w.entities[0][ent::COMMANDED_ANGLE] = 1e3;
    w
}
fn kinetic(w: f64) -> f64 {
    1e-4 * w * w + 0.01 + 0.02 * (-w / 0.5).exp()
}

#[test]
fn static_friction_holds_below_breakaway_and_slides_above_it() {
    for substeps in [1, 4] {
        let dt = DT / substeps as f64;
        // Half the breakaway torque, held for 10 s: no drift.
        let mut w = saturated(0.015);
        for _ in 0..5000 * substeps {
            w.step(dt).unwrap();
        }
        assert!(w.entities[0][ent::ENCODER_ANGLE].abs() < 1e-7, "{}", w.entities[0][ent::ENCODER_ANGLE]);
        // Above it, starting from rest the rotor feels the Coulomb and Stribeck
        // friction of the speed it reaches, and settles where its kinetic
        // friction balances the drive.
        let mut w = saturated(0.1);
        w.step(dt).unwrap();
        let w1 = w.entities[0][ent::ANGULAR_VELOCITY + 2];
        let start = 0.1 - 1e-4 * w1 / dt;
        let friction = kinetic(w1) - 1e-4 * w1 * w1; // windage at the start speed, 0
        assert!((start - friction).abs() < 1e-9 * 0.1, "{start} != {friction}");
        for _ in 0..1000 * substeps {
            w.step(dt).unwrap();
        }
        let speed = w.entities[0][ent::ANGULAR_VELOCITY + 2];
        assert!((kinetic(speed) - 0.1).abs() < 1e-9, "{} at {speed}", kinetic(speed));
        assert_eq!(w.entities[0][ent::DRIVE_TORQUE], 0.1);
    }
}

#[test]
fn cogging_does_no_net_work() {
    // No drive or losses: rotor energy plus cogging potential never grows,
    // step by step, while the rotor turns through many cogging periods. The
    // step loses ½I·Δω² (θ advances by the end speed): 60 % in 2 s at one
    // substep, 13 % at four.
    for (substeps, turned) in [(1, 18.0), (4, 40.0)] {
        let dt = DT / substeps as f64;
        let mut e = motor(1e-4);
        e[ent::HOLDING_TORQUE] = 0.0;
        e[ent::MOTOR_DAMPING] = 0.0;
        e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.05, 3.0]);
        e[ent::ANGULAR_VELOCITY..ent::ANGULAR_VELOCITY + 3].copy_from_slice(&[0.0, 0.0, 30.0]);
        let mut w = world(vec![e], vec![]);
        let energy = |e: &Entity| 0.5e-4 * e[ent::ANGULAR_VELOCITY + 2] * e[ent::ANGULAR_VELOCITY + 2] + 0.05 / 3.0 * (1.0 - (3.0 * e[ent::ENCODER_ANGLE]).cos());
        let mut last = energy(&w.entities[0]);
        for _ in 0..1000 * substeps {
            w.step(dt).unwrap();
            let now = energy(&w.entities[0]);
            assert!(now <= last * (1.0 + 1e-12), "{now} > {last}");
            last = now;
        }
        assert!(w.entities[0][ent::ENCODER_ANGLE] > turned, "{}", w.entities[0][ent::ENCODER_ANGLE]);
    }
    // A light rotor on strong, fine cogging (0.1 N·m, 50 periods, 1e-6
    // kg·m²) at 2 ms: the swept mean's fixed point does not converge.
    let mut e = motor(1e-6);
    e[ent::HOLDING_TORQUE] = 0.0;
    e[ent::MOTOR_DAMPING] = 0.0;
    e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.1, 50.0]);
    e[ent::ANGULAR_VELOCITY..ent::ANGULAR_VELOCITY + 3].copy_from_slice(&[0.0, 0.0, 1.0]);
    let mut w = world(vec![e], vec![]);
    let energy = |e: &Entity| 0.5e-6 * e[ent::ANGULAR_VELOCITY + 2] * e[ent::ANGULAR_VELOCITY + 2] + 0.1 / 50.0 * (1.0 - (50.0 * e[ent::ENCODER_ANGLE]).cos());
    let mut last = energy(&w.entities[0]);
    for i in 0..1000 {
        w.step(DT).unwrap();
        let now = energy(&w.entities[0]);
        assert!(now <= last * (1.0 + 1e-12), "step {i}: {now} > {last}");
        last = now;
    }
}

#[test]
fn windage_alone_slows_a_position_mode_rotor() {
    // dω/dt = −kω|ω|/I: ω = ω₀/(1 + kω₀t/I), exactly at any step.
    for substeps in [1, 4] {
        let dt = DT / substeps as f64;
        let mut e = motor(1e-4);
        e[ent::HOLDING_TORQUE] = 0.0;
        e[ent::MOTOR_DAMPING] = 0.0;
        e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[1e-6, 0.0, 0.0, 1.0, 0.0, 1.0]);
        e[ent::ANGULAR_VELOCITY..ent::ANGULAR_VELOCITY + 3].copy_from_slice(&[0.0, 0.0, 100.0]);
        let mut w = world(vec![e], vec![]);
        for _ in 0..500 * substeps {
            w.step(dt).unwrap();
        }
        let expected = 100.0 / (1.0 + 1e-6 * 100.0 * 1.0 / 1e-4);
        assert!((w.entities[0][ent::ANGULAR_VELOCITY + 2] - expected).abs() < 1e-12 * expected, "{}", w.entities[0][ent::ANGULAR_VELOCITY + 2]);
        assert_eq!(w.entities[0][ent::DRIVE_TORQUE], 0.0);
    }
}

#[test]
fn restoring_an_open_loop_field_cannot_pump_the_rotor() {
    // HP3, 1 N m and 50 pole pairs. Re-energize a stopped rotor anywhere
    // in the electrical cycle and hold the command constant. The rotor can
    // only draw on the energy of the newly applied field.
    for offset in [0.04, 0.02, 0.03, 0.05, 0.055, 0.06] {
        for speed in [0.0, -2.284, 5.0, -20.0, 40.0] {
            let mut e = motor(5e-5);
            e[ent::HOLDING_TORQUE] = 1.0;
            e[ent::MOTOR_DAMPING] = 0.011;
            e[ent::COMMANDED_ANGLE] = offset;
            e[ent::ANGULAR_VELOCITY + 2] = speed;
            // Isolate the drive and its back-EMF damper.
            e[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]);
            let mut w = world(vec![e], vec![]);
            let energy = |e: &Entity| {
                0.5 * 5e-5 * e[ent::ANGULAR_VELOCITY + 2].powi(2)
                    + (1.0 - (50.0 * (e[ent::ENCODER_ANGLE] - offset)).cos()) / 50.0
            };
            let mut last = energy(&e);
            for tick in 1..=100 {
                w.step(DT).unwrap();
                let now = energy(&w.entities[0]);
                assert!(now <= last + 1e-12, "offset {offset}, speed {speed}, tick {tick}: {last} -> {now} J");
                last = now;
            }
            assert!(last < 1e-10, "offset {offset}, speed {speed}: {last} J left");
        }
    }
}

#[test]
fn an_unpowered_rotor_keeps_damping_at_the_accepted_speed() {
    // At this inertia explicit damping would alternate signs and grow.
    let mut e = motor(1e-5);
    e[ent::HOLDING_TORQUE] = 0.0;
    e[ent::MOTOR_DAMPING] = 0.011;
    e[ent::WINDAGE] = 0.0;
    e[ent::ANGULAR_VELOCITY + 2] = 10.0;
    let mut w = world(vec![e], vec![]);
    for _ in 0..10 {
        let start = w.entities[0][ent::ANGULAR_VELOCITY + 2];
        w.step(DT).unwrap();
        let e = &w.entities[0];
        let speed = e[ent::ANGULAR_VELOCITY + 2];
        assert!(speed > 0.0 && speed < start);
        assert!((e[ent::DRIVE_TORQUE] + e[ent::MOTOR_DAMPING] * speed).abs() < 1e-12);
    }
}

#[test]
fn torque_free_tumbling_conserves_world_momentum_and_energy() {
    for speed in [5.0, 250.0] {
        let mut e = entity(0.0, 0.0);
        e[ent::COMPONENTS] = (comp::BODY | comp::OMEGA | comp::INERTIA) as f64;
        e[ent::ROTATES] = 1.0;
        for (i, inertia) in [1.0, 1.0, 2.0].into_iter().enumerate() {
            e[ent::INERTIA + 4 * i] = inertia;
            e[ent::INV_INERTIA + 4 * i] = 1.0 / inertia;
        }
        e[ent::ANGULAR_VELOCITY] = speed;
        e[ent::ANGULAR_VELOCITY + 2] = speed;
        let mut w = world(vec![e], vec![]);
        for _ in 0..500 {
            w.step(0.002).unwrap();
            let e = &w.entities[0];
            let q = &e[ent::ORIENTATION..];
            let omega = &e[ent::ANGULAR_VELOCITY..];
            // I_world = identity + n nᵀ for the rotated symmetry axis n.
            let n = [
                2.0 * (q[0] * q[2] + q[1] * q[3]),
                2.0 * (q[1] * q[2] - q[0] * q[3]),
                1.0 - 2.0 * (q[0] * q[0] + q[1] * q[1]),
            ];
            let axial = (0..3).map(|i| n[i] * omega[i]).sum::<f64>();
            let momentum = [0, 1, 2].map(|i| omega[i] + axial * n[i]);
            for (l, expected) in momentum.iter().zip([speed, 0.0, 2.0 * speed]) {
                assert!((l - expected).abs() < 1e-9 * speed);
            }
            let twice_energy = (0..3).map(|i| momentum[i] * omega[i]).sum::<f64>();
            assert!((twice_energy / (3.0 * speed * speed) - 1.0).abs() < 1e-9);
        }
    }
}
