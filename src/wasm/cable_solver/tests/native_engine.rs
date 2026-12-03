use hp_sim5_cable_solver::{
    engine::{PhysicsWorld, HEADER, LINK, SEGMENT},
    Entity,
};

fn entity(id: f64, x: f64) -> Entity {
    let mut e = [0.0; 160];
    e[0] = x;
    for i in [6, 13, 20, 24, 82, 89, 96, 100] {
        e[i] = 1.0;
    }
    e[50] = -1.0;
    e[51..55].fill(1.0);
    e[76..79].copy_from_slice(&[0.0, 0.0, 1.0]);
    e[106] = f64::NAN;
    e[115..121].fill(f64::NAN);
    e[127] = f64::NAN;
    e[128] = id;
    e
}
fn world(entities: Vec<Entity>, paths: Vec<Vec<f64>>) -> PhysicsWorld {
    let mut w = PhysicsWorld::new(entities, paths);
    w.options[3..6].fill(1.0);
    w.options[8] = 1.0;
    w.options[9] = -1.0;
    w.options[11] = 1e8;
    w.options[12..14].fill(1.0);
    w.options[18] = 1.0;
    w
}

#[test]
fn continuing_native_world_integrates_and_accepts_edits() {
    let mut e = entity(0.0, 0.0);
    e[75] = (1 | 4 | 128) as f64; // velocity, gravity, mass
    e[124] = 1.0;
    let mut w = world(vec![e], vec![]);
    w.options[2] = -9.81;
    for _ in 0..100 {
        w.step(0.002).unwrap();
    }
    assert!((w.entities[0][72 - 1] + 1.962).abs() < 1e-11);
    assert!((w.entities[0][2] + 0.198162).abs() < 1e-11);
    w.entities[0][0] = 5.0;
    w.entities[0][69] = 2.0;
    w.step(0.002).unwrap();
    assert!((w.entities[0][0] - 5.004).abs() < 1e-12);
}

#[test]
fn native_cable_solve_retains_lengths_and_forces() {
    let mut a = entity(0.0, 0.0);
    let mut b = entity(1.0, 3.0);
    for e in [&mut a, &mut b] {
        e[75] = 128.0;
        e[124] = 1.0;
    }
    // One segment and two attachment links, using the current packed ABI.
    let segment = HEADER + 2 * LINK;
    let mut path = vec![0.0; segment + SEGMENT];
    path[0] = 1.0;
    path[1] = 3.0;
    path[2] = f64::INFINITY;
    path[5] = 1.0;
    path[7] = 1.0;
    for link in 0..2 {
        path[HEADER + link * LINK + 3] = f64::NAN;
    }
    path[segment..].copy_from_slice(&[
        2.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    ]);
    let mut w = world(vec![a, b], vec![path]);
    w.step(1.0).unwrap();
    assert_eq!(w.entities[0][0], 1.0);
    assert_eq!(w.entities[1][0], 2.0);
    let data = w.path_data(0);
    assert_eq!(data[segment + 3], 1.0);
    assert_eq!(data[segment + 11], 1.0);
    assert_eq!(data[7], 1.0);
    for _ in 0..10 {
        w.step(1.0).unwrap();
    }
    assert_eq!(w.entities[0][0], 1.0);
}

#[test]
fn native_position_and_torque_motors_use_the_same_core() {
    let mut e = entity(0.0, 0.0);
    e[75] = (2 | 8 | 16 | 64) as f64;
    e[25..34].copy_from_slice(&[0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1]);
    e[34..43].copy_from_slice(&[10.0, 0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 10.0]);
    e[109] = 0.5;
    e[110] = 50.0;
    e[111] = 0.01;
    e[112] = 600.0;
    e[113] = 1.0;
    e[67] = 1.0;
    let mut w = world(vec![e], vec![]);
    // A closed-loop servo engages where the rotor is, then moves the unloaded
    // rotor to its commanded angle.
    w.step(0.002).unwrap();
    w.entities[0][107] = 0.1;
    for _ in 0..5000 {
        w.step(0.002).unwrap();
    }
    assert!((w.entities[0][66] - 0.1).abs() < 1e-4);
    w.entities[0][57] = 1.0;
    w.entities[0][114] = 0.2;
    w.step(0.002).unwrap();
    assert!(w.entities[0][74] > 0.0);
    let mut independent = world(vec![entity(0.0, 0.0)], vec![]);
    independent.step(0.002).unwrap();
    assert_eq!(independent.entities[0][66], 0.0);
}

#[test]
fn encoder_steps_with_large_accumulated_angles() {
    let mut e = entity(0.0, 0.0);
    e[75] = 8.0; // spool
    e[67] = 1.0; // encoder
    let mut w = world(vec![e], vec![]);
    for angle in [1e6, -1e6, 1e18, -1e18] {
        w.entities[0][66] = angle;
        w.step(0.002).unwrap();
        assert!(w.entities[0][66].is_finite());
        assert!((w.entities[0][66] - angle).abs() <= std::f64::consts::PI);
    }
}

#[test]
fn encoder_unwrap_preserves_turns_across_phase_boundary() {
    let mut e = entity(0.0, 0.0);
    e[75] = 8.0;
    e[67] = 1.0;
    let mut w = world(vec![e], vec![]);
    let pi = std::f64::consts::PI;
    let tau = 2.0 * pi;
    for reference in [-100.0, -tau, 0.0, tau, 100.0] {
        for angle in [-pi + 0.01, -0.2, 0.0, 0.2, pi - 0.01] {
            w.entities[0][66] = reference;
            w.entities[0][3..7].copy_from_slice(&[0.0, 0.0, (angle / 2.0).sin(), (angle / 2.0).cos()]);
            let mut expected = angle;
            while expected - reference > pi { expected -= tau; }
            while expected - reference < -pi { expected += tau; }
            w.step(0.002).unwrap();
            assert!((w.entities[0][66] - expected).abs() < 1e-12);
        }
    }
}

// One motor model in every mode (PHYSICS_implementation_map.md, A3): the
// rotor's passive losses are the same, only the drive differs, and the drive
// reads back its own torque k_t·I (slot 134), not the losses.
const DT: f64 = 0.002;
fn motor(inertia: f64) -> Entity {
    let mut e = entity(0.0, 0.0);
    e[75] = (2 | 8 | 16 | 64) as f64;
    for i in [25, 29, 33] {
        e[i] = inertia;
        e[i + 9] = 1.0 / inertia;
    }
    e[67] = 1.0;
    e[109] = 0.5; // holdingTorque
    e[110] = 50.0; // numPolePairs
    e[111] = 0.02; // dampingCoeff
    e[112] = 600.0; // maxSpeedRad
    e
}
fn friction(e: &Entity, w: f64) -> f64 {
    (e[116] + e[117] * (-w.abs() / e[118]).exp()) * w / (w.abs() + 1e-3)
}

#[test]
fn open_loop_motor_lags_against_its_friction() {
    let speed = 2.0;
    for coulomb in [0.0, 1.0] {
        let mut e = motor(1e-3);
        e[115..121].copy_from_slice(&[0.0, 0.01, 0.02, 0.5, 0.0, f64::NAN]);
        e[116] *= coulomb;
        e[117] *= coulomb;
        let mut w = world(vec![e], vec![]);
        for _ in 0..3000 {
            w.entities[0][107] += speed * DT;
            w.step(DT).unwrap();
        }
        let e = w.entities[0];
        // The detent torque averaged over the step's electrical sweep s
        // balances the drive's damping and the friction.
        let s = e[110] * speed * DT;
        let load = friction(&e, speed) + e[111] * speed;
        let mid = (load / (e[109] * (s / 2.0).sin() / (s / 2.0))).asin() / e[110];
        let lag = e[107] + speed * DT - e[66] - speed * DT / 2.0;
        assert!((lag - mid).abs() < 1e-3 * mid, "{lag} != {mid}");
        // The drive reads back what it supplies, not the losses themselves.
        assert!((e[134] - friction(&e, speed)).abs() < 1e-4, "{}", e[134]);
    }
}

#[test]
fn open_loop_motor_holds_where_detent_and_cogging_balance() {
    // Without friction exactly at the balance; with the default friction
    // (breakaway 0.005·H) wherever the rotor stops within it.
    for (friction, band) in [(0.0, 1e-9), (1.0, 0.0025f64)] {
        for target in [0.003, 0.25, 1.0] {
            let mut e = motor(1e-4);
            e[116] = 0.001 * friction;
            e[117] = 0.0015 * friction;
            e[119] = 0.05; // coggingTorque
            e[120] = 3.0; // coggingFreq
            e[107] = target;
            e[3..7].copy_from_slice(&[0.0, 0.0, (target / 2.0).sin(), (target / 2.0).cos()]);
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
            let angle = w.entities[0][66];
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
        e[109] = holding;
        e[119] = 0.0;
        e[72..75].copy_from_slice(&[0.0, 0.0, 3.0]);
        let mut w = world(vec![e], vec![]);
        for _ in 0..1000 {
            w.step(DT).unwrap();
        }
        // Static friction (breakaway 0.005·H) holds it within its band of
        // the target, where it stays.
        let held = w.entities[0][66];
        assert!(held.abs() <= 0.005 / 50.0, "{held}");
        for _ in 0..100 {
            w.step(DT).unwrap();
            assert!((w.entities[0][66] - held).abs() < 1e-9, "{}", w.entities[0][66]);
            assert!(w.entities[0][74].abs() < 1e-9, "{}", w.entities[0][74]);
        }
    }
}

#[test]
fn torque_mode_is_unchanged_and_reads_back_its_electric_torque() {
    for omega in [-50.0, -0.3, 0.0, 2e-4, 7.0] {
        let mut e = motor(1e-3);
        e[57] = 1.0;
        e[114] = 0.2;
        e[72..75].copy_from_slice(&[0.0, 0.0, omega]);
        let mut w = world(vec![e], vec![]);
        w.step(DT).unwrap();
        let e = w.entities[0];
        // The model from before A3: torque mode's own losses, defaulted
        // from the holding torque, with the angle the step started from.
        let angle = omega * DT;
        let electric = 0.2 * (1.0 - omega.abs() / 600.0) - 0.5 / 600.0 * omega;
        let windage = -0.02 * 1e-3 * omega * omega.abs();
        let stribeck = -(0.001 + 0.0015 * (-omega.abs()).exp()) * (omega / (omega.abs() + 1e-3));
        let cogging = -0.005 * (50.0 * angle).sin();
        let expected = omega + (electric + windage + stribeck + cogging) / 1e-3 * DT;
        assert!((e[74] - expected).abs() < 1e-12 * (1.0 + omega.abs()), "{} != {expected}", e[74]);
        assert!((e[134] - electric).abs() < 1e-15, "{} != {electric}", e[134]);
    }
}

#[test]
fn servo_reads_back_the_torque_it_needs_against_friction() {
    let speed = 2.0;
    let mut e = motor(1e-3);
    e[113] = 1.0; // closedLoop
    e[115..121].copy_from_slice(&[0.0, 0.01, 0.02, 0.5, 0.0, f64::NAN]);
    let mut w = world(vec![e], vec![]);
    for _ in 0..5000 {
        w.entities[0][107] += speed * DT;
        w.step(DT).unwrap();
    }
    let e = w.entities[0];
    // The integrator removes the lag at the step's start; the current it
    // holds is the friction.
    let lag = e[107] - (e[66] - speed * DT);
    assert!(lag.abs() < 1e-6, "{lag}");
    assert!((e[134] - friction(&e, speed)).abs() < 1e-4, "{}", e[134]);
}

#[test]
fn servo_drive_stays_within_its_current_limit() {
    // A 1 rad step, with the default losses: the drive the rotor ends each
    // step with (slot 134) never exceeds the holding torque.
    for substeps in [1, 4] {
        let dt = DT / substeps as f64;
        for inertia in [1e-5, 1e-4] {
            let mut e = motor(inertia);
            e[113] = 1.0;
            let mut w = world(vec![e], vec![]);
            w.step(dt).unwrap();
            w.entities[0][107] = 1.0;
            let mut peak = 0.0f64;
            for _ in 0..500 * substeps {
                w.step(dt).unwrap();
                peak = peak.max(w.entities[0][134].abs());
            }
            assert!(peak <= 0.5 * (1.0 + 1e-9), "{substeps} substeps, {inertia}: {peak}");
            assert!((w.entities[0][66] - 1.0).abs() < 1e-3, "{}", w.entities[0][66]);
        }
    }
}

/// A closed-loop motor driven at its current limit towards a far target,
/// against Coulomb 0.01 and Stribeck 0.02 N·m (breakaway 0.03 N·m, Stribeck
/// speed 0.5 rad/s) and windage 1e-4 N·m·s²: a constant torque on a
/// frictional rotor.
fn saturated(holding: f64) -> PhysicsWorld {
    let mut e = motor(1e-4);
    e[113] = 1.0;
    e[109] = holding;
    e[115..121].copy_from_slice(&[1e-4, 0.01, 0.02, 0.5, 0.0, f64::NAN]);
    let mut w = world(vec![e], vec![]);
    w.step(DT).unwrap();
    w.entities[0][107] = 1e3;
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
        assert!(w.entities[0][66].abs() < 1e-7, "{}", w.entities[0][66]);
        // Above it, starting from rest the rotor feels the Coulomb and Stribeck
        // friction of the speed it reaches, and settles where its kinetic
        // friction balances the drive.
        let mut w = saturated(0.1);
        w.step(dt).unwrap();
        let w1 = w.entities[0][74];
        let start = 0.1 - 1e-4 * w1 / dt;
        let friction = kinetic(w1) - 1e-4 * w1 * w1; // windage at the start speed, 0
        assert!((start - friction).abs() < 1e-9 * 0.1, "{start} != {friction}");
        for _ in 0..1000 * substeps {
            w.step(dt).unwrap();
        }
        let speed = w.entities[0][74];
        assert!((kinetic(speed) - 0.1).abs() < 1e-9, "{} at {speed}", kinetic(speed));
        assert_eq!(w.entities[0][134], 0.1);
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
        e[109] = 0.0;
        e[111] = 0.0;
        e[115..121].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.05, 3.0]);
        e[72..75].copy_from_slice(&[0.0, 0.0, 30.0]);
        let mut w = world(vec![e], vec![]);
        let energy = |e: &Entity| 0.5e-4 * e[74] * e[74] + 0.05 / 3.0 * (1.0 - (3.0 * e[66]).cos());
        let mut last = energy(&w.entities[0]);
        for _ in 0..1000 * substeps {
            w.step(dt).unwrap();
            let now = energy(&w.entities[0]);
            assert!(now <= last * (1.0 + 1e-12), "{now} > {last}");
            last = now;
        }
        assert!(w.entities[0][66] > turned, "{}", w.entities[0][66]);
    }
    // A light rotor on strong, fine cogging (0.1 N·m, 50 periods, 1e-6
    // kg·m²) at 2 ms: the swept mean's fixed point does not converge.
    let mut e = motor(1e-6);
    e[109] = 0.0;
    e[111] = 0.0;
    e[115..121].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.1, 50.0]);
    e[72..75].copy_from_slice(&[0.0, 0.0, 1.0]);
    let mut w = world(vec![e], vec![]);
    let energy = |e: &Entity| 0.5e-6 * e[74] * e[74] + 0.1 / 50.0 * (1.0 - (50.0 * e[66]).cos());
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
        e[109] = 0.0;
        e[111] = 0.0;
        e[115..121].copy_from_slice(&[1e-6, 0.0, 0.0, 1.0, 0.0, 1.0]);
        e[72..75].copy_from_slice(&[0.0, 0.0, 100.0]);
        let mut w = world(vec![e], vec![]);
        for _ in 0..500 * substeps {
            w.step(dt).unwrap();
        }
        let expected = 100.0 / (1.0 + 1e-6 * 100.0 * 1.0 / 1e-4);
        assert!((w.entities[0][74] - expected).abs() < 1e-12 * expected, "{}", w.entities[0][74]);
        assert_eq!(w.entities[0][134], 0.0);
    }
}
