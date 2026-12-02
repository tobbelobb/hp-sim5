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
    for target in [0.003, 0.25, 1.0] {
        let mut e = motor(1e-4);
        e[119] = 0.05; // coggingTorque, with default friction
        e[120] = 3.0; // coggingFreq
        e[107] = target;
        e[3..7].copy_from_slice(&[0.0, 0.0, (target / 2.0).sin(), (target / 2.0).cos()]);
        let mut w = world(vec![e], vec![]);
        for _ in 0..3000 {
            w.step(DT).unwrap();
        }
        // H·sin(p(θ − t)) + C·sin(fθ) = 0, by Newton from the target.
        let mut x = target;
        for _ in 0..20 {
            let g = 0.5 * (50.0 * (x - target)).sin() + 0.05 * (3.0 * x).sin();
            x -= g / (25.0 * (50.0 * (x - target)).cos() + 0.15 * (3.0 * x).cos());
        }
        assert!((w.entities[0][66] - x).abs() < 1e-9, "{} != {x}", w.entities[0][66]);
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
        for _ in 0..100 {
            w.step(DT).unwrap();
            assert!(w.entities[0][66].abs() < 1e-12, "{}", w.entities[0][66]);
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
