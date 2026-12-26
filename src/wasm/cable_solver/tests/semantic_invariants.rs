//! Fast T0 executable invariants for physics/semantic_registry.md and physics/force_observation.md.
//!
//! Enforces four semantic contracts directly against the compiled Rust cable solver:
//!   1. Station units, right-hand shaft torque balance, and payout material conservation.
//!   2. Intrinsic-vs-effective EA and L1/L3/S4 separation (series compliance never enters S4).
//!   3. Passivity (energy dissipation, unilateral slack rope, passive motor losses, B1 cycle work).
//!   4. Rigid-rope limits (EA -> inf / compliance -> 0) with independent S3 flattening & L3 compliance.
mod common;
use common::*;

const HYBRID: f64 = 3.0;

// ---------------------------------------------------------------------------
// 1. Station units, right-hand shaft torque balance, and payout sign/conservation
// ---------------------------------------------------------------------------

#[test]
fn positive_payout_releases_material_and_preserves_right_hand_shaft_torque() {
    let r = 0.03;
    let ea = 20_000.0;
    let mut spool = wheel(0, [0.0; 3], r, 0.5, 1e-4, None);
    spool[ent::COMPONENTS] += f64::from(comp::MOTOR);
    spool[ent::HOLDING_TORQUE] = 2.0;
    spool[ent::POLE_PAIRS] = 50.0;
    spool[ent::MOTOR_DAMPING] = 0.0;
    spool[ent::MAX_SPEED] = 1e12;
    spool[ent::CLOSED_LOOP] = 1.0;
    spool[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]);

    let anchor = fixed(1, [1.0, r, 0.0], 0.0);
    // Span 1.0 m at rest 0.999 m -> ~20 N along +x from spool top (+y = r), producing torque -r*T about +z.
    let segs = [Seg { a: 0, b: 1, rest: 0.999, pa: [0.0, r, 0.0], pb: [1.0, r, 0.0] }];
    let links = [(HYBRID, false, 1.0), (ATTACHMENT, false, 0.0)];
    let mut w = world(vec![spool, anchor], vec![path(&links, &segs, ea, 0.0)]);
    w.options[opt::GRAVITY + 1] = 0.0;
    w.options[opt::SERVO_SPEEDUP] = f64::INFINITY;

    let mat0 = material(&mut w, 0);
    let stored0 = stored(&mut w, 0, 0);
    let rest0 = rest(&mut w, 0, 0);

    // Command shaft angle -0.1 rad (clockwise -> pays out +0.1*r m of line along +x).
    w.entities[0][ent::COMMANDED_ANGLE] = -0.1;
    for _ in 0..20 {
        w.step(0.002).unwrap();
    }
    let stored1 = stored(&mut w, 0, 0);
    let rest1 = rest(&mut w, 0, 0);
    let mat1 = material(&mut w, 0);

    // Paying out releases stored material into the free span with exact material conservation.
    assert!(stored1 < stored0, "payout must decrease stored material: {stored1} vs {stored0}");
    assert!(rest1 > rest0, "payout must increase free rest length: {rest1} vs {rest0}");
    assert!((mat1 - mat0).abs() < 1e-12, "material conservation drift: {}", mat1 - mat0);

    // Re-tension at fixed angle and verify right-hand torque sign: tau_cable = -r * T.
    w.entities[0][ent::COMMANDED_ANGLE] = 0.02;
    for _ in 0..200 {
        w.step(0.002).unwrap();
    }
    let t = tension(&mut w, 0, 0);
    assert!(t > 5.0, "expected taut cable, got {t}");
    let tau = w.entities[0][ent::CABLE_LOAD_TORQUE];
    assert!(
        (tau + r * t).abs() < 1e-2 * r * t,
        "right-hand torque balance violated: tau={tau} vs -r*T={}",
        -r * t
    );
}

// ---------------------------------------------------------------------------
// 2. Intrinsic-vs-effective EA and L1/L3/S4 separation
// ---------------------------------------------------------------------------

#[test]
fn l3_series_compliance_extends_span_without_changing_s4_drum_storage() {
    let ea = 50_000.0;
    let r = 0.03;
    let c_series = 0.002; // m/N (2 mm/N)
    let span = 1.0;
    let rest_len = 0.99; // 10 mm geometric excess across fixed ends -> known static tension

    let run = |series: f64| -> (f64, f64, f64) {
        let spool = wheel(0, [0.0, 0.0, 0.0], r, 0.5, 1e6, None);
        let anchor = fixed(1, [span, r, 0.0], 0.0);
        let segs = [Seg { a: 0, b: 1, rest: rest_len, pa: [0.0, r, 0.0], pb: [span, r, 0.0] }];
        let links = [(HYBRID, false, 1.0), (ATTACHMENT, false, 0.0)];
        let mut w = world(vec![spool, anchor], vec![path(&links, &segs, ea, 0.0)]);
        w.options[opt::GRAVITY + 1] = 0.0;
        w.set_cable_series_compliance(0, series);
        w.set_cable_spool_params(0, 0.0, true, 0.0);
        w.step(0.001).unwrap();
        let t_static = tension(&mut w, 0, 0);
        // Wind 0.1 rad onto the drum at that exact static tension and inspect wound rest/geom ratio.
        let turn = 0.1;
        let pred_rest = w.predict_spool_stored_after_rotation(0, 0, turn, false) - stored(&mut w, 0, 0);
        let nominal_arc = r * turn;
        (t_static, pred_rest / nominal_arc, 1.0 / (1.0 + t_static / ea))
    };

    let (t0, ratio0, expected_s4_0) = run(0.0);
    let (t1, ratio1, expected_s4_1) = run(c_series);

    // 1) Total compliance adds L3 in series: T = (span - rest) / (span/EA + C_series).
    let expected_t0 = (span - rest_len) / (span / ea);
    let expected_t1 = (span - rest_len) / (span / ea + c_series);
    assert!((t0 - expected_t0).abs() < 1e-6 * expected_t0, "L1 tension {t0} vs {expected_t0}");
    assert!((t1 - expected_t1).abs() < 1e-6 * expected_t1, "L1+L3 tension {t1} vs {expected_t1}");
    assert!(t1 < 0.05 * t0, "L3 must soften span tension");

    // 2) S4 wound material ratio uses strictly intrinsic EA, never L3 series compliance!
    assert!((ratio0 - expected_s4_0).abs() < 1e-9, "S4 ratio0 {ratio0} vs {expected_s4_0}");
    assert!((ratio1 - expected_s4_1).abs() < 1e-9, "S4 ratio1 {ratio1} vs {expected_s4_1}");
}

// ---------------------------------------------------------------------------
// 3. Passivity invariants
// ---------------------------------------------------------------------------

#[test]
fn damped_cable_mass_never_creates_mechanical_energy() {
    let ea = 5_000.0;
    let m = 5.0;
    let rest_len = 1.0;
    let anchor = fixed(0, [0.0, 0.0, 0.0], 0.0);
    // Start stretched by 5 cm below rest length -> nonzero elastic + gravitational PE, zero KE.
    let body = mass(1, [0.0, -1.05, 0.0], m);
    let segs = [Seg { a: 0, b: 1, rest: rest_len, pa: [0.0, 0.0, 0.0], pb: [0.0, -1.05, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
    let mut w = world(vec![anchor, body], vec![path(&links, &segs, ea, 20.0)]);

    let energy = |w: &PhysicsWorld| -> f64 {
        let pos_y = y(w, 1);
        let vel_y = vy(w, 1);
        let ext = (-pos_y - rest_len).max(0.0);
        0.5 * m * vel_y * vel_y + m * G * pos_y + 0.5 * (ea / rest_len) * ext * ext
    };

    let e0 = energy(&w);
    let mut prev_e = e0;
    for step in 0..800 {
        w.step(0.0005).unwrap();
        let e = energy(&w);
        assert!(
            e <= prev_e + 1e-4,
            "passivity violation at step {step}: E={e:.6} > prev={prev_e:.6}"
        );
        prev_e = e;
    }
    assert!(prev_e < e0 - 0.1, "damped system failed to dissipate energy: {e0} -> {prev_e}");
}

#[test]
fn slack_rope_carries_strictly_zero_tension_even_with_strong_damping() {
    let anchor = fixed(0, [0.0, 0.0, 0.0], 0.0);
    // Geometric distance 0.6 m < rest length 1.0 m -> strictly slack, moving upward and downward.
    let mut body = mass(1, [0.0, -0.6, 0.0], 2.0);
    body[ent::VELOCITY + 1] = -2.0; // opening rapidly while still slack
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [0.0, 0.0, 0.0], pb: [0.0, -0.6, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
    let mut w = world(vec![anchor, body], vec![path(&links, &segs, 20_000.0, 500.0)]);

    for step in 0..40 {
        w.step(0.001).unwrap();
        let dist = -y(&w, 1);
        assert!(dist < 1.0, "test setup expects slack span");
        let t = tension(&mut w, 0, 0);
        assert_eq!(t, 0.0, "slack rope produced nonzero tension {t} at step {step}");
    }
}

#[test]
fn worn_sheave_closed_cycle_dissipates_positive_net_work() {
    let ea = 1e5;
    let r = 0.05;
    let tau_b = 0.01;
    let delta = tau_b / r;
    let dt = 0.001;

    let es = vec![
        fixed(0, [-r, -1.0, 0.0], 0.0),
        wheel(1, [0.0, 0.0, 0.0], r, 0.5, 1e-4 * r * r, Some(tau_b)),
        fixed(2, [r, -1.0, 0.0], 0.0),
    ];
    let segs = [
        Seg { a: 0, b: 1, rest: 1.0, pa: [-r, -1.0, 0.0], pb: [-r, 0.0, 0.0] },
        Seg { a: 1, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] },
    ];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, PI * r), (ATTACHMENT, true, 0.0)];
    let mut w = world(es, vec![path(&links, &segs, ea, 0.0)]);
    w.options[opt::GRAVITY + 1] = 0.0;

    // Pre-tension slightly, then run a closed cycle: pull down by 1.0 mm, return to start.
    let y_start = -1.0002;
    w.entities[0][ent::POSITION + 1] = y_start;
    for _ in 0..200 {
        w.step(dt).unwrap();
    }

    let steps = 400;
    let amp = 1.0e-3;
    let mut net_work = 0.0;
    let mut prev_y = y_start;
    for k in 1..=(2 * steps) {
        let phase = if k <= steps {
            k as f64 / steps as f64
        } else {
            (2 * steps - k) as f64 / steps as f64
        };
        let next_y = y_start - amp * phase;
        let dy = next_y - prev_y;
        w.entities[0][ent::POSITION + 1] = next_y;
        w.step(dt).unwrap();
        let t0 = tension(&mut w, 0, 0);
        let t1 = tension(&mut w, 0, 1);
        // Pulling downward (dy < 0) does work -T0 * dy.
        net_work += -t0 * dy;
        // Bearing friction drop must never exceed Delta (+ small solver tolerance).
        assert!(
            (t0 - t1).abs() <= delta * 1.05 + 1e-6,
            "sheave drop {} exceeded passive bound {delta}",
            (t0 - t1).abs()
        );
        prev_y = next_y;
    }
    assert!(net_work > 0.0, "closed worn-sheave cycle must dissipate positive net work, got {net_work}");
}

// ---------------------------------------------------------------------------
// 4. Rigid-rope limits (EA -> inf / compliance -> 0) and independent S3/L3
// ---------------------------------------------------------------------------

#[test]
fn rigid_rope_limit_converges_and_keeps_s3_and_l3_independent() {
    // 1) Hanging mass stretch decays monotonically as O(1/EA) -> 0 including strictly inextensible (compliance=0).
    let m = 5.0;
    let mut prev_stretch = f64::INFINITY;
    for &ea in &[1e5_f64, 1e7, 1e9, f64::INFINITY] {
        let anchor = fixed(0, [0.0, 0.0, 0.0], 0.0);
        let body = mass(1, [0.0, -1.0, 0.0], m);
        let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [0.0, 0.0, 0.0], pb: [0.0, -1.0, 0.0] }];
        let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
        let mut p = path(&links, &segs, ea, 20.0);
        if ea.is_infinite() {
            p[hdr::STIFFNESS_PER_LENGTH] = f64::INFINITY;
            p[hdr::COMPLIANCE_PER_LENGTH] = 0.0;
        }
        let mut w = world(vec![anchor, body], vec![p]);
        for _ in 0..1000 {
            w.step(0.001).unwrap();
        }
        let stretch = -1.0 - y(&w, 1);
        assert!(stretch.is_finite(), "non-finite stretch at EA={ea}: {stretch}");
        assert!(stretch <= prev_stretch + 1e-9, "non-monotonic stretch {stretch} vs {prev_stretch}");
        prev_stretch = stretch;
    }
    assert!(prev_stretch.abs() < 1e-6, "inextensible rope still stretched by {prev_stretch}");

    // 2) Strictly inextensible rope (stiffness = 0 / compliance = 0) + L3 seriesCompliance + S3 radial flattening:
    //    L3 sets tension = excess / c_series; S3 flattens wound line to r_eff = r - k_r * T without NaN/Inf.
    let r = 0.03;
    let c_series = 0.002; // m/N
    let k_r = 1e-4; // m/N (radius flattening per unit strand tension)
    let spool = wheel(0, [0.0, 0.0, 0.0], r, 0.5, 1e6, None);
    let anchor = fixed(1, [1.0, r, 0.0], 0.0);
    let segs = [Seg { a: 0, b: 1, rest: 0.96, pa: [0.0, r, 0.0], pb: [1.0, r, 0.0] }];
    let links = [(HYBRID, false, 1.0), (ATTACHMENT, false, 0.0)];
    let mut p = path(&links, &segs, 0.0, 0.0);
    p[hdr::STIFFNESS_PER_LENGTH] = 0.0;
    p[hdr::COMPLIANCE_PER_LENGTH] = 0.0;
    let mut w = world(vec![spool, anchor], vec![p]);
    w.options[opt::GRAVITY + 1] = 0.0;
    w.set_cable_series_compliance(0, c_series);
    w.set_cable_spool_params(0, k_r, false, 0.0);
    w.step(0.001).unwrap();
    let t = tension(&mut w, 0, 0);
    let expected_t = 0.04 / c_series; // 20 N
    assert!(t.is_finite() && (t - expected_t).abs() < 1e-6 * expected_t, "rigid+L3 tension {t} vs {expected_t}");

    let turn = 0.1;
    let wound_rest = w.predict_spool_stored_after_rotation(0, 0, turn, false) - stored(&mut w, 0, 0);
    let expected_r_eff = r - k_r * t;
    assert!(
        wound_rest.is_finite() && ((wound_rest / turn) - expected_r_eff).abs() < 1e-9,
        "rigid+S3 effective radius {} vs expected {expected_r_eff}",
        wound_rest / turn
    );
}

#[test]
fn torque_mode_drag_cannot_reverse_a_free_rotor_or_add_energy() {
    // A21: at a 2 ms step the old explicit loss impulse accelerated this
    // shaft from -0.001 to +0.398 rad/s with no drive or cable work.
    let inertia = 5e-5;
    for dt in [0.002, 0.000125] {
        for start in [-0.001_f64, 0.001, -1.0, 1.0, 0.0] {
            let mut rotor = wheel(0, [0.; 3], 0.03, 0., inertia, None);
            rotor[ent::COMPONENTS] += f64::from(comp::MOTOR);
            rotor[ent::TORQUE_MODE] = 1.;
            rotor[ent::CLOSED_LOOP] = 1.;
            rotor[ent::ANGULAR_VELOCITY + 2] = start;
            rotor[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[1e-4, 0.008, 0.012, 1., 0., 1.]);
            let mut w = world(vec![rotor], vec![]);
            w.options[opt::SERVO_SPEEDUP] = f64::INFINITY;
            let mut previous = start;
            for step in 0..100 {
                w.step(dt).unwrap();
                let speed = w.entities[0][ent::ANGULAR_VELOCITY + 2];
                let energy = |omega: f64| 0.5 * inertia * omega.powi(2);
                assert!(energy(speed) <= energy(previous) + 1e-24 && speed * previous >= -1e-20,
                        "dt={dt} step={step}: {previous} -> {speed} rad/s");
                previous = speed;
            }
            assert!(previous.abs() < 1e-8, "free rotor failed to stop: {previous}");
        }
    }
}

#[test]
fn torque_hold_dissipates_a_kick_and_matches_a_refined_step() {
    // At 10 N preload the 0.3 Nm drive cancels the cable torque. Subtract
    // the constant drive work from the spring energy by measuring extension
    // about that equilibrium. No cogging, gravity, or other source of work.
    let r = 0.03;
    let inertia = 5e-5;
    let run = |dt: f64| {
        let mut spool = wheel(0, [0.; 3], r, 0., inertia, None);
        spool[ent::COMPONENTS] += f64::from(comp::MOTOR);
        spool[ent::TORQUE_MODE] = 1.;
        spool[ent::CLOSED_LOOP] = 1.;
        spool[ent::TARGET_TORQUE] = 10. * r;
        spool[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0., 0.008, 0.012, 1., 0., 1.]);
        let anchor = fixed(1, [1., r, 0.], 0.);
        let segs = [Seg { a: 0, b: 1, rest: 0.999, pa: [0., r, 0.], pb: [1., r, 0.] }];
        let links = [(HYBRID, false, 1.), (ATTACHMENT, false, 0.)];
        let mut w = world(vec![spool, anchor], vec![path(&links, &segs, 1e4, 50.)]);
        w.options[opt::SERVO_SPEEDUP] = f64::INFINITY;
        w.options[opt::GRAVITY + 1] = 0.;
        w.step(dt).unwrap();
        w.entities[0][ent::ANGULAR_VELOCITY + 2] = 0.1;
        let initial = 0.5 * inertia * 0.1_f64.powi(2);
        for i in 0..(0.1 / dt) as usize {
            w.step(dt).unwrap();
            let speed = w.entities[0][ent::ANGULAR_VELOCITY + 2];
            let displacement = rest(&mut w, 0, 0) - 0.999;
            let energy = 0.5 * (inertia * speed.powi(2) + 1e4 * displacement.powi(2));
            assert!(energy <= initial + 1e-12, "dt={dt} step={i}: {energy} J > {initial} J");
            if i as f64 * dt > 0.05 {
                assert!(speed.abs() < 1e-4, "hold oscillation at dt={dt}: {speed} rad/s");
            }
        }
        tension(&mut w, 0, 0)
    };
    let reference = run(0.002 / 64.);
    let coarse = run(0.002);
    // The torque update follows the cable solve. Before the first braking
    // impulse, one coarse tick of the kick can stretch the line by r·ω·dt.
    let one_tick = 1e4 * r * 0.1 * 0.002;
    assert!((reference - 10.).abs() < 0.01 && (coarse - reference).abs() < one_tick, "{coarse} vs {reference} N");
}

#[test]
fn span_and_winding_converge_independently_at_their_rigid_limits() {
    // At fixed tension, changing support compliance must never change drum
    // storage. Approach each endpoint with the other two effects active.
    let r = 0.03;
    let load = 20.;
    for f in [1., 1e-2, 1e-5, 1e-9, 0.] {
        for (inverse_ea, kr, support) in [
            (f / 20000., 1e-4, 2e-4),
            (1. / 20000., f * 1e-4, 2e-4),
            (1. / 20000., 1e-4, f * 2e-4),
        ] {
            let spool = wheel(0, [0.; 3], r, 0.5, 1e6, None);
            let anchor = fixed(1, [1., r, 0.], 0.);
            let rest = 1. - load * (inverse_ea + support);
            let segs = [Seg { a: 0, b: 1, rest, pa: [0., r, 0.], pb: [1., r, 0.] }];
            let links = [(HYBRID, false, 1.), (ATTACHMENT, false, 0.)];
            let mut w = world(vec![spool, anchor], vec![path(&links, &segs, 1. / inverse_ea, 0.)]);
            w.options[opt::GRAVITY + 1] = 0.;
            w.set_cable_series_compliance(0, support);
            w.set_cable_spool_params(0, kr, true, 0.);
            w.step(0.001).unwrap();
            let force = tension(&mut w, 0, 0);
            let wound = w.predict_spool_stored_after_rotation(0, 0, 0.1, false) - stored(&mut w, 0, 0);
            let expected = 0.1 * (r - kr * load) / (1. + load * inverse_ea);
            assert!((force - load).abs() < 1e-5, "1/EA={inverse_ea}, C={support}: {force} N");
            assert!((wound - expected).abs() < 1e-10, "1/EA={inverse_ea}, K={kr}, C={support}: {wound} vs {expected} m");
        }
    }
}
