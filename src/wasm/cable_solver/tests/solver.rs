//! Active-set solver algebra and unilateral cable dynamics.
mod common;
use common::*;
use hp_sim5_cable_solver::{active_set_step, ActiveSetWork, LinearError};

#[test]
fn active_set_step_refuses_invalid_input_instead_of_returning_a_step() {
    let mut work = ActiveSetWork::default();
    let mut delta = vec![0.0; 2];
    // Non-finite residual, matrix or multiplier.
    for (m, r, l) in [
        ([1.0, 0.0, 0.0, 1.0], [f64::NAN, 0.0], [0.0, 0.0]),
        ([1.0, f64::INFINITY, 0.0, 1.0], [0.0, 0.0], [0.0, 0.0]),
        ([1.0, 0.0, 0.0, 1.0], [0.0, 0.0], [f64::NAN, 0.0]),
    ] {
        assert_eq!(
            active_set_step(&m, 2, &r, &l, 1e-9, &mut work, &mut delta),
            Err(LinearError::InvalidStep)
        );
    }
    // Singular active system.
    assert_eq!(
        active_set_step(
            &[1.0, 1.0, 1.0, 1.0],
            2,
            &[-1.0, -1.0],
            &[0.0, 0.0],
            1e-9,
            &mut work,
            &mut delta
        ),
        Err(LinearError::SingularSystem)
    );
    // Ill-conditioned, not exactly singular: the pivot is below 1e-12 of the largest entry.
    assert_eq!(
        active_set_step(
            &[1.0, 1.0, 1.0, 1.0 + 1e-14],
            2,
            &[-1.0, -1.0],
            &[0.0, 0.0],
            1e-9,
            &mut work,
            &mut delta
        ),
        Err(LinearError::SingularSystem)
    );
}

#[test]
fn active_set_step_returns_only_unilateral_solutions() {
    let mut work = ActiveSetWork::default();
    let mut delta = vec![0.0; 3];
    // Deterministic pseudo-random symmetric positive systems with mixed-sign residuals.
    let mut seed = 7u64;
    let mut next = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 33) as f64 / (1u64 << 31) as f64) - 0.5
    };
    let (mut solved, mut refused) = (0, 0);
    for _ in 0..2000 {
        let a: Vec<f64> = (0..9).map(|_| next()).collect();
        let mut m = vec![0.0; 9];
        for i in 0..3 {
            for j in 0..3 {
                m[i * 3 + j] = (0..3).map(|k| a[i * 3 + k] * a[j * 3 + k]).sum::<f64>()
                    + if i == j { 0.5 } else { 0.0 };
            }
        }
        let r: Vec<f64> = (0..3).map(|_| next()).collect();
        let l: Vec<f64> = (0..3)
            .map(|_| if next() > 0.0 { -next().abs() } else { 0.0 })
            .collect();
        match active_set_step(&m, 3, &r, &l, 1e-9, &mut work, &mut delta) {
            Ok(()) => {
                solved += 1;
                for k in 0..3 {
                    let lam = l[k] + delta[k];
                    assert!(lam.is_finite() && lam <= 0.0, "{lam}");
                    // Complementarity at the predicted state: λ < 0 needs r = 0, λ = 0 needs r ≥ 0.
                    let pred = r[k] - (0..3).map(|j| m[k * 3 + j] * delta[j]).sum::<f64>();
                    if lam < 0.0 {
                        assert!(pred.abs() < 1e-9, "{pred}");
                    } else {
                        assert!(pred >= -1e-9, "{pred}");
                    }
                }
            }
            Err(_) => refused += 1,
        }
    }
    assert!(solved > 1500, "solved {solved}, refused {refused}");
}

#[test]
fn active_set_step_gives_up_instead_of_cycling() {
    let mut work = ActiveSetWork::default();
    let mut delta = vec![0.0; 2];
    let result = active_set_step(
        &[-1.0, 1.0, 1.0, -2.0],
        2,
        &[-2.0, -1.0],
        &[-2.0, 0.0],
        1e-9,
        &mut work,
        &mut delta,
    );
    assert_eq!(result, Err(LinearError::ActiveSetUnsettled));
    // A singular system is reported as such.
    let result = active_set_step(
        &[1.0, 1.0, 1.0, 1.0],
        2,
        &[-1.0, -1.0],
        &[-1.0, -1.0],
        1e-9,
        &mut work,
        &mut delta,
    );
    assert_eq!(result, Err(LinearError::SingularSystem));
}

struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 33) as f64 / (1u64 << 31) as f64) - 0.5
    }
}

fn solve_dense(mut a: Vec<f64>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for c in 0..n {
        let piv = (c..n).max_by(|&i, &j| a[i * n + c].abs().total_cmp(&a[j * n + c].abs()))?;
        if a[piv * n + c].abs() < 1e-12 {
            return None;
        }
        for k in 0..n {
            a.swap(c * n + k, piv * n + k);
        }
        b.swap(c, piv);
        for r in c + 1..n {
            let f = a[r * n + c] / a[c * n + c];
            for k in c..n {
                a[r * n + k] -= f * a[c * n + k];
            }
            b[r] -= f * b[c];
        }
    }
    for c in (0..n).rev() {
        for k in c + 1..n {
            b[c] -= a[c * n + k] * b[k];
        }
        b[c] /= a[c * n + c];
    }
    Some(b)
}

/// Every solution δ of the one-sided problem (λ = mult + δ ≤ 0; λ < 0 ⇒ predicted residual 0;
/// λ = 0 ⇒ predicted residual ≥ 0), found by trying every active set.
fn all_solutions(m: &[f64], n: usize, r: &[f64], mult: &[f64], tol: f64) -> Vec<Vec<f64>> {
    let mut found = Vec::new();
    for mask in 0u32..1 << n {
        let active: Vec<usize> = (0..n).filter(|k| mask >> k & 1 == 1).collect();
        let mut delta: Vec<f64> = (0..n)
            .map(|k| if mask >> k & 1 == 1 { 0.0 } else { -mult[k] })
            .collect();
        if !active.is_empty() {
            let a = active.len();
            let mut sub = vec![0.0; a * a];
            let mut rhs = vec![0.0; a];
            for (i, &k) in active.iter().enumerate() {
                rhs[i] = r[k]
                    - (0..n)
                        .filter(|j| mask >> j & 1 == 0)
                        .map(|j| m[k * n + j] * delta[j])
                        .sum::<f64>();
                for (j, &k2) in active.iter().enumerate() {
                    sub[i * a + j] = m[k * n + k2];
                }
            }
            let Some(x) = solve_dense(sub, rhs) else {
                continue;
            };
            for (i, &k) in active.iter().enumerate() {
                delta[k] = x[i];
            }
        }
        let ok = (0..n).all(|k| {
            let lam = mult[k] + delta[k];
            let pred = r[k] - (0..n).map(|j| m[k * n + j] * delta[j]).sum::<f64>();
            lam <= tol
                && if mask >> k & 1 == 1 {
                    pred.abs() <= tol
                } else {
                    pred >= -tol
                }
        });
        if ok {
            found.push(delta);
        }
    }
    found
}

fn symmetric_positive(rng: &mut Lcg, n: usize) -> Vec<f64> {
    let a: Vec<f64> = (0..n * n).map(|_| rng.next()).collect();
    let mut s = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..n {
            s[i * n + j] = (0..n).map(|k| a[i * n + k] * a[j * n + k]).sum::<f64>()
                + if i == j { 0.3 } else { 0.0 };
        }
    }
    s
}

#[test]
fn active_set_step_is_exact_on_nonsymmetric_p_matrices_and_safe_on_general_ones() {
    let mut rng = Lcg(2024);
    let mut work = ActiveSetWork::default();
    let tol = 1e-9;
    // (name, solved, refused) for the P-matrix families, where the one-sided problem has exactly one solution.
    let tally = |name: &str, solved: usize, refused: usize| {
        println!("{name}: solved {solved}, refused {refused}")
    };
    for family in [
        "row/column weighted SPD (D1·S·D2, weights spanning 1e-3..1e3)",
        "SPD plus skew part",
        "general nonsymmetric (not necessarily P)",
    ] {
        let (mut solved, mut refused, mut multi) = (0, 0, 0);
        for case in 0..1500 {
            let n = 2 + case % 4;
            let s = symmetric_positive(&mut rng, n);
            let mut m = s.clone();
            match family.chars().next().unwrap() {
                'r' => {
                    let d1: Vec<f64> = (0..n).map(|_| 10f64.powf(3.0 * rng.next() * 2.0)).collect();
                    let d2: Vec<f64> = (0..n).map(|_| 10f64.powf(3.0 * rng.next() * 2.0)).collect();
                    for i in 0..n {
                        for j in 0..n {
                            m[i * n + j] = d1[i] * s[i * n + j] * d2[j];
                        }
                    }
                }
                'S' => {
                    for i in 0..n {
                        for j in 0..i {
                            let k = rng.next() * 1.5;
                            m[i * n + j] += k;
                            m[j * n + i] -= k;
                        }
                    }
                }
                _ => {
                    for x in m.iter_mut() {
                        *x += rng.next() * 0.8;
                    }
                }
            }
            let r: Vec<f64> = (0..n).map(|_| rng.next()).collect();
            let mult: Vec<f64> = (0..n)
                .map(|_| {
                    if rng.next() > 0.0 {
                        -rng.next().abs()
                    } else {
                        0.0
                    }
                })
                .collect();
            let solutions = all_solutions(&m, n, &r, &mult, tol * 10.0);
            let mut delta = vec![0.0; n];
            match active_set_step(&m, n, &r, &mult, tol, &mut work, &mut delta) {
                Ok(()) => {
                    solved += 1;
                    // Whatever it returns must be a solution of the one-sided problem.
                    assert!(
                        solutions.iter().any(|d| d.iter().zip(&delta).all(|(a, b)| (a - b).abs() <= 1e-7 * (1.0 + a.abs()))),
                        "{family}: returned a step that is not a solution; m={m:?} r={r:?} mult={mult:?} delta={delta:?} solutions={solutions:?}"
                    );
                }
                Err(_) => {
                    refused += 1;
                }
            }
            multi += usize::from(solutions.len() > 1);
            if !family.starts_with("general") {
                assert_eq!(
                    solutions.len(),
                    1,
                    "{family} must have a unique solution, got {}",
                    solutions.len()
                );
            }
        }
        tally(family, solved, refused);
        if !family.starts_with("general") {
            // Refusal is safe but would defeat the purpose: it must be rare on P matrices.
            assert!(
                refused * 50 <= solved + refused,
                "{family}: refused {refused} of {}",
                solved + refused
            );
        } else {
            assert!(solved > 500, "general family solved only {solved}");
            println!("general family: {multi} of 1500 systems have several solutions");
        }
    }
}

fn segment(
    a: usize,
    b: usize,
    rest: f64,
    pa: [f64; 3],
    pb: [f64; 3],
    ea: f64,
    damping: f64,
    id: usize,
) -> Vec<f64> {
    let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
    let mut data = path(&links, &[Seg { a, b, rest, pa, pb }], ea, damping);
    data[HEADER + 2 * LINK] = id as f64;
    data
}

#[test]
fn damper_engages_only_for_the_stretched_part_of_a_step() {
    // At 2 m/s this mass travels 4 mm per step. The first step
    // remains slack, the second crosses the 6 mm initial gap.
    let dt = 0.002;
    for ea in [0.0, 1000.0] {
        let start = [0.994, 0.0, 0.0];
        let mut w = world(
            vec![fixed(0, [0.0; 3], 0.0), mass(1, start, 1.0)],
            vec![segment(0, 1, 1.0, [0.0; 3], start, ea, 10.0, 1)],
        );
        w.options[opt::GRAVITY + 1] = 0.0;
        w.entities[1][ent::VELOCITY] = 2.0;
        w.step(dt).unwrap();
        assert_eq!(tension(&mut w, 0, 0), 0.0);
        w.step(dt).unwrap();
        let x = w.entities[1][ent::POSITION];
        let stretch = x - 1.0;
        // EA and B are per strand length, sampled at the 1.002 m prediction.
        assert!(stretch > 0.0 && stretch < 0.002);
        let expected = (ea + 10.0 / dt) * stretch / 1.002;
        assert!((tension(&mut w, 0, 0) - expected).abs() < 1e-8);
        w.entities[1][ent::VELOCITY] = -4.0;
        w.step(dt).unwrap();
        assert!(w.entities[1][ent::POSITION] < 1.0);
        assert_eq!(tension(&mut w, 0, 0), 0.0);
    }
}

#[test]
fn passive_series_chain_cannot_gain_energy_and_settles_at_weight() {
    let dt = 0.002;
    for (masses, ea, unrelated_masses) in [
        ([0.2, 1.0], [2e4, 2e4], 0),
        ([0.01, 5.0], [2e7, 2e4], 0),
        ([0.01, 5.0], [2e7, 2e4], 65),
        ([5.0, 0.01], [2e4, 2e7], 0),
    ] {
        let p = [[0.0; 3], [0.0, -1.0, 0.0], [0.0, -2.0, 0.0]];
        let mut paths: Vec<_> = (0..2)
            .map(|i| segment(i, i + 1, 1.0, p[i], p[i + 1], ea[i], 0.0, i))
            .collect();
        let mut entities = vec![
            fixed(0, p[0], 0.0),
            mass(1, p[1], masses[0]),
            mass(2, p[2], masses[1]),
        ];
        for id in 3..3 + unrelated_masses {
            entities.push(mass(id, p[1], 0.1));
            paths.push(segment(0, id, 1.0, p[0], p[1], 2e4, 10.0, id));
        }
        let mut w = world(entities, paths);
        let mut previous_energy = -G * (masses[0] + 2.0 * masses[1]);
        for _ in 0..4500 {
            w.step(dt).unwrap();
            let mut energy = 0.0;
            for i in 0..2 {
                let stretch = (y(&w, i) - y(&w, i + 1) - 1.0).max(0.0);
                // Integral of T = EA * (length-rest)/length for unit rest length.
                let elastic = ea[i] * (stretch - stretch.ln_1p());
                energy += masses[i] * (G * y(&w, i + 1) + 0.5 * vy(&w, i + 1).powi(2)) + elastic;
            }
            assert!(
                energy <= previous_energy + 1e-8,
                "gain {} J",
                energy - previous_energy
            );
            previous_energy = energy;
        }
        for (i, expected) in [G * (masses[0] + masses[1]), G * masses[1]]
            .into_iter()
            .enumerate()
        {
            assert!((tension(&mut w, i, 0) - expected).abs() < 0.002);
        }
    }
}

#[test]
fn opposing_loads_on_one_drum_use_the_net_rotor_impulse() {
    let radius = 0.03;
    let inertia = 1e-5;
    let dt = 0.002;
    for closed in [false, true] {
        for reverse in [false, true] {
            let mut drum = wheel(0, [0.0; 3], radius, 0.0, inertia, None);
            drum[ent::COMPONENTS] += f64::from(comp::MOTOR);
            drum[ent::HOLDING_TORQUE] = 0.05;
            drum[ent::POLE_PAIRS] = 50.0;
            drum[ent::MAX_SPEED] = 1e12;
            drum[ent::CLOSED_LOOP] = f64::from(closed);
            drum[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]);
            let mut entities = vec![drum];
            let mut paths = Vec::new();
            for (i, sign) in [1.0, -1.0].into_iter().enumerate() {
                let a = [0.0, sign * radius, 0.0];
                let b = [1.0, sign * radius, 0.0];
                entities.push(fixed(i + 1, b, 0.0));
                let mut rope = segment(0, i + 1, 0.999, a, b, 1e4, 0.0, i);
                rope[HEADER] = ROLLING;
                rope[HEADER + 1] = f64::from(i != 0);
                paths.push(rope);
            }
            if reverse {
                paths.reverse();
            }
            let mut w = world(entities, paths);
            w.options[opt::GRAVITY + 1] = 0.0;
            for _ in 0..10 {
                w.step(dt).unwrap();
                // Each line exceeds holding torque sixfold. The two
                // physical moments cancel, so the shaft cannot accelerate.
                for i in 0..2 {
                    assert!((radius * tension(&mut w, i, 0) - 0.3).abs() < 1e-9);
                }
                assert!(w.entities[0][ent::ENCODER_ANGLE].abs() < 1e-10);
                assert!(w.entities[0][ent::DRIVE_TORQUE].abs() < 1e-9);
            }
        }
    }
}

#[path = "../examples/support/recording.rs"]
mod recording;

// Single predicted inputs from the published HP3 (100x mover mass) and HP4
// logo counterexamples. Restored material and friction history stay with
// each path when the registration order changes.
#[test]
fn recorded_shared_spools_and_slack_transitions_ignore_row_order() {
    for (name, bytes) in [
        (
            "heavy-14910",
            include_bytes!("fixtures/heavy-14910.hpr").as_slice(),
        ),
        (
            "heavy-260",
            include_bytes!("fixtures/heavy-260.hpr").as_slice(),
        ),
        (
            "heavy-2400",
            include_bytes!("fixtures/heavy-2400.hpr").as_slice(),
        ),
        (
            "hp4-2440",
            include_bytes!("fixtures/hp4-2440.hpr").as_slice(),
        ),
    ] {
        let mut rec = recording::load(bytes);
        let mut a = recording::build(&rec);
        rec.reverse_paths();
        let mut b = recording::build(&rec);
        let (dt, inputs) = &rec.steps[0];
        let angle_before = a.entities[0][ent::ENCODER_ANGLE];
        for w in [&mut a, &mut b] {
            recording::apply(w, &rec, inputs);
            w.step(*dt).unwrap();
        }
        let mut max_angle = 0.0_f64;
        let mut max_tension = 0.0_f64;
        for (x, y) in a.entities.iter().zip(&b.entities) {
            if x[ent::HAS_ENCODER] != 0.0 {
                let difference = (x[ent::ENCODER_ANGLE] - y[ent::ENCODER_ANGLE]).abs();
                assert!(difference.is_finite());
                max_angle = max_angle.max(difference);
            }
        }
        for i in 0..a.path_count() {
            let other = b.path_count() - 1 - i;
            for k in 0..seg_count(&mut a, i) {
                let difference = (tension(&mut a, i, k) - tension(&mut b, other, k)).abs();
                assert!(difference.is_finite());
                max_tension = max_tension.max(difference);
            }
        }
        eprintln!("{name} order spread {max_angle:e} rad, {max_tension:e} N; spool 0 drive {} Nm rotation {} rad",a.entities[0][ent::DRIVE_TORQUE],a.entities[0][ent::ENCODER_ANGLE]-angle_before);
        if name == "heavy-14910" {
            // The converged drive is inside the 1 N m limit. This step
            // stays in its detent (pole pitch 2π/50), without the historical
            // spurious 0.069 rad jump during a cable-row iteration.
            assert!(a.entities[0][ent::DRIVE_TORQUE].abs() < 0.99);
            assert!((a.entities[0][ent::ENCODER_ANGLE] - angle_before).abs() < 0.02);
        }
        assert!(max_angle < 1e-9 && max_tension < 1e-6);
        assert!(a.entities[0][ent::DRIVE_TORQUE].abs() <= a.entities[0][ent::HOLDING_TORQUE]);
    }
}

#[test]
fn many_independent_hanging_masses_recover_their_weights() {
    // Above the dense-block budget the same projected equations still
    // converge in one pass for uncoupled masses.
    let mut entities = vec![fixed(0, [0.0; 3], 0.0)];
    let mut paths = Vec::new();
    for i in 1..=80 {
        let p = [0.0, -1.0, 0.0];
        let m = 0.001 * i as f64;
        entities.push(mass(i, p, m));
        paths.push(segment(0, i, 1.0, [0.0; 3], p, 1e5, 100.0, i));
    }
    let mut w = world(entities, paths);
    for _ in 0..100 {
        w.step(0.002).unwrap();
    }
    for i in 0..80 {
        assert!((tension(&mut w, i, 0) - 0.001 * (i + 1) as f64 * G).abs() < 1e-7);
    }
}

#[test]
fn cable_on_a_turning_arm_converges_to_its_torque_equation() {
    // A rope pulls on the tip of a 100 mm arm with a fixed, frictionless
    // pivot. Both the line of pull and the moment arm change as it turns.
    const ARM: f64 = 0.1;
    const REST: f64 = 0.24;
    const EA: f64 = 1000.0;
    const INERTIA: f64 = 0.001;
    let anchor = [0.25, 0.20, 0.0];
    let load = |theta: f64| {
        let (s, c) = theta.sin_cos();
        let dx = anchor[0] - ARM * c;
        let dy = anchor[1] - ARM * s;
        let length = dx.hypot(dy);
        let tension = EA * (1.0 - REST / length).max(0.0);
        let torque = ARM * (c * dy - s * dx) / length * tension;
        (tension, torque / INERTIA)
    };
    // Integrate I theta'' = r x F independently on the actual curved path.
    let mut reference = vec![(0.0, 4.0)];
    let h = 0.00001;
    for _ in 0..2000 {
        let &(angle, speed) = reference.last().unwrap();
        let a = load(angle).1;
        let b = load(angle + h * speed / 2.0).1;
        let c = load(angle + h * (speed + h * a / 2.0) / 2.0).1;
        let d = load(angle + h * (speed + h * b / 2.0)).1;
        reference.push((
            angle + h * (speed + h * (a + b + c) / 6.0),
            speed + h * (a + 2.0 * b + 2.0 * c + d) / 6.0,
        ));
    }
    let mut previous = (f64::INFINITY, f64::INFINITY);
    for stride in [400, 200, 100, 50] {
        let mut arm = pulley(0, [0.0; 3], ARM, 0.0, INERTIA);
        arm[ent::COMPONENTS] = (comp::OMEGA | comp::BODY | comp::INERTIA) as f64;
        arm[ent::ROTATES] = 1.0; // Body inverse inertia acts on the offset attachment.
        arm[ent::SPINS] = 0.0;
        arm[ent::ANGULAR_VELOCITY + 2] = 4.0;
        let mut tip = fixed(2, [ARM, 0.0, 0.0], 0.0);
        tip[ent::MEMBER_FLAGS] = 1.0;
        tip[ent::LOCAL_POSITION] = ARM;
        tip[ent::PARENT] = 0.0;
        let rope = segment(2, 1, REST, [ARM, 0.0, 0.0], anchor, EA, 0.0, 1);
        let mut w = world(vec![arm, fixed(1, anchor, 0.0), tip], vec![rope]);
        let mut tip_error = 0.0_f64;
        let mut force_error = 0.0_f64;
        let mut rotation = 0.0_f64;
        let mut length_error = 0.0_f64;
        for i in (stride..reference.len()).step_by(stride) {
            let dt = h * stride as f64;
            let predicted = 2.0 * w.entities[0][ent::ORIENTATION + 2].atan2(w.entities[0][ent::ORIENTATION + 3]) + dt * w.entities[0][ent::ANGULAR_VELOCITY + 2];
            w.step(dt).unwrap();
            let angle = 2.0 * w.entities[0][ent::ORIENTATION + 2].atan2(w.entities[0][ent::ORIENTATION + 3]);
            let (sp, cp) = predicted.sin_cos();
            let length =
                |theta: f64| (anchor[0] - ARM * theta.cos()).hypot(anchor[1] - ARM * theta.sin());
            let slope = ARM * (anchor[0] * sp - anchor[1] * cp) / length(predicted);
            let correction = angle - predicted;
            let defect = (length(angle) - (length(predicted) + slope * correction)).abs();
            let min_span = anchor[0].hypot(anchor[1]) - ARM;
            let curvature_bound = ARM + ARM * ARM / min_span;
            assert!(defect <= 0.5 * curvature_bound * correction.powi(2) + 1e-14);
            length_error = length_error.max(defect);
            let (exact, _) = reference[i];
            tip_error = tip_error.max(ARM * (angle - exact).abs());
            force_error = force_error.max((tension(&mut w, 0, 0) - load(angle).0).abs());
            rotation = rotation.max(w.entities[0][ent::ANGULAR_VELOCITY + 2].abs() * h * stride as f64);
        }
        eprintln!("turning arm {stride}: tip {tip_error} m, force {force_error} N, turn {rotation} rad, linearization {length_error} m");
        if stride <= 200 {
            assert!(tip_error < 0.005 && force_error < 0.15 && length_error < 5e-6);
        }
        assert!(tip_error < 0.60 * previous.0 && force_error < 0.40 * previous.1);
        previous = (tip_error, force_error);
    }
}

#[test]
fn transversely_moving_load_tracks_a_circular_orbit() {
    // With no gravity, a stretched rope supplies exactly m v²/r to a
    // point mass in a circular orbit. Compare at the same physical time.
    let radius = 0.5;
    let speed = 4.0;
    let ea = 3200.0;
    let expected_tension = speed * speed / radius;
    let rest = radius * (1.0 - expected_tension / ea);
    let initial = [radius, 0.0, 0.0];
    let mut prev = f64::INFINITY;
    for steps in [25, 50, 100, 200] {
        let dt = 0.1 / steps as f64;
        let rope = segment(0, 1, rest, [0.0; 3], initial, ea, 0.0, 1);
        let mut w = world(
            vec![fixed(0, [0.0; 3], 0.0), mass(1, initial, 1.0)],
            vec![rope],
        );
        w.options[opt::GRAVITY + 1] = 0.0;
        w.entities[1][ent::VELOCITY + 1] = speed;
        let mut max_error = 0.0_f64;
        let mut force_error = 0.0_f64;
        for k in 1..=steps {
            w.step(dt).unwrap();
            let (s, c) = (speed * dt * k as f64 / radius).sin_cos();
            let e = &w.entities[1];
            max_error = max_error.max((e[ent::POSITION] - radius * c).hypot(e[ent::POSITION + 1] - radius * s));
            force_error = force_error.max((tension(&mut w, 0, 0) - expected_tension).abs());
        }
        eprintln!("orbit {dt}: position {max_error} m, force {force_error} N");
        assert!(max_error < 0.55 * prev);
        if dt <= 0.002 {
            assert!(max_error < 0.0025 && force_error < 2.4);
        }
        prev = max_error;
    }
}

#[test]
fn failed_cable_steps_restore_the_world_and_can_be_retried() {
    use hp_sim5_cable_solver::engine::StepError;
    // Two immovable ends, separated farther than the length of an
    // inextensible cable: no constraint impulse can close the gap.
    let end = [1.01, 0.0, 0.0];
    let mut w = world(
        vec![
            fixed(0, [0.0; 3], 0.0),
            fixed(1, end, 0.0),
            mass(2, end, 1.0),
            pulley(3, [0.5, 0.0, 0.0], 0.05, 0.0, 0.0),
        ],
        vec![segment(0, 1, 1.0, [0.0; 3], end, f64::INFINITY, 0.0, 1)],
    );
    let control = w.fork();
    let original_path = w.path_data(0).as_ptr();
    for split in [0.0, 1.0] {
        w.options[opt::SPLIT_JOINTS] = split;
        assert_eq!(w.step(0.002), Err(StepError::Unconverged));
        assert_eq!(w.entities[2][ent::POSITION + 1], end[1]);
        assert_eq!(w.path_data(0).as_ptr(), original_path);
        assert_eq!(seg_count(&mut w, 0), 1);
        assert_eq!(w.topology_version, 0);
    }
    w.options[opt::SPLIT_JOINTS] = 0.0;
    // A very small finite compliance on a slack row overflows the trial
    // impulse before projection. Clamping +infinity to zero would hide it.
    w.path_data(0)[HEADER + 2 * LINK + 3] = 2.0;
    w.path_data(0)[hdr::COMPLIANCE_PER_LENGTH] = 1e-320;
    assert_eq!(w.step(0.5), Err(StepError::NonFinite));
    w.path_data(0)[HEADER + 2 * LINK + 3] = 1.0;
    let mut reference = control;
    for world in [&mut w, &mut reference] {
        world.path_data(0)[hdr::COMPLIANCE_PER_LENGTH] = 1e-4;
    }
    w.entities[2][ent::VELOCITY] = f64::MAX;
    assert_eq!(w.step(2.0), Err(StepError::NonFinite));
    w.entities[2][ent::VELOCITY] = 0.0;
    for world in [&mut w, &mut reference] {
        world.step(0.002).unwrap();
    }
    for (a, b) in w
        .entities
        .iter()
        .flatten()
        .zip(reference.entities.iter().flatten())
    {
        assert_eq!(a.to_bits(), b.to_bits());
    }
    assert_eq!(tension(&mut w, 0, 0), tension(&mut reference, 0, 0));
    // With a feasible rope the same trial inserts a real guide.
    w.options[opt::SPLIT_JOINTS] = 1.0;
    w.step(0.002).unwrap();
    assert_eq!(seg_count(&mut w, 0), 2);
}

#[test]
fn exhausted_passes_on_a_connected_chain_report_failure() {
    // All 65 masses accelerate together before the first rope takes up
    // gravity. A finite pass limit cannot propagate a balanced tension
    // through this stiff chain at the requested accuracy.
    let mut entities = vec![fixed(0, [0.0; 3], 0.0)];
    let mut paths = Vec::new();
    for i in 1..=65 {
        let p = [0.0, -(i as f64), 0.0];
        let q = [0.0, p[1] + 1.0, 0.0];
        entities.push(mass(i, p, 1.0));
        paths.push(segment(i - 1, i, 1.0, q, p, 1e10, 0.0, i));
    }
    let mut w = world(entities, paths);
    assert_eq!(
        w.step(0.002),
        Err(hp_sim5_cable_solver::engine::StepError::Unconverged)
    );
    assert_eq!(w.entities[65][ent::POSITION + 1], -65.0);
    assert_eq!(tension(&mut w, 0, 0), 0.0);
}

#[test]
fn dense_corrections_must_satisfy_every_row_in_finite_arithmetic() {
    let mut work = ActiveSetWork::default();
    let mut delta = [0.0; 2];
    // Rounded division leaves a 1.49e-8 residual on this active row.
    assert!(active_set_step(
        &[1.1],
        1,
        &[-100000000.2],
        &[0.0],
        1e-12,
        &mut work,
        &mut delta
    )
    .is_err());
    // The slack row's predicted residual overflows even though the
    // loaded row has a finite impulse and every input is finite.
    assert_eq!(
        active_set_step(
            &[1.0, 0.0, 1.0, 1.0],
            2,
            &[-1.4e308, 1.4e308],
            &[0.0; 2],
            1e-12,
            &mut work,
            &mut delta
        ),
        Err(LinearError::InvalidStep)
    );
}
