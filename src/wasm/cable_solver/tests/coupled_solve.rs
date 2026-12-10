//! The coupled solve is a numerical alternative to the Gauss-Seidel sweeps for the same discrete
//! problem. These tests pin its contract: it accepts only converged, admissible solutions that
//! agree with converged sweeps; every other attempt is declined with a stated reason and leaves
//! the world bit-identical to a production-only run; and `SolveReport` lets a test tell the two
//! apart so that a passing comparison cannot silently have exercised only the sweeps.
mod common;
use common::*;
use hp_sim5_cable_solver::{active_set_step, ActiveSetWork, CoupledConfig, Fallback, Outcome};

const R: f64 = 0.03;
const HYBRID: f64 = 3.0;

/// Everything a step can change, as bits, so equality means bit-identical.
fn bits(w: &mut PhysicsWorld) -> Vec<u64> {
    let mut out: Vec<u64> = w.entities.iter().flat_map(|e| e.iter().map(|x| x.to_bits())).collect();
    for p in 0..w.path_count() {
        out.extend(w.path_data(p).iter().map(|x| x.to_bits()));
    }
    out
}

fn config(tolerance: f64) -> CoupledConfig {
    CoupledConfig::new(tolerance)
}

/// Worn-wheel Atwood machine: frictional wrap, wheel inertia, bearing drag.
fn atwood(mu: f64, rim: f64, bearing: f64) -> PhysicsWorld {
    let (m1, m2, r) = (2.0, 1.0, 0.05);
    let es = vec![
        wheel(0, [0.0; 3], r, mu, rim * r * r, Some(bearing)),
        mass(1, [-r, -1.0, 0.0], m1),
        mass(2, [r, -1.0, 0.0], m2),
    ];
    let segs = [
        Seg { a: 1, b: 0, rest: 1.0, pa: [-r, -1.0, 0.0], pb: [-r, 0.0, 0.0] },
        Seg { a: 0, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] },
    ];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, PI * r), (ATTACHMENT, true, 0.0)];
    world(es, vec![path(&links, &segs, 1e6, 1e3, 10.0)])
}

/// A motor spool at the origin whose line leaves its top towards an anchor 1 m away, pretensioned
/// to 10 N: the motor's cable torque, stiffness and damping observations are in slots 58–60, 68.
fn spool_on_line(torque_mode: bool, damping: f64) -> PhysicsWorld {
    let mut s = wheel(0, [0.0; 3], R, 0.0, 1e-3, None);
    s[75] += 16.0;
    s[109] = 1.0;
    s[110] = 50.0;
    s[111] = 0.0;
    s[112] = 1e12;
    s[115..121].copy_from_slice(&[0.0, 0.0, 0.0, 1.0, 0.0, 1.0]);
    if torque_mode {
        s[57] = 1.0;
        s[114] = 10.0 * R;
    }
    let anchor = fixed(1, [1.0, R, 0.0], 0.0);
    let segs = [Seg { a: 0, b: 1, rest: 0.999, pa: [0.0, R, 0.0], pb: [1.0, R, 0.0] }];
    let links = [(HYBRID, false, 0.0), (ATTACHMENT, false, 0.0)];
    let mut w = world(vec![s, anchor], vec![path(&links, &segs, 1e4, damping, 4.0)]);
    w.options[1] = 0.0;
    w
}

/// A closed-loop motor spool (torque limit 0.05 N·m) holding a hanging mass.
fn hanging(load_nm: f64, stiffness: f64) -> PhysicsWorld {
    let mut s = wheel(0, [0.0; 3], R, 0.0, 1e-4, None);
    s[75] += 16.0;
    s[109] = 0.05;
    s[110] = 50.0;
    s[111] = 0.0;
    s[112] = 1e12;
    s[113] = 1.0;
    s[115..121].copy_from_slice(&[1e-4, 0.01, 0.02, 0.5, 0.0, 1.0]);
    let m = mass(1, [R, -1.0, 0.0], load_nm / (R * G));
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [R, 0.0, 0.0], pb: [R, -1.0, 0.0] }];
    let links = [(HYBRID, false, 2.0), (ATTACHMENT, false, 0.0)];
    world(vec![s, m], vec![path(&links, &segs, stiffness, 10.0, 4.0)])
}

/// Two identical inextensible ropes to one mass: the coupled system is singular.
fn redundant_ropes() -> PhysicsWorld {
    let es = vec![mass(0, [0.0, -1.0, 0.0], 1.0), fixed(1, [0.0, 0.0, 0.0], 0.0)];
    let segs = || [Seg { a: 1, b: 0, rest: 1.0 - 1e-4, pa: [0.0; 3], pb: [0.0; 3] }];
    let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
    world(es, vec![path(&links, &segs(), f64::INFINITY, 0.0, 4.0), path(&links, &segs(), f64::INFINITY, 0.0, 4.0)])
}

/// Steps a production world; before every step forks it, gives the fork the coupled solve, and
/// steps both. Whenever every attempt of the fork's step was declined the two must be
/// bit-identical, whatever the history: a decline restores everything the attempt touched.
/// Returns the reference world, declined counts by reason and the number of accepted attempts.
fn lockstep(make: &dyn Fn() -> PhysicsWorld, cfg: CoupledConfig, steps: usize, dt: f64) -> (PhysicsWorld, [u64; 9], u64) {
    let mut reference = make();
    let mut totals = [0u64; 9];
    let mut accepted = 0;
    for step in 0..steps {
        let mut fork = reference.fork();
        fork.reset_solve_report();
        fork.settings.coupled = Some(cfg);
        reference.step(dt).unwrap();
        fork.step(dt).unwrap();
        let report = fork.solve_report().clone();
        accepted += report.accepted;
        for (t, d) in totals.iter_mut().zip(report.declined) {
            *t += d;
        }
        if report.accepted == 0 && report.declined_total() > 0 {
            assert_eq!(bits(&mut reference), bits(&mut fork), "step {step}: a declined attempt changed the result");
        } else {
            for (a, b) in reference.entities.iter().zip(&fork.entities) {
                for k in 0..3 {
                    assert!((a[k] - b[k]).abs() < 1e-6, "step {step}: an accepted step moved a body by {}", (a[k] - b[k]).abs());
                }
            }
        }
    }
    (reference, totals, accepted)
}

fn assert_declined_identically(name: &str, make: &dyn Fn() -> PhysicsWorld, cfg: CoupledConfig, reason: Fallback, dt: f64) {
    let (_, totals, _) = lockstep(make, cfg, 60, dt);
    let total: u64 = totals.iter().sum();
    assert!(totals[reason.index()] > 0, "{name}: expected {reason:?}, got {totals:?}");
    assert_eq!(total, totals[reason.index()], "{name}: other reasons {totals:?}");
}

#[test]
fn every_decline_reason_is_transactional() {
    // Pass budget: no correction allowed, the first gather is not converged.
    assert_declined_identically("pass budget", &|| atwood(0.5, 1e-4, 0.1), CoupledConfig { max_passes: 0, ..config(1e-7) }, Fallback::PassBudget, 0.0005);
    // The same on a torque-mode spool, whose stiffness/damping observations (slots 58, 60, 68) are recorded
    // only by the first correction: a declined attempt must neither record nor lose them.
    assert_declined_identically("pass budget, torque-mode spool", &|| spool_on_line(true, 50.0), CoupledConfig { max_passes: 0, ..config(1e-9) }, Fallback::PassBudget, 0.0005);
    // Torque margin: the drive carries more than 0% of its limit.
    assert_declined_identically("torque margin", &|| hanging(0.035, 1e4), CoupledConfig { torque_margin: 0.0, ..config(1e-7) }, Fallback::TorqueMargin, 0.002);
    // The default margin (50% of the limit) declines a motor held at 70% of its limit: production decides
    // torque-limit yield on intermediate iterates, so the coupled solve must not decide it at all there.
    assert_declined_identically("default torque margin", &|| hanging(0.035, 1e4), config(1e-7), Fallback::TorqueMargin, 0.002);
    // Nonlinearity: any residual after the first correction exceeds a zero limit.
    assert_declined_identically("nonlinear", &|| atwood(0.5, 1e-4, 0.1), CoupledConfig { linearization_limit: 0.0, tolerance: 1e-13, ..config(1e-7) }, Fallback::Nonlinear, 0.0005);
    // Zero-stiffness (damping-only) cable.
    assert_declined_identically("zero stiffness", &|| hanging(0.035, 0.0), config(1e-7), Fallback::ZeroStiffnessRow, 0.002);
    // Singular system: two redundant inextensible ropes.
    assert_declined_identically("singular", &redundant_ropes, config(1e-9), Fallback::SingularSystem, 0.002);
}

#[test]
fn accepted_solve_matches_converged_sweeps_and_is_reported_as_accepted() {
    for (name, make, dt) in [
        ("frictional wheel", Box::new(|| atwood(0.5, 1e-4, 0.1)) as Box<dyn Fn() -> PhysicsWorld>, 0.0005),
        ("torque-mode spool, damped line", Box::new(|| spool_on_line(true, 50.0)), 0.0005),
        ("position-mode spool, damped line", Box::new(|| spool_on_line(false, 50.0)), 0.0005),
    ] {
        let mut truth = make();
        truth.settings.iterations = Some(400);
        let mut coupled = make();
        coupled.settings.coupled = Some(config(1e-9));
        let mut worst = [0.0f64; 4];
        for step in 0..400 {
            if name.starts_with("torque-mode") && step == 0 {
                truth.entities[0][74] = 0.5;
                coupled.entities[0][74] = 0.5;
            }
            truth.step(dt).unwrap();
            coupled.step(dt).unwrap();
            for (e, (a, b)) in truth.entities.iter().zip(&coupled.entities).enumerate() {
                for k in 0..3 {
                    worst[0] = worst[0].max((a[k] - b[k]).abs());
                }
                if e == 0 {
                    // Spool angle, cable torque, and the stiffness/damping observations of slots 58, 60, 68.
                    worst[1] = worst[1].max((a[66] - b[66]).abs());
                    worst[2] = worst[2].max((a[59] - b[59]).abs());
                    for slot in [58, 60, 68] {
                        worst[3] = worst[3].max((a[slot] - b[slot]).abs() / (1.0 + a[slot].abs()));
                    }
                }
            }
        }
        let report = coupled.solve_report();
        eprintln!("{name}: {report:?} worst {worst:?}");
        // The sweeps must not have done the work.
        assert_eq!(report.accepted, report.attempts, "{name}: {report:?}");
        assert!(report.passes > 0, "{name}: no correction was ever applied: {report:?}");
        assert!(matches!(report.last, Some(Outcome::Accepted { .. })));
        if name.starts_with("torque-mode") {
            // The comparison is only meaningful if the observations are non-trivial.
            let e = &coupled.entities[0];
            assert!(e[60] > 0.0 && e[58] > 0.0 && e[68] as u32 & 7 == 7, "{name}: slots 58/60/68 = {} {} {}", e[58], e[60], e[68]);
        }
        assert!(worst[0] < 1e-8 && worst[1] < 1e-6 && worst[2] < 1e-5 && worst[3] < 1e-6, "{name}: {worst:?}");
    }
}

#[test]
fn row_audit_shows_both_solvers_satisfy_the_discrete_equations() {
    let mut sweeps = atwood(0.5, 1e-4, 0.1);
    sweeps.settings.audit = true;
    sweeps.settings.iterations = Some(200);
    let mut coupled = atwood(0.5, 1e-4, 0.1);
    coupled.settings.audit = true;
    coupled.settings.coupled = Some(config(1e-9));
    for _ in 0..100 {
        sweeps.step(0.0005).unwrap();
        coupled.step(0.0005).unwrap();
    }
    assert!(coupled.solve_report().accepted > 0);
    for (name, w) in [("sweeps", &sweeps), ("coupled", &coupled)] {
        assert!(!w.row_audit().is_empty());
        for a in w.row_audit() {
            assert!(a.violation() < 1e-8, "{name}: {a:?}");
            assert!(a.lambda <= 0.0 && a.lambda.is_finite(), "{name}: {a:?}");
        }
    }
}

#[test]
fn default_world_never_attempts_the_coupled_solve() {
    let mut w = atwood(0.5, 1e-4, 0.1);
    for _ in 0..20 {
        w.step(0.0005).unwrap();
    }
    assert_eq!(w.solve_report().attempts, 0);
    w.options[19] = 1e-7;
    for _ in 0..20 {
        w.step(0.0005).unwrap();
    }
    assert!(w.solve_report().attempts > 0, "options[19] must select the coupled solve");
}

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
        assert_eq!(active_set_step(&m, 2, &r, &l, 1e-9, &mut work, &mut delta), Err(Fallback::InvalidStep));
    }
    // Singular active system.
    assert_eq!(
        active_set_step(&[1.0, 1.0, 1.0, 1.0], 2, &[-1.0, -1.0], &[0.0, 0.0], 1e-9, &mut work, &mut delta),
        Err(Fallback::SingularSystem)
    );
    // Ill-conditioned, not exactly singular: the pivot is below 1e-12 of the largest entry.
    assert_eq!(
        active_set_step(&[1.0, 1.0, 1.0, 1.0 + 1e-14], 2, &[-1.0, -1.0], &[0.0, 0.0], 1e-9, &mut work, &mut delta),
        Err(Fallback::SingularSystem)
    );
}

#[test]
fn active_set_step_returns_only_unilateral_solutions() {
    let mut work = ActiveSetWork::default();
    let mut delta = vec![0.0; 3];
    // Deterministic pseudo-random symmetric positive systems with mixed-sign residuals.
    let mut seed = 7u64;
    let mut next = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 33) as f64 / (1u64 << 31) as f64) - 0.5
    };
    let (mut solved, mut refused) = (0, 0);
    for _ in 0..2000 {
        let a: Vec<f64> = (0..9).map(|_| next()).collect();
        let mut m = vec![0.0; 9];
        for i in 0..3 {
            for j in 0..3 {
                m[i * 3 + j] = (0..3).map(|k| a[i * 3 + k] * a[j * 3 + k]).sum::<f64>() + if i == j { 0.5 } else { 0.0 };
            }
        }
        let r: Vec<f64> = (0..3).map(|_| next()).collect();
        let l: Vec<f64> = (0..3).map(|_| if next() > 0.0 { -next().abs() } else { 0.0 }).collect();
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

/// A mass falls on a damped rope that is slack by 1 cm. In the steps just before it tightens, damping
/// alone would pull the still-slack rope taut (residual < 0 while the rope is geometrically slack).
/// Whether the sweeps wake such a rope depends on their transient geometry, so the attempt declines.
fn falling_on_damped_rope(damping: f64) -> PhysicsWorld {
    let es = vec![mass(0, [0.0, -1.0, 0.0], 1.0), fixed(1, [0.0, 0.0, 0.0], 0.0)];
    let segs = [Seg { a: 1, b: 0, rest: 1.01, pa: [0.0; 3], pb: [0.0; 3] }];
    let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
    world(es, vec![path(&links, &segs, 1e4, damping, 10.0)])
}

#[test]
fn damping_that_would_hold_a_slack_rope_is_declined_and_identical_to_production() {
    let make = || falling_on_damped_rope(200.0);
    let (_, totals, _) = lockstep(&make, config(1e-7), 80, 0.002);
    assert!(totals[Fallback::SlackDamping.index()] > 0, "{totals:?}");
    // With the decline switched off the attempt is accepted (analysis mode), which is how the
    // decline is shown to be about this situation and not about something else.
    let mut lenient = make();
    lenient.settings.coupled = Some(CoupledConfig { decline_slack_held: false, ..config(1e-7) });
    for _ in 0..80 {
        lenient.step(0.002).unwrap();
    }
    assert_eq!(lenient.solve_report().declined_for(Fallback::SlackDamping), 0);
}

/// An indefinite system (never produced by cables, whose matrix is positive definite, but possible
/// if the linearisation is wrong) can make the release/admit loop cycle. The routine must give up
/// with `ActiveSetUnsettled` rather than return whatever iterate it stopped on.
#[test]
fn active_set_step_gives_up_instead_of_cycling() {
    let mut work = ActiveSetWork::default();
    let mut delta = vec![0.0; 2];
    let result = active_set_step(&[-1.0, 1.0, 1.0, -2.0], 2, &[-2.0, -1.0], &[-2.0, 0.0], 1e-9, &mut work, &mut delta);
    assert_eq!(result, Err(Fallback::ActiveSetUnsettled));
    // A singular system is reported as such.
    let result = active_set_step(&[1.0, 1.0, 1.0, 1.0], 2, &[-1.0, -1.0], &[-1.0, -1.0], 1e-9, &mut work, &mut delta);
    assert_eq!(result, Err(Fallback::SingularSystem));
}

/// Thresholds that are NaN, infinite or non-positive would make comparisons in the solve pass silently
/// (`x > NaN` is false): the whole attempt is refused and the production sweeps run.
#[test]
fn invalid_configuration_is_refused_not_interpreted() {
    let bad = [
        ("NaN tolerance", CoupledConfig { tolerance: f64::NAN, ..config(1e-7) }),
        ("infinite tolerance", CoupledConfig { tolerance: f64::INFINITY, ..config(1e-7) }),
        ("zero tolerance", CoupledConfig { tolerance: 0.0, ..config(1e-7) }),
        ("negative tolerance", CoupledConfig { tolerance: -1e-7, ..config(1e-7) }),
        ("NaN torque margin", CoupledConfig { torque_margin: f64::NAN, ..config(1e-7) }),
        ("negative torque margin", CoupledConfig { torque_margin: -0.1, ..config(1e-7) }),
        ("NaN linearization limit", CoupledConfig { linearization_limit: f64::NAN, ..config(1e-7) }),
        ("infinite linearization limit", CoupledConfig { linearization_limit: f64::INFINITY, ..config(1e-7) }),
    ];
    for (name, cfg) in bad {
        assert!(!cfg.is_valid(), "{name}");
        assert_declined_identically(name, &|| atwood(0.5, 1e-4, 0.1), cfg, Fallback::InvalidConfig, 0.0005);
    }
    assert!(config(1e-7).is_valid());
    // Through the production switch: an infinite `options[19]` must not mean "accept anything".
    let mut w = atwood(0.5, 1e-4, 0.1);
    w.options[19] = f64::INFINITY;
    w.step(0.0005).unwrap();
    assert_eq!(w.solve_report().declined_for(Fallback::InvalidConfig), 1);
    assert_eq!(w.solve_report().accepted, 0);
}

/// `f64::max(x, NaN)` is `x`: a running maximum of row violations skips a poisoned row and reports
/// convergence. A non-finite error, residual or multiplier must be reported as such.
#[test]
fn non_finite_row_residual_is_never_accepted() {
    let mut w = atwood(0.5, 1e-4, 0.1);
    for _ in 0..3 {
        w.step(0.0005).unwrap();
    }
    // A NaN orientation of the wheel makes the geometry of both rows, hence their errors, NaN.
    w.entities[0][3] = f64::NAN;
    w.settings.coupled = Some(config(1e-7));
    w.settings.audit = true;
    let _ = w.step(0.0005);
    let report = w.solve_report();
    assert_eq!(report.accepted, 0, "{report:?}");
    assert_eq!(report.declined_for(Fallback::InvalidStep), 1, "{report:?}");
    assert!(w.row_audit().iter().any(|a| a.violation().is_nan()), "audit must not report a NaN row as satisfied");
}

// ---- Nonsymmetric systems -------------------------------------------------------------------
//
// The coupled matrix is `J·U + γ·Jd·U + α` with J (constraint gradient), Jd (damping-displacement
// gradient) and U (weighted force response) different objects, so it is not symmetric in general and
// positive definiteness of the symmetric part is not guaranteed. The active-set routine must then
// either return *a* solution of the one-sided problem or refuse; never a step that violates it.

/// Small deterministic generator.
struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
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
        let mut delta: Vec<f64> = (0..n).map(|k| if mask >> k & 1 == 1 { 0.0 } else { -mult[k] }).collect();
        if !active.is_empty() {
            let a = active.len();
            let mut sub = vec![0.0; a * a];
            let mut rhs = vec![0.0; a];
            for (i, &k) in active.iter().enumerate() {
                rhs[i] = r[k] - (0..n).filter(|j| mask >> j & 1 == 0).map(|j| m[k * n + j] * delta[j]).sum::<f64>();
                for (j, &k2) in active.iter().enumerate() {
                    sub[i * a + j] = m[k * n + k2];
                }
            }
            let Some(x) = solve_dense(sub, rhs) else { continue };
            for (i, &k) in active.iter().enumerate() {
                delta[k] = x[i];
            }
        }
        let ok = (0..n).all(|k| {
            let lam = mult[k] + delta[k];
            let pred = r[k] - (0..n).map(|j| m[k * n + j] * delta[j]).sum::<f64>();
            lam <= tol && if mask >> k & 1 == 1 { pred.abs() <= tol } else { pred >= -tol }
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
            s[i * n + j] = (0..n).map(|k| a[i * n + k] * a[j * n + k]).sum::<f64>() + if i == j { 0.3 } else { 0.0 };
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
    let tally = |name: &str, solved: usize, refused: usize| println!("{name}: solved {solved}, refused {refused}");
    for family in ["row/column weighted SPD (D1·S·D2, weights spanning 1e-3..1e3)", "SPD plus skew part", "general nonsymmetric (not necessarily P)"] {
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
            let mult: Vec<f64> = (0..n).map(|_| if rng.next() > 0.0 { -rng.next().abs() } else { 0.0 }).collect();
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
                assert_eq!(solutions.len(), 1, "{family} must have a unique solution, got {}", solutions.len());
            }
        }
        tally(family, solved, refused);
        if !family.starts_with("general") {
            // Refusal is safe but would defeat the purpose: it must be rare on P matrices.
            assert!(refused * 50 <= solved + refused, "{family}: refused {refused} of {}", solved + refused);
        } else {
            assert!(solved > 500, "general family solved only {solved}");
            println!("general family: {multi} of 1500 systems have several solutions");
        }
    }
}
