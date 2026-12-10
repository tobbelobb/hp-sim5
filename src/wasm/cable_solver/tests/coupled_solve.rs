//! The coupled (Newton/Schur) cable solve is a numerical alternative to the
//! Gauss-Seidel sweeps: it must reach the same physical answer (the solution of
//! the same discrete problem), not a different model.
mod common;
use common::*;
use hp_sim5_cable_solver::NewtonCfg;

/// Worn-wheel Atwood machine (frictional wrap, wheel inertia, bearing drag, rim
/// slip) stepped with the given solver. Returns acceleration and rim/line travel.
fn atwood(mu: f64, rim: f64, bearing: f64, iterations: f64, newton: Option<NewtonCfg>) -> (f64, f64) {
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
    let mut w = world(es, vec![path(&links, &segs, 1e6, 1e3, iterations)]);
    w.tuning.newton = newton;
    let dt = 0.0005;
    for _ in 0..400 {
        w.step(dt).unwrap();
    }
    let (v0, y0, angle0) = (vy(&w, 1), y(&w, 1), w.entities[0][66]);
    for _ in 0..400 {
        w.step(dt).unwrap();
    }
    let travel = y0 - y(&w, 1);
    let turned = (w.entities[0][66] - angle0).abs() * r;
    (-(vy(&w, 1) - v0) / (400.0 * dt), if travel.abs() > 1e-6 { turned / travel } else { turned })
}

#[test]
fn newton_matches_converged_gauss_seidel_on_frictional_wheel() {
    let cfg = NewtonCfg { max_iter: 4, tol: 1e-10, check: true, fallback: true };
    for (mu, rim, bearing) in [(0.5, 1e-4, 0.1), (0.5, 1e-4, 1.0), (0.1, 1e-4, 1.0), (0.5, 0.5, 0.0), (0.0, 0.5, 0.1)] {
        let truth = atwood(mu, rim, bearing, 400.0, None);
        let coupled = atwood(mu, rim, bearing, 1.0, Some(cfg));
        let sweep = atwood(mu, rim, bearing, 1.0, None);
        eprintln!("mu {mu} rim {rim} bearing {bearing}: truth {truth:.6?} newton {coupled:.6?} one sweep {sweep:.6?}");
        assert!((truth.0 - coupled.0).abs() < 1e-4, "acceleration {truth:?} vs {coupled:?}");
        assert!((truth.1 - coupled.1).abs() < 1e-4, "rim travel {truth:?} vs {coupled:?}");
    }
}
