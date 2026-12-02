//! B1 sheave friction (planning/b1-sheave-friction-spec.md): a passive wheel
//! with `bearing:frictionTorque` tau holds a tension difference of at most
//! Delta = tau / r_eff, r_eff the wheel radius plus half the line thickness
//! when layering is on. Strand k, past n_k such wheels from the driven end,
//! carries T0 - s*n_k*Delta while the line moves (s = +1 reeling in).
mod common;
use common::*;

const EA: f64 = 1e5;
const R: f64 = 0.05;
const HALF: f64 = 5e-4; // half line thickness
const TAU: f64 = 0.01; // Nm
const DT: f64 = 0.001;

fn delta() -> f64 {
    TAU / (R + HALF)
}

/// Driven end (0) -> three half-wrapped wheels (1, 2, 3; over, under, over) ->
/// fixed end (4). Every span is a vertical metre. `lossy` gives the wheels a
/// worn bearing; otherwise the middle wheel is a frictionless pinhole and wheels 1 and
/// 3 have ideal bearings.
fn chain(lossy: bool) -> PhysicsWorld {
    let r = R + HALF;
    let bearing = lossy.then_some(TAU);
    let middle = if lossy {
        wheel(2, [2.0 * r, -1.0, 0.0], R, 0.5, 1e-4 * R * R, bearing)
    } else {
        fixed(2, [2.0 * r, -1.0, 0.0], 0.0)
    };
    let es = vec![
        fixed(0, [-r, -1.0, 0.0], 0.0),
        wheel(1, [0.0, 0.0, 0.0], R, 0.5, 1e-4 * R * R, bearing),
        middle,
        wheel(3, [4.0 * r, 0.0, 0.0], R, 0.5, 1e-4 * R * R, bearing),
        fixed(4, [5.0 * r, -1.0, 0.0], 0.0),
    ];
    let (bottom_in, bottom_out) = if lossy { (r, 3.0 * r) } else { (2.0 * r, 2.0 * r) };
    let span = |a, b, pa: [f64; 3], pb: [f64; 3]| {
        let rest = ((pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2)).sqrt();
        Seg { a, b, rest, pa, pb }
    };
    let segs = [
        span(0, 1, [-r, -1.0, 0.0], [-r, 0.0, 0.0]),
        span(1, 2, [r, 0.0, 0.0], [bottom_in, -1.0, 0.0]),
        span(2, 3, [bottom_out, -1.0, 0.0], [3.0 * r, 0.0, 0.0]),
        span(3, 4, [5.0 * r, 0.0, 0.0], [5.0 * r, -1.0, 0.0]),
    ];
    let middle_link = if lossy { (ROLLING, false, PI * r) } else { (PINHOLE, true, 0.0) };
    let links = [
        (ATTACHMENT, true, 0.0),
        (ROLLING, true, PI * r),
        middle_link,
        (ROLLING, true, PI * r),
        (ATTACHMENT, true, 0.0),
    ];
    let mut d = path(&links, &segs, EA, 0.0, 10.0);
    d[6] = HALF;
    let mut w = world(es, vec![d]);
    w.options[1] = 0.0; // no gravity: only the driven end loads the line
    w.options[3] = 1.0; // layering: the line runs at r + HALF
    w
}

fn tensions(w: &mut PhysicsWorld) -> Vec<f64> {
    (0..4).map(|i| tension(w, 0, i)).collect()
}

/// Move the driven end to `y` over `steps`, then hold it for 200 steps.
fn drive(w: &mut PhysicsWorld, y: f64, steps: usize) -> Vec<f64> {
    let y0 = w.entities[0][1];
    for k in 1..=steps {
        w.entities[0][1] = y0 + (y - y0) * k as f64 / steps as f64;
        w.step(DT).unwrap();
    }
    for _ in 0..200 {
        w.step(DT).unwrap();
    }
    tensions(w)
}

/// Tension drops across the wheels, driven end first.
fn drops(t: &[f64]) -> Vec<f64> {
    t.windows(2).map(|p| p[0] - p[1]).collect()
}

#[test]
fn worn_wheels_step_tension_by_torque_over_radius() {
    let delta = delta();
    let mut w = chain(true);
    let y0 = w.entities[0][1];
    // Reel in: 1.2 mm over the 4 m line, about 30 N.
    let t_in = drive(&mut w, y0 - 1.2e-3, 2000);
    // Pay out half of it.
    let t_out = drive(&mut w, y0 - 0.6e-3, 2000);
    let (d_in, d_out) = (drops(&t_in), drops(&t_out));
    eprintln!("Delta {delta:.5} N; reel in T {t_in:.4?} drops {d_in:.5?}; pay out T {t_out:.4?} drops {d_out:.5?}");
    for (d_in, d_out) in d_in.iter().zip(&d_out) {
        assert!((d_in - delta).abs() < 2e-3 * delta, "reel-in drop {d_in} vs {delta}");
        assert!((d_out + delta).abs() < 2e-3 * delta, "payout drop {d_out} vs {}", -delta);
    }
}

#[test]
fn worn_wheels_hold_inside_the_band() {
    let delta = delta();
    let mut w = chain(true);
    let y0 = w.entities[0][1];
    let held = drive(&mut w, y0 - 1.2e-3, 2000);
    // Back off the driven end by a tension drop of Delta in its own span: wheel 1
    // goes from the reel-in edge of its band to its middle, the rest stay put.
    let y = w.entities[0][1];
    let backed = drive(&mut w, y + delta / EA, 200);
    eprintln!("held {:.5?}; backed off {:.5?}", drops(&held), drops(&backed));
    assert!((held[0] - backed[0] - delta).abs() < 0.02 * delta, "driven span {} -> {}", held[0], backed[0]);
    assert!(drops(&backed)[0].abs() < 0.02 * delta, "wheel 1 drop {}", drops(&backed)[0]);
    for i in 1..4 {
        assert!((held[i] - backed[i]).abs() < 0.02 * delta, "span {i} moved {} -> {}", held[i], backed[i]);
    }
}

#[test]
fn ideal_wheels_and_pinholes_pass_tension_unchanged() {
    let mut w = chain(false);
    let y0 = w.entities[0][1];
    let t_in = drive(&mut w, y0 - 1.2e-3, 2000);
    let t_out = drive(&mut w, y0 - 0.6e-3, 2000);
    eprintln!("zero-loss reel in {t_in:.6?}; pay out {t_out:.6?}");
    for t in [t_in, t_out] {
        for d in drops(&t) {
            assert!(d.abs() < 1e-6 * t[0], "drop {d} at {}", t[0]);
        }
    }
}
