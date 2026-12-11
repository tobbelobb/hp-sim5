//! FINDING 2 (low severity). A 1 kg mass hangs at rest from three identical ropes (EA 20 kN) whose
//! anchors lie on a unit circle 1 m above it. The simulated rest pose matches the analytic
//! equilibrium to ~1e-10 m, but the reported segment tension (|lambda|/dt^2, directions frozen at the
//! gravity-predicted pose) is lower than the rope law EA*(s-l0)/s at that pose, and the reported
//! tensions do not balance the weight. The deficit scales with dt^2 and vanishes for a vertical rope.
use failhunt_probes::{common::*, unique, p3};
fn run(n: usize, rho: f64, dt: f64) -> (f64, f64, f64, f64) {
    let (m, ea) = (1.0, 2e4);
    let mut es: Vec<Entity> = (0..n).map(|k| { let th = 2.0 * PI * k as f64 / n as f64; fixed(k, [rho * th.cos(), 0.0, rho * th.sin()], 0.0) }).collect();
    es.push(mass(n, [0.0, -1.0, 0.0], m));
    let l0 = (rho * rho + 1.0).sqrt();
    let paths = (0..n).map(|k| unique(path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)],
        &[Seg { a: k, b: n, rest: l0, pa: p3(&es[k]), pb: p3(&es[n]) }], ea, 50.0), k)).collect();
    let mut w = world(es, paths);
    for _ in 0..(20.0 / dt) as usize { w.step(dt).unwrap(); }
    let y = -w.entities[n][ent::POSITION + 1];
    let s = (rho * rho + y * y).sqrt();
    let t_rep = tension(&mut w, 0, 0);
    let t_law = ea * (s - l0) / s;
    // Analytic equilibrium depth by bisection on n*T(y)*y/s = m*g.
    let f = |y: f64| { let s = (rho * rho + y * y).sqrt(); n as f64 * ea * (s - l0) / s * y / s - m * G };
    let (mut lo, mut hi) = (1.0, 1.1);
    for _ in 0..200 { let mid = 0.5 * (lo + hi); if f(mid) > 0.0 { hi = mid } else { lo = mid } }
    (y - lo, t_rep, t_law, n as f64 * t_rep * y / s - m * G)
}
fn main() {
    let mut worst: f64 = 0.0;
    for &(n, rho) in &[(3usize, 1.0f64), (3, 0.1), (1, 0.0)] {
        for &dt in &[0.0005, 0.001, 0.002] {
            let (dy, t_rep, t_law, imbalance) = run(n, rho, dt);
            let rel = (t_rep - t_law) / t_law;
            if n == 3 && rho == 1.0 { worst = worst.max(rel.abs()); }
            println!("ropes={n} anchor radius={rho} m dt={:.1} ms: pose error vs analytic {dy:+.2e} m, reported T {t_rep:.9} N, rope law at pose {t_law:.9} N (rel {rel:+.3e}), vertical force imbalance of reported tensions {imbalance:+.3e} N",
                dt * 1e3);
        }
    }
    println!("expected relative deficit ~ g*dt^2*cos^2(theta)/(s*sin(theta)) = {:.3e} at 2 ms for the 45 deg case", 9.81 * 0.002f64.powi(2) * 0.5 / 1.0);
    if worst > 1e-6 { println!("FAIL: reported tension at static equilibrium deviates from the rope law by {worst:.3e} (relative)"); std::process::exit(1); }
    println!("PASS");
}
