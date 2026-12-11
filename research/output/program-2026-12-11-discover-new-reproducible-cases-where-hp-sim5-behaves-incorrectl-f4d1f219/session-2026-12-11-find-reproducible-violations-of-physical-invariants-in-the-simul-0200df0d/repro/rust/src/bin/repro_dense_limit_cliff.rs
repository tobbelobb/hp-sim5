//! FINDING 1. A 0.1 kg point mass hangs from N identical 20 kN ropes whose anchors sit evenly on a
//! horizontal unit circle 1 m above it (production EA, production dt = 2 ms). The problem is
//! well posed and symmetric: every rope carries T with N*T*sin(theta) = m*g.
//! N = 64 rows is solved exactly by the dense correction. N = 65 rows exceeds MAX_DENSE_ROWS, falls
//! back to passes only, exhausts MAX_PASSES and the very first step is rejected (StepError::Unconverged),
//! so the world can never advance. Exit status 1 when the defect is present.
use failhunt_probes::{common::*, unique, p3};
use hp_sim5_cable_solver::engine::StepError;
fn run(n: usize, m: f64, ea: f64, dt: f64) -> (Result<(), StepError>, f64, f64, f64) {
    let mut es: Vec<Entity> = (0..n).map(|k| { let th = 2.0 * PI * k as f64 / n as f64; fixed(k, [th.cos(), 0.0, th.sin()], 0.0) }).collect();
    es.push(mass(n, [0.0, -1.0, 0.0], m));
    let l0 = 2f64.sqrt();
    let paths = (0..n).map(|k| unique(path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)],
        &[Seg { a: k, b: n, rest: l0, pa: p3(&es[k]), pb: p3(&es[n]) }], ea, 5.0), k)).collect();
    let mut w = world(es, paths);
    let mut res = Ok(());
    for _ in 0..1500 { res = w.step(dt); if res.is_err() { break; } }
    let y = w.entities[n][ent::POSITION + 1];
    let s = (1.0 + y * y).sqrt();
    let t_mean = (0..n).map(|k| tension(&mut w, k, 0)).sum::<f64>() / n as f64;
    // Analytic static tension at the simulated pose and the constitutive tension EA*(s-l0)/s.
    (res, y, m * G * s / (n as f64 * -y), t_mean)
}
fn main() {
    let (m, ea, dt) = (0.1, 2e4, 0.002);
    let mut defect = false;
    for n in [64usize, 65] {
        let (res, y, t_static, t_mean) = run(n, m, ea, dt);
        println!("N={n:>3} rows: result {:?}, mass y {y:.9} m, mean reported tension {t_mean:.6} N, static tension at that pose {t_static:.6} N", res);
        if n == 65 && res.is_err() { defect = true; }
    }
    println!("threshold scan (N=65, EA 20 kN, dt 2 ms): smallest mass that steps:");
    for &mm in &[0.05, 0.1, 0.15, 0.2, 0.3] { let (res, ..) = run(65, mm, ea, dt); println!("  m={mm} kg -> {}", if res.is_ok() { "ok".to_string() } else { format!("{res:?}") }); }
    if defect { println!("FAIL: 65 ropes on one mass cannot take a single step; 64 ropes solve exactly"); std::process::exit(1); }
    println!("PASS");
}
