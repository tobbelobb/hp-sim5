//! A point mass hanging from N identical cables whose anchors sit on a horizontal circle.
//! Symmetry gives every cable the same tension T with N*T*sin(theta) = m*g.
//! args: N ea damping mass dt steps radius
use failhunt_probes::{common::*, unique, p3};
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let g = |i: usize, d: f64| a.get(i).map(|s| s.parse().unwrap()).unwrap_or(d);
    let (n, ea, damp, m, dt, steps, rho) = (g(0, 8.0) as usize, g(1, 2e4), g(2, 50.0), g(3, 1.0), g(4, 0.001), g(5, 5000.0) as usize, g(6, 1.0));
    let mut es = Vec::new();
    for k in 0..n {
        let th = 2.0 * PI * k as f64 / n as f64;
        es.push(fixed(k, [rho * th.cos(), 0.0, rho * th.sin()], 0.0));
    }
    es.push(mass(n, [0.0, -1.0, 0.0], m));
    let l0 = (rho * rho + 1.0).sqrt();
    let paths: Vec<_> = (0..n).map(|k| unique(path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)],
        &[Seg { a: k, b: n, rest: l0, pa: p3(&es[k]), pb: p3(&es[n]) }], ea, damp), k)).collect();
    let mut w = world(es, paths);
    let mut err = None;
    let mut done = 0;
    for s in 0..steps { if let Err(e) = w.step(dt) { err = Some((s, e)); break; } done = s + 1; }
    let p = p3(&w.entities[n]);
    let ts: Vec<f64> = (0..n).map(|k| tension(&mut w, k, 0)).collect();
    let (tmin, tmax) = ts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &t| (a.min(t), b.max(t)));
    let span = (rho * rho + p[1] * p[1]).sqrt();
    let t_static = m * G / (n as f64 * (-p[1]) / span);
    println!("N={n} steps_done={done} err={err:?} pos=({:.3e},{:.12},{:.3e}) T[min,max]=({tmin:.9},{tmax:.9}) T_static={t_static:.9} sumFy_resid={:.3e}",
        p[0], p[1], p[2], ts.iter().sum::<f64>() * (-p[1]) / span - m * G);
}
