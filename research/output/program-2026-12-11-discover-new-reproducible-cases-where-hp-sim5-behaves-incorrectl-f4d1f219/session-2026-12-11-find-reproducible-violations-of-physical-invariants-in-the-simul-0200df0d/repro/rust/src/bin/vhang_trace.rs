use failhunt_probes::{common::*, unique, p3};

fn main() {
    let args: Vec<f64> = std::env::args().skip(1).map(|s| s.parse().unwrap()).collect();
    let (ea, damp, m, dt) = (args.get(0).copied().unwrap_or(2e4), args.get(1).copied().unwrap_or(50.0), args.get(2).copied().unwrap_or(2.0), args.get(3).copied().unwrap_or(0.001));
    let es = vec![fixed(0, [-1.0, 0.0, 0.0], 0.0), fixed(1, [1.0, 0.0, 0.0], 0.0), mass(2, [0.0, -1.0, 0.0], m)];
    let l = 2f64.sqrt();
    let mk = |a: usize| path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)], &[Seg { a, b: 2, rest: l, pa: p3(&es[a]), pb: p3(&es[2]) }], ea, damp);
    let paths = vec![unique(mk(0),0), unique(mk(1),1)];
    let mut w = world(es, paths);
    let steps = (20.0 / dt) as usize;
    for k in 0..=steps {
        if k % (steps / 40) == 0 || k < 5 {
            let p = p3(&w.entities[2]);
            let s0 = ((p[0] + 1.0).powi(2) + p[1].powi(2)).sqrt();
            let s1 = ((p[0] - 1.0).powi(2) + p[1].powi(2)).sqrt();
            let (vx, vy) = (w.entities[2][ent::VELOCITY], w.entities[2][ent::VELOCITY + 1]);
            let (r0, r1, t0, t1) = (rest(&mut w, 0, 0), rest(&mut w, 1, 0), tension(&mut w, 0, 0), tension(&mut w, 1, 0));
            println!("t={:.3} x={:+.6e} y={:+.9} vx={:+.3e} vy={:+.3e} rest=({:.9},{:.9}) span=({:.9},{:.9}) T=({:.4},{:.4})",
                k as f64 * dt, p[0], p[1], vx, vy, r0, r1, s0, s1, t0, t1);
        }
        if k < steps { if let Err(e) = w.step(dt) { println!("step {k} error {e:?}"); break; } }
    }
}
