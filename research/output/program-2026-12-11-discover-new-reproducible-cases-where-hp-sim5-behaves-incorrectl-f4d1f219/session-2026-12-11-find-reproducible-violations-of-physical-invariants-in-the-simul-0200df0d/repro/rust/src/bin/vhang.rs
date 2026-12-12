//! Mass hanging in a V from two anchors. Checks mirror symmetry, statics and swap invariance.
use failhunt_probes::{common::*, unique, p3};



fn build(ax: f64, bx: f64, ea: f64, damp: f64, m: f64, order_swap: bool) -> PhysicsWorld {
    let es = vec![fixed(0, [ax, 0.0, 0.0], 0.0), fixed(1, [bx, 0.0, 0.0], 0.0), mass(2, [0.0, -1.0, 0.0], m)];
    let mk = |a: usize| {
        let l = ((es[a][0]).powi(2) + 1.0).sqrt();
        path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)],
             &[Seg { a, b: 2, rest: l, pa: p3(&es[a]), pb: p3(&es[2]) }], ea, damp)
    };
    let paths = if order_swap { vec![unique(mk(1),1), unique(mk(0),0)] } else { vec![unique(mk(0),0), unique(mk(1),1)] };
    world(es, paths)
}

fn main() {
    let (ea, damp, m) = (2.0e4, 50.0, 2.0);
    for &swap in &[false, true] {
        let mut w = build(-1.0, 1.0, ea, damp, m, swap);
        for _ in 0..20000 { w.step(0.001).unwrap(); }
        let p = p3(&w.entities[2]);
        let t0 = tension(&mut w, 0, 0); let t1 = tension(&mut w, 1, 0);
        println!("swap={swap} pos=({:.12e},{:.12e},{:.3e}) T=({t0:.9},{t1:.9}) vel=({:.3e},{:.3e})", p[0], p[1], p[2], w.entities[2][ent::VELOCITY], w.entities[2][ent::VELOCITY+1]);
    }
}
