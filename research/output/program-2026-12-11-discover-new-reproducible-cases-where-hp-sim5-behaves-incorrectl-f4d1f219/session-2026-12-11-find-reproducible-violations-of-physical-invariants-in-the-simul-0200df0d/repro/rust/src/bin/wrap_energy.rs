//! Undamped pendulum whose line runs over a fixed frictionless roller; the wrap angle changes as it swings.
//! Mechanical energy (kinetic + gravity + elastic) must never increase.
//! args: vx ea dt seconds radius mu
use failhunt_probes::{common::*, p3};
fn seg_pt(w: &mut PhysicsWorld, i: usize, slot: usize) -> [f64; 3] {
    let n = seg_count(w, 0);
    let o = HEADER + (n + 1) * LINK + i * SEGMENT + slot;
    let d = w.path_data(0);
    [d[o], d[o + 1], d[o + 2]]
}
fn dist(a: [f64; 3], b: [f64; 3]) -> f64 { ((a[0]-b[0]).powi(2) + (a[1]-b[1]).powi(2) + (a[2]-b[2]).powi(2)).sqrt() }
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let g = |i: usize, d: f64| a.get(i).map(|s| s.parse().unwrap()).unwrap_or(d);
    let (vx, ea, dt, secs, r, mu) = (g(0, 2.0), g(1, 1e6), g(2, 0.001), g(3, 4.0), g(4, 0.1), g(5, 0.0));
    let m = 1.0;
    let anchor = [-1.0, r, 0.0];
    let es = vec![fixed(0, anchor, 0.0), pulley(1, [0.0, 0.0, 0.0], r, mu, 0.0), mass(2, [r, -1.0, 0.0], m)];
    let arc = 0.5 * PI * r;
    let segs = [
        Seg { a: 0, b: 1, rest: 1.0, pa: anchor, pb: [0.0, r, 0.0] },
        Seg { a: 1, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] },
    ];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, arc), (ATTACHMENT, true, 0.0)];
    let mut w = world(es, vec![path(&links, &segs, ea, 0.0)]);
    w.entities[2][ent::VELOCITY] = vx;
    let energy = |w: &mut PhysicsWorld| {
        let e = w.entities[2];
        let ke = 0.5 * m * (e[ent::VELOCITY].powi(2) + e[ent::VELOCITY + 1].powi(2) + e[ent::VELOCITY + 2].powi(2));
        let pe = m * G * e[ent::POSITION + 1];
        // Geometric length: two spans plus the arc between the tangent points (clockwise from t0 to t1).
        let (t0, t1) = (seg_pt(w, 0, seg::POINT_B), seg_pt(w, 1, seg::POINT_A));
        let (a0, a1) = (t0[1].atan2(t0[0]), t1[1].atan2(t1[0]));
        let mut sweep = a0 - a1; // clockwise angle
        while sweep < 0.0 { sweep += 2.0 * PI; }
        let len = dist(seg_pt(w, 0, seg::POINT_A), t0) + r * sweep + dist(t1, p3(&w.entities[2]));
        let l0 = material(w, 0);
        let el = if len > l0 { ea * ((len - l0) - l0 * (len / l0).ln()) } else { 0.0 };
        (ke + pe + el, ke, pe, el, sweep, stored(w, 0, 1))
    };
    let (e0, ..) = energy(&mut w);
    let mat0 = material(&mut w, 0);
    let (mut mat_drift, mut t_ratio) = (0.0f64, 0.0f64);
    let (mut gain, mut worst_step, mut at) = (0.0f64, 0.0f64, 0.0);
    let mut prev = e0;
    let steps = (secs / dt) as usize;
    let (mut smin, mut smax) = (f64::INFINITY, 0.0f64);
    for k in 0..steps {
        w.step(dt).unwrap();
        let (e, _, _, _, sweep, _) = energy(&mut w);
        mat_drift = mat_drift.max((material(&mut w, 0) - mat0).abs());
        let (ta, tb) = (tension(&mut w, 0, 0), tension(&mut w, 0, 1));
        if ta.max(tb) > 1.0 { t_ratio = t_ratio.max((ta - tb).abs() / ta.max(tb)); }
        smin = smin.min(sweep); smax = smax.max(sweep);
        if e - e0 > gain { gain = e - e0; at = (k + 1) as f64 * dt; }
        worst_step = worst_step.max(e - prev);
        prev = e;
    }
    let (e, ke, pe, el, _, st) = energy(&mut w);
    println!("vx={vx} EA={ea:e} dt={dt} r={r} mu={mu}: E0={e0:.6} Eend={e:.6} (ke {ke:.4} pe {pe:.4} el {el:.2e}) max gain {gain:.3e} J at t={at:.3}, max one-step rise {worst_step:.3e} J, wrap angle range [{smin:.3},{smax:.3}] rad, stored {st:.5}");
    println!("material drift max {mat_drift:.3e} m, max |T0-T1|/T {t_ratio:.3e}");
    println!("{}", if gain <= 1e-6 * m * G { "PASS" } else { "FAIL" });
}
