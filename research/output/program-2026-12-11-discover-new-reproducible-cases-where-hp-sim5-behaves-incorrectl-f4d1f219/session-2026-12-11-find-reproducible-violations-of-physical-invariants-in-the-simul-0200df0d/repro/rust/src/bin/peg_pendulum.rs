//! Pendulum whose line catches a free peg (split) and releases it (merge).
//! Energy must not increase; material (rest + stored) must be conserved.
//! args: peg_x peg_y peg_r ea dt seconds layering damping
use failhunt_probes::{common::*, p3};
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let g = |i: usize, d: f64| a.get(i).map(|s| s.parse().unwrap()).unwrap_or(d);
    let (px, py, pr, ea, dt, secs, layering, damp) = (g(0, 0.03), g(1, -0.5), g(2, 0.02), g(3, 2e4), g(4, 0.002), g(5, 6.0), g(6, 0.0), g(7, 0.0));
    let m = 1.0;
    let es = vec![fixed(0, [0.0; 3], 0.0), mass(1, [1.0, 0.0, 0.0], m), pulley(2, [px, py, 0.0], pr, 0.0, 0.0)];
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [0.0; 3], pb: [1.0, 0.0, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)];
    let mut w = world(es, vec![path(&links, &segs, ea, damp)]);
    w.options[opt::SPLIT_JOINTS] = 1.0;
    w.options[opt::MERGE_JOINTS] = 1.0;
    w.options[opt::LAYERING] = layering;
    let energy = |w: &mut PhysicsWorld| {
        let e = w.entities[1];
        let ke = 0.5 * m * (e[ent::VELOCITY].powi(2) + e[ent::VELOCITY + 1].powi(2) + e[ent::VELOCITY + 2].powi(2));
        let pe = m * G * e[ent::POSITION + 1];
        // Elastic energy from each segment's reported tension is not exact; use geometry: spans + wrap arcs.
        let n = seg_count(w, 0);
        let mut len = 0.0;
        for i in 0..n {
            let (pa, pb) = { let o = HEADER + (n + 1) * LINK + i * SEGMENT; let d = w.path_data(0); ([d[o+4],d[o+5],d[o+6]], [d[o+7],d[o+8],d[o+9]]) };
            len += ((pa[0]-pb[0]).powi(2) + (pa[1]-pb[1]).powi(2) + (pa[2]-pb[2]).powi(2)).sqrt();
        }
        for li in 1..n { len += stored(w, 0, li).max(0.0); } // wrap arc ≈ stored rest on a frictionless peg
        let l0 = material(w, 0);
        let el = if len > l0 { ea * ((len - l0) - l0 * (len / l0).ln()) } else { 0.0 };
        (ke + pe + el, n)
    };
    let (e0, _) = energy(&mut w);
    let mat0 = material(&mut w, 0);
    let (mut gain, mut at, mut jump, mut jump_at, mut mat_drift) = (0.0f64, 0.0, 0.0f64, 0.0, 0.0f64);
    let mut prev = e0;
    let mut events = Vec::new();
    let mut last_n = 1;
    let mut err = None;
    for k in 0..(secs / dt) as usize {
        if let Err(e) = w.step(dt) { err = Some(format!("step {k}: {e:?}")); break; }
        let (e, n) = energy(&mut w);
        if n != last_n { events.push(format!("t={:.3}:{}->{} dE={:+.3e}", (k+1) as f64*dt, last_n, n, e - prev)); last_n = n; }
        if e - e0 > gain { gain = e - e0; at = (k + 1) as f64 * dt; }
        if e - prev > jump { jump = e - prev; jump_at = (k + 1) as f64 * dt; }
        if std::env::var("TRACE").is_ok() && (k % 25 == 0 || (k > 280 && k < 300)) {
            let q = p3(&w.entities[1]); let n = seg_count(&mut w, 0);
            let rests: Vec<String> = (0..n).map(|i| format!("{:.5}", rest(&mut w, 0, i))).collect();
            let st: Vec<String> = (0..=n).map(|i| format!("{:.5}", stored(&mut w, 0, i))).collect();
            let ts: Vec<String> = (0..n).map(|i| format!("{:.3}", tension(&mut w, 0, i))).collect();
            println!("t={:.3} pos=({:+.4},{:+.4}) v=({:+.3},{:+.3}) E={:+.5} rest={rests:?} stored={st:?} T={ts:?}", (k+1) as f64*dt, q[0], q[1], w.entities[1][ent::VELOCITY], w.entities[1][ent::VELOCITY+1], e);
        }
        mat_drift = mat_drift.max((material(&mut w, 0) - mat0).abs());
        prev = e;
    }
    let p = p3(&w.entities[1]);
    println!("peg=({px},{py}) r={pr} EA={ea:e} dt={dt} layering={layering}: E0={e0:.6} Eend={prev:.6}, max gain over E0 {gain:.3e} J at t={at:.3}, max one-step rise {jump:.3e} J at t={jump_at:.3}, material drift {mat_drift:.3e} m, final pos ({:.4},{:.4}), err {err:?}", p[0], p[1]);
    println!("topology events ({}): {}", events.len(), events.iter().take(12).cloned().collect::<Vec<_>>().join(" "));
    println!("{}", if gain <= 1e-6 * m * G && mat_drift < 1e-9 && err.is_none() { "PASS" } else { "FAIL" });
}
