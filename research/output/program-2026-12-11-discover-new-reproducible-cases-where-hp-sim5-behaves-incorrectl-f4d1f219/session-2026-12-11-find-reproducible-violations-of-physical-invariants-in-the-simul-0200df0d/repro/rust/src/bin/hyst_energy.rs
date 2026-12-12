//! Undamped vertical oscillator on a rope with elongation hysteresis. Mechanical energy
//! (kinetic + gravity + elastic at the current rest length) must not increase.
//! args: h tau_rec ea dt seconds drop
use failhunt_probes::common::*;
fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let g = |i: usize, d: f64| a.get(i).map(|s| s.parse().unwrap()).unwrap_or(d);
    let (h, tau, ea, dt, secs, drop) = (g(0, 0.35), g(1, 0.1), g(2, 200.0), g(3, 0.002), g(4, 20.0), g(5, 0.0));
    let m = 1.0;
    let es = vec![fixed(0, [0.0; 3], 0.0), mass(1, [0.0, -1.0 + drop, 0.0], m)];
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [0.0; 3], pb: [0.0, -1.0 + drop, 0.0] }];
    let mut w = world(es, vec![path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)], &segs, ea, 0.0)]);
    w.options[opt::HYSTERESIS_FRACTION] = h;
    w.options[opt::HYSTERESIS_RECOVERY_TIME] = tau;
    let energy = |w: &mut PhysicsWorld| {
        let e = w.entities[1];
        let l = -e[ent::POSITION + 1];
        let l0 = rest(w, 0, 0);
        let el = if l > l0 { ea * ((l - l0) - l0 * (l / l0).ln()) } else { 0.0 };
        0.5 * m * (e[ent::VELOCITY].powi(2) + e[ent::VELOCITY + 1].powi(2)) + m * G * e[ent::POSITION + 1] + el
    };
    let e0 = energy(&mut w);
    let (mut gain, mut rise, mut at) = (0.0f64, 0.0f64, 0.0);
    let mut prev = e0;
    for k in 0..(secs / dt) as usize {
        w.step(dt).unwrap();
        let e = energy(&mut w);
        gain = gain.max(e - e0);
        if e - prev > rise { rise = e - prev; at = (k + 1) as f64 * dt; }
        prev = e;
    }
    println!("h={h} tau_rec={tau} EA={ea} dt={dt}: E0={e0:.6} Eend={prev:.6} max gain {gain:.3e} J, max one-step rise {rise:.3e} J at t={at:.3}, final rest {:.6}", rest(&mut w, 0, 0));
}
