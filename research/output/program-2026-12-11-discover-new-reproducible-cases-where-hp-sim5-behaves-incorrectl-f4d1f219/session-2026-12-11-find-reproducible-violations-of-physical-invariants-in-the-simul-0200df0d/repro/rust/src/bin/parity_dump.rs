//! Writes identical initial records for several scenes plus the native trajectory (positions,
//! encoder angles, tensions every `every` steps) as JSON for `../parity_wasm.mjs`.
use failhunt_probes::{common::*, unique, p3, Scene, hairpin_roller, wheel_atwood, worn_wheel_atwood, motor_spool, HYBRID};
fn num(x: f64) -> String { if x.is_finite() { format!("{x:e}") } else { format!("\"{x}\"") } }
fn arr(v: &[f64]) -> String { format!("[{}]", v.iter().map(|&x| num(x)).collect::<Vec<_>>().join(",")) }
fn parallel(n: usize, m: f64) -> Scene {
    let mut es = Vec::new();
    for k in 0..n { let th = 2.0 * PI * k as f64 / n as f64; es.push(fixed(k, [th.cos(), 0.0, th.sin()], 0.0)); }
    es.push(mass(n, [0.0, -1.0, 0.0], m));
    let l0 = 2f64.sqrt();
    let paths = (0..n).map(|k| unique(path(&[(ATTACHMENT, true, 0.0), (ATTACHMENT, true, 0.0)],
        &[Seg { a: k, b: n, rest: l0, pa: p3(&es[k]), pb: p3(&es[n]) }], 2e4, 5.0), k)).collect();
    Scene { es, paths, gravity: true }
}
fn wrap_pendulum() -> Scene {
    let r = 0.1; let anchor = [-1.0, r, 0.0];
    let mut es = vec![fixed(0, anchor, 0.0), pulley(1, [0.0; 3], r, 0.0, 0.0), mass(2, [r, -1.0, 0.0], 1.0)];
    es[2][ent::VELOCITY] = 3.0;
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: anchor, pb: [0.0, r, 0.0] }, Seg { a: 1, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, 0.5 * PI * r), (ATTACHMENT, true, 0.0)];
    Scene { es, paths: vec![path(&links, &segs, 1e6, 0.0)], gravity: true }
}
fn main() {
    let steps = 1000; let every = 50; let dt = 0.002;
    let cases: Vec<(&str, Scene, f64)> = vec![
        ("hairpin_roller_slip", hairpin_roller(0.3), 0.0),
        ("wheel_atwood", wheel_atwood(), 0.0),
        ("worn_wheel_atwood", worn_wheel_atwood(), 0.0),
        ("openloop_rolling_wind", motor_spool(ROLLING, false, false), -3.0),
        ("openloop_hybrid_wind", motor_spool(HYBRID, false, false), -3.0),
        ("closedloop_hybrid_payout", motor_spool(HYBRID, true, false), 3.0),
        ("torque_mode_hybrid", motor_spool(HYBRID, false, true), 0.0),
        ("wrap_pendulum", wrap_pendulum(), 0.0),
        ("parallel8", parallel(8, 1.0), 0.0),
        ("parallel65", parallel(65, 1.0), 0.0),
    ];
    let mut out = Vec::new();
    for (name, sc, rate) in cases {
        let flat: Vec<f64> = sc.es.iter().flatten().copied().collect();
        let paths: Vec<String> = sc.paths.iter().map(|p| arr(p)).collect();
        let mut w = world(sc.es.clone(), sc.paths.clone());
        if !sc.gravity { w.options[opt::GRAVITY + 1] = 0.0; }
        let options = w.options.to_vec();
        let motor = (w.entities[0][ent::COMPONENTS] as u32) & comp::MOTOR != 0 && w.entities[0][ent::TORQUE_MODE] == 0.0;
        let mut traj = Vec::new();
        let mut err = String::from("null");
        for k in 0..steps {
            if motor { w.entities[0][ent::COMMANDED_ANGLE] += rate * dt; }
            if let Err(e) = w.step(dt) { err = format!("\"step {k}: {e:?}\""); break; }
            if (k + 1) % every == 0 {
                let mut v = Vec::new();
                for e in &w.entities { v.extend_from_slice(&e[0..3]); v.push(e[ent::ENCODER_ANGLE]); }
                for p in 0..w.path_count() { let n = seg_count(&mut w, p); for i in 0..n { v.push(tension(&mut w, p, i)); } }
                traj.push(arr(&v));
            }
        }
        out.push(format!("{{\"name\":\"{name}\",\"dt\":{dt},\"steps\":{steps},\"every\":{every},\"rate\":{rate},\"motor\":{motor},\"entities\":{},\"paths\":[{}],\"options\":{},\"native\":[{}],\"native_error\":{err}}}",
            arr(&flat), paths.join(","), arr(&options), traj.join(",")));
    }
    println!("[{}]", out.join(",\n"));
}
