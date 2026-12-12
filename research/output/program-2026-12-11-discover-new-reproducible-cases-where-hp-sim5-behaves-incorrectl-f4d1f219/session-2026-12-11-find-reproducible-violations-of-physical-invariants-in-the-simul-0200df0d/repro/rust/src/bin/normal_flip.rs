//! Describing a wheel/roller/spool with axis -z and opposite winding flags (and negated
//! motor commands) is the same physical scene as axis +z. Results must agree.
use failhunt_probes::{common::*, p3, Scene, flip_entity, flip_path, hairpin_roller, wheel_atwood, worn_wheel_atwood, motor_spool, HYBRID};
fn run(sc: &Scene, flip: bool, steps: usize, dt: f64, cmd_rate: f64) -> (Vec<[f64; 3]>, Vec<f64>, Vec<f64>, Option<String>) {
    let mut es = sc.es.clone();
    let mut paths = sc.paths.clone();
    if flip { es.iter_mut().for_each(flip_entity); paths.iter_mut().for_each(|p| flip_path(p)); }
    let mut w = world(es, paths);
    if !sc.gravity { w.options[opt::GRAVITY + 1] = 0.0; }
    let s = if flip { -1.0 } else { 1.0 };
    let mut err = None;
    for k in 0..steps {
        if has_motor(&w) && w.entities[0][ent::TORQUE_MODE] == 0.0 { w.entities[0][ent::COMMANDED_ANGLE] += s * cmd_rate * dt; }
        if let Err(e) = w.step(dt) { err = Some(format!("step {k}: {e:?}")); break; }
    }
    let pos = w.entities.iter().map(p3).collect();
    let n = seg_count(&mut w, 0);
    let t = (0..n).map(|i| tension(&mut w, 0, i)).collect();
    let enc = w.entities.iter().map(|e| e[ent::ENCODER_ANGLE] * s).collect();
    (pos, t, enc, err)
}
fn has_motor(w: &PhysicsWorld) -> bool { (w.entities[0][ent::COMPONENTS] as u32) & comp::MOTOR != 0 }

fn main() {
    let cases: Vec<(&str, Scene, f64)> = vec![
        ("fixed roller hairpin mu=0.3 (slipping)", hairpin_roller(0.3), 0.0),
        ("fixed roller hairpin mu=0.5 (holding)", hairpin_roller(0.5), 0.0),
        ("free wheel Atwood", wheel_atwood(), 0.0),
        ("worn-bearing wheel Atwood", worn_wheel_atwood(), 0.0),
        ("open-loop spool, rolling end, winding", motor_spool(ROLLING, false, false), -3.0),
        ("open-loop spool, hybrid end, winding", motor_spool(HYBRID, false, false), -3.0),
        ("closed-loop spool, hybrid end, paying out", motor_spool(HYBRID, true, false), 3.0),
        ("torque-mode spool, hybrid end", motor_spool(HYBRID, false, true), 0.0),
    ];
    let mut fails = 0;
    for (name, sc, rate) in &cases {
        let a = run(sc, false, 500, 0.002, *rate);
        let b = run(sc, true, 500, 0.002, *rate);
        let dpos = a.0.iter().zip(&b.0).map(|(p, q)| (0..3).map(|k| (p[k] - q[k]).abs()).fold(0.0, f64::max)).fold(0.0, f64::max);
        let dt_ = a.1.iter().zip(&b.1).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
        let denc = a.2.iter().zip(&b.2).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
        let ok = dpos < 1e-9 && dt_ < 1e-6 && denc < 1e-9 && a.3 == b.3;
        if !ok { fails += 1; }
        println!("{} {name}: max|dpos| {dpos:.3e} m, max|dT| {dt_:.3e} N, max|d enc| {denc:.3e} rad; T(+z) {:?} T(-z) {:?}; mass y {:.6} vs {:.6}; err {:?}/{:?}",
            if ok { "PASS" } else { "FAIL" }, a.1, b.1, a.0.last().unwrap()[1], b.0.last().unwrap()[1], a.3, b.3);
    }
    println!("{}", if fails == 0 { "PASS all" } else { "FAIL" });
}
