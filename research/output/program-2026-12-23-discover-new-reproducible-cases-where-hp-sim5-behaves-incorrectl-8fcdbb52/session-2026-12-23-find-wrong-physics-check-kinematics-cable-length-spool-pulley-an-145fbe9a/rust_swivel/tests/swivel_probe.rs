//! Probe: one swivel pulley in the Rust engine vs the analytic swivel length (SwivelPulley.h).
//! Kinematic mover carried along paths; check exit tangent, wrap, total length, material.
#[path = "../../../../../../src/wasm/cable_solver/tests/common/mod.rs"]
mod common;
use common::*;

const R: f64 = 0.037;
const FEED: f64 = 0.2;
const ENTRY: [f64; 3] = [0.0, 0.0, 2.0];

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
fn norm(a: [f64; 3]) -> f64 { dot(a, a).sqrt() }
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0]-b[0], a[1]-b[1], a[2]-b[2]] }

/// Analytic swivel (same formulas as SwivelPulley.h). Returns (total, exit, span, centre).
fn ik(axis: [f64; 3], p: [f64; 3]) -> (f64, [f64; 3], f64, [f64; 3]) {
    let v = sub(p, ENTRY);
    let z = dot(v, axis);
    let ev: [f64; 3] = std::array::from_fn(|k| v[k] - z * axis[k]);
    let rho = norm(ev);
    let e: [f64; 3] = std::array::from_fn(|k| ev[k] / rho);
    let c = rho - R;
    let d = (c * c + z * z).sqrt();
    let th = z.atan2(c) + (R / d).min(1.0).acos();
    let span = (d * d - R * R).max(0.0).sqrt();
    let exit: [f64; 3] = std::array::from_fn(|k| ENTRY[k] + R * (e[k] * (1.0 + th.cos()) + axis[k] * th.sin()));
    let centre: [f64; 3] = std::array::from_fn(|k| ENTRY[k] + R * e[k]);
    (span + R * (PI - th), exit, span, centre)
}

fn build(axis: [f64; 3], p: [f64; 3]) -> PhysicsWorld {
    let mut mover = base(0, p);
    mover[ent::COMPONENTS] = (comp::VEL | comp::MASS | comp::CABLE_LINK) as f64;
    mover[ent::MASS] = 1e12;
    let feed: [f64; 3] = std::array::from_fn(|k| ENTRY[k] - FEED * axis[k]);
    let (l_tot, t_pt, l_tan, c) = ik(axis, p);
    let mut sw = fixed(2, c, 0.0);
    sw[ent::COMPONENTS] = (comp::CABLE_LINK | comp::RADIUS | comp::SWIVEL) as f64;
    sw[ent::RADIUS] = R;
    sw[ent::SWIVEL_ENTRY..ent::SWIVEL_ENTRY + 3].copy_from_slice(&ENTRY);
    sw[ent::SWIVEL_AXIS..ent::SWIVEL_AXIS + 3].copy_from_slice(&axis);
    let out: [f64; 3] = std::array::from_fn(|k| (c[k] - ENTRY[k]) / R);
    let u = axis;
    sw[ent::CABLE_PLANE_NORMAL..ent::CABLE_PLANE_NORMAL + 3].copy_from_slice(&[out[1]*u[2]-out[2]*u[1], out[2]*u[0]-out[0]*u[2], out[0]*u[1]-out[1]*u[0]]);
    let entities = vec![mover, fixed(1, feed, 0.0), sw];
    let segs = [
        Seg { a: 1, b: 2, rest: FEED, pa: feed, pb: ENTRY },
        Seg { a: 2, b: 0, rest: l_tan, pa: t_pt, pb: p },
    ];
    let wrap = l_tot - l_tan;
    let links = [(ATTACHMENT, false, 0.0), (ROLLING, true, wrap), (ATTACHMENT, false, 0.0)];
    let p = path(&links, &segs, 1e5, 0.0);
    let mut w = world(entities, vec![p]);
    w.options[opt::GRAVITY + 1] = 0.0;
    w
}

struct Errs { tangent: f64, wrap: f64, length: f64, material: f64, worst_at: [f64; 3] }

fn run(axis: [f64; 3], waypoints: &[[f64; 3]], n: usize) -> Errs {
    let mut w = build(axis, waypoints[0]);
    w.step(0.002).unwrap();
    let m0 = material(&mut w, 0);
    let mut e = Errs { tangent: 0.0, wrap: 0.0, length: 0.0, material: 0.0, worst_at: waypoints[0] };
    for leg in waypoints.windows(2) {
        for s in 1..=n {
            let t = s as f64 / n as f64;
            let pos: [f64; 3] = std::array::from_fn(|k| leg[0][k] + t * (leg[1][k] - leg[0][k]));
            w.entities[0][ent::POSITION..ent::POSITION + 3].copy_from_slice(&pos);
            w.entities[0][ent::VELOCITY..ent::VELOCITY + 3].fill(0.0);
            w.step(0.002).unwrap();
            let (l_tot, t_pt, l_tan, _) = ik(axis, pos);
            let t_sim = [seg_field(&mut w, 0, 1, 4), seg_field(&mut w, 0, 1, 5), seg_field(&mut w, 0, 1, 6)];
            let b_sim = [seg_field(&mut w, 0, 1, 7), seg_field(&mut w, 0, 1, 8), seg_field(&mut w, 0, 1, 9)];
            let span = norm(sub(b_sim, t_sim));
            let st = stored(&mut w, 0, 1);
            let tan_err = norm(sub(t_sim, t_pt));
            if tan_err > e.tangent { e.tangent = tan_err; e.worst_at = pos; }
            e.wrap = e.wrap.max((st - (l_tot - l_tan)).abs());
            e.length = e.length.max((st + span - l_tot).abs());
            e.material = e.material.max((material(&mut w, 0) - m0).abs());
        }
    }
    e
}

fn report(name: &str, e: &Errs) -> bool {
    eprintln!("{name}: tangent {:.3e} m, wrap {:.3e} m, length {:.3e} m, material {:.3e} m (worst tangent at {:?})",
        e.tangent, e.wrap, e.length, e.material, e.worst_at);
    println!("RESULT {name} tangent_m={:.6e} wrap_m={:.6e} length_m={:.6e} material_m={:.6e}", e.tangent, e.wrap, e.length, e.material);
    e.tangent < 1e-6 && e.wrap < 1e-6 && e.length < 1e-6 && e.material < 1e-6
}

#[test]
fn swivel_probe_paths() {
    let mut ok = true;
    // Axis along -x (COPacabana anchor A style). Mover below and away, moving over a wide region.
    let ax = [-1.0, 0.0, 0.0];
    ok &= report("wide_xy_moves", &run(ax, &[[1.0, 0.0, 0.0], [2.5, 1.5, 0.5], [0.5, -1.5, 1.5], [3.0, -0.5, -0.5], [1.0, 0.0, 0.0]], 400));
    // Circle the axis at fixed axial distance: the fork turns a full 360 deg; length stays constant.
    let circle: Vec<[f64; 3]> = (0..=72).map(|k| { let a = k as f64 * PI / 36.0; [1.0, 1.5 * a.cos(), 2.0 + 1.5 * a.sin()] }).collect();
    ok &= report("circle_axis_full_turn", &run(ax, &circle, 20));
    // Approach the axis plane: mover passes close to (but not onto) the swivel axis, far ahead.
    ok &= report("near_axis_pass", &run(ax, &[[-1.0, 0.5, 2.0], [-1.0, -0.5, 2.0001], [-1.0, 0.3, 2.3]], 400));
    // Mover behind the entry (beyond the feed side): wrap > pi.
    ok &= report("behind_entry", &run(ax, &[[1.0, 0.0, 0.5], [0.2, 0.0, 1.0], [0.4, 0.8, 1.2]], 400));
    assert!(ok, "swivel engine diverged from the analytic swivel model");
}
