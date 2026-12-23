//! Conical pendulum hanging from a frictionless swivel pulley with a vertical axis.
//! Exact invariant: angular momentum of the mover about the swivel axis line (no torque: the line
//! force lies in the plane of the axis and the mover; gravity is parallel to the axis).
//! Control: the same pendulum hung from a fixed point (pinhole) at the entry.
#[path = "../../../../../../src/wasm/cable_solver/tests/common/mod.rs"]
mod common;
use common::*;

const R: f64 = 0.037;
const FEED: f64 = 0.2;
const ENTRY: [f64; 3] = [0.0, 0.0, 2.0];
const AXIS: [f64; 3] = [0.0, 0.0, -1.0];

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 { a[0]*b[0]+a[1]*b[1]+a[2]*b[2] }
fn norm(a: [f64; 3]) -> f64 { dot(a, a).sqrt() }
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0]-b[0], a[1]-b[1], a[2]-b[2]] }

fn ik(p: [f64; 3]) -> (f64, [f64; 3], f64, [f64; 3]) {
    let v = sub(p, ENTRY);
    let z = dot(v, AXIS);
    let ev: [f64; 3] = std::array::from_fn(|k| v[k] - z * AXIS[k]);
    let rho = norm(ev);
    let e: [f64; 3] = std::array::from_fn(|k| ev[k] / rho);
    let c = rho - R;
    let d = (c * c + z * z).sqrt();
    let th = z.atan2(c) + (R / d).min(1.0).acos();
    let span = (d * d - R * R).max(0.0).sqrt();
    let exit: [f64; 3] = std::array::from_fn(|k| ENTRY[k] + R * (e[k] * (1.0 + th.cos()) + AXIS[k] * th.sin()));
    let centre: [f64; 3] = std::array::from_fn(|k| ENTRY[k] + R * e[k]);
    (span + R * (PI - th), exit, span, centre)
}

fn build(p: [f64; 3], v: [f64; 3], swivel: bool, m: f64, ea: f64, stretch: f64) -> PhysicsWorld {
    let mut mover = mass(0, p, m);
    mover[ent::VELOCITY..ent::VELOCITY + 3].copy_from_slice(&v);
    let feed: [f64; 3] = std::array::from_fn(|k| ENTRY[k] - FEED * AXIS[k]);
    let mut w = if swivel {
        let (l_tot, t_pt, l_tan, c) = ik(p);
        let mut sw = fixed(2, c, 0.0);
        sw[ent::COMPONENTS] = (comp::CABLE_LINK | comp::RADIUS | comp::SWIVEL) as f64;
        sw[ent::RADIUS] = R;
        sw[ent::SWIVEL_ENTRY..ent::SWIVEL_ENTRY + 3].copy_from_slice(&ENTRY);
        sw[ent::SWIVEL_AXIS..ent::SWIVEL_AXIS + 3].copy_from_slice(&AXIS);
        let out: [f64; 3] = std::array::from_fn(|k| (c[k] - ENTRY[k]) / R);
        let u = AXIS;
        sw[ent::CABLE_PLANE_NORMAL..ent::CABLE_PLANE_NORMAL + 3].copy_from_slice(&[out[1]*u[2]-out[2]*u[1], out[2]*u[0]-out[0]*u[2], out[0]*u[1]-out[1]*u[0]]);
        let segs = [
            Seg { a: 1, b: 2, rest: FEED / (1.0 + stretch), pa: feed, pb: ENTRY },
            Seg { a: 2, b: 0, rest: l_tan / (1.0 + stretch), pa: t_pt, pb: p },
        ];
        let wrap = l_tot - l_tan;
        let links = [(ATTACHMENT, false, 0.0), (ROLLING, true, wrap), (ATTACHMENT, false, 0.0)];
        world(vec![mover, fixed(1, feed, 0.0), sw], vec![path(&links, &segs, ea, 0.0)])
    } else {
        let l = norm(sub(p, ENTRY));
        let segs = [Seg { a: 1, b: 0, rest: l / (1.0 + stretch), pa: ENTRY, pb: p }];
        let links = [(ATTACHMENT, false, 0.0), (ATTACHMENT, false, 0.0)];
        world(vec![mover, fixed(1, ENTRY, 0.0)], vec![path(&links, &segs, ea, 0.0)])
    };
    w.options[opt::GRAVITY + 1] = 0.0;
    w.options[opt::GRAVITY + 2] = -G;
    w
}

/// Returns (relative drift of Lz, max |Lz - Lz0|/|Lz0|, final radius from axis, final z).
fn run(swivel: bool, dt: f64, secs: f64) -> (f64, f64, f64) {
    let m = 1.0;
    let p = [0.5, 0.0, 1.0];
    // Conical pendulum speed for a pinhole at ENTRY: v^2 = g r tan(phi), tan(phi) = r / h.
    let (r, h) = (0.5, 1.0);
    let vt = (G * r * r / h).sqrt();
    let ea = 2.0e5;
    let l = (r * r + h * h).sqrt();
    let tension = m * G * l / h;
    let mut w = build(p, [0.0, vt, 0.0], swivel, m, ea, tension / ea);
    let lz = |w: &PhysicsWorld| {
        let e = &w.entities[0];
        let (x, y) = (e[ent::POSITION] - ENTRY[0], e[ent::POSITION + 1] - ENTRY[1]);
        m * (x * e[ent::VELOCITY + 1] - y * e[ent::VELOCITY])
    };
    let lz0 = lz(&w);
    let mut worst = 0.0_f64;
    let n = (secs / dt) as usize;
    for _ in 0..n {
        w.step(dt).unwrap();
        worst = worst.max(((lz(&w) - lz0) / lz0).abs());
    }
    let e = &w.entities[0];
    let rad = (e[ent::POSITION].powi(2) + e[ent::POSITION + 1].powi(2)).sqrt();
    ((lz(&w) - lz0) / lz0, worst, rad)
}

#[test]
fn swivel_conical_pendulum_conserves_axial_angular_momentum() {
    let mut ok = true;
    for &dt in &[0.002, 0.0005] {
        for &swivel in &[false, true] {
            let (drift, worst, rad) = run(swivel, dt, 4.0);
            let name = if swivel { "swivel" } else { "pinhole" };
            println!("RESULT {name} dt={dt} Lz_final_rel_change={drift:+.4e} Lz_worst_rel={worst:.4e} final_radius_m={rad:.4}");
            if swivel { ok &= worst < 1e-3; } // fails for pinhole too: documented XPBD dissipation
        }
    }
    assert!(ok, "swivel pendulum loses angular momentum about the swivel axis");
}
