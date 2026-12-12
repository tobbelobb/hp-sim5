//! Reuses the crate's own analytic-test scenario builders verbatim.
#[path = "../../../../../../../src/wasm/cable_solver/tests/common/mod.rs"]
pub mod common;

use common::*;
/// `common::path` gives every path the same path and segment ids (1000, 2000+i). Equal segment
/// ids mean one *shared* physical segment to the engine, so give each path its own ids.
pub fn unique(mut d: Vec<f64>, k: usize) -> Vec<f64> {
    let n = d[hdr::COUNT] as usize;
    d[hdr::ID] = 1000.0 + k as f64;
    for i in 0..n {
        d[HEADER + (n + 1) * LINK + i * SEGMENT + seg::ID] = 10_000.0 + 100.0 * k as f64 + i as f64;
    }
    d
}
pub fn p3(e: &Entity) -> [f64; 3] { e[ent::POSITION..ent::POSITION + 3].try_into().unwrap() }

// ---- Scenes shared by normal_flip and parity_dump ----
pub const R: f64 = 0.03;
pub const HYBRID: f64 = 3.0;

pub fn flip_entity(e: &mut Entity) {
    for s in [ent::CABLE_PLANE_NORMAL, ent::CABLE_PLANE_NORMAL_LOCAL, ent::SPOOL_AXIS_LOCAL, ent::ENCODER_AXIS] {
        for k in 0..3 { e[s + k] = -e[s + k]; }
    }
    e[ent::COMMANDED_ANGLE] = -e[ent::COMMANDED_ANGLE];
    e[ent::TARGET_TORQUE] = -e[ent::TARGET_TORQUE];
}
pub fn flip_path(d: &mut [f64]) {
    let n = d[hdr::COUNT] as usize;
    for li in 0..=n { let o = HEADER + li * LINK + link::CW; d[o] = 1.0 - d[o]; }
}

pub struct Scene { pub es: Vec<Entity>, pub paths: Vec<Vec<f64>>, pub gravity: bool }

pub fn hairpin_roller(mu: f64) -> Scene {
    let r = 0.02;
    let es = vec![pulley(0, [0.0; 3], r, mu, 0.0), mass(1, [-r, -1.0, 0.0], 3.0), mass(2, [r, -1.0, 0.0], 1.0)];
    let segs = [Seg { a: 1, b: 0, rest: 1.0, pa: [-r, -1.0, 0.0], pb: [-r, 0.0, 0.0] },
                Seg { a: 0, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, PI * r), (ATTACHMENT, true, 0.0)];
    Scene { es, paths: vec![path(&links, &segs, 1e6, 100.0)], gravity: true }
}
pub fn wheel_atwood() -> Scene {
    let r = 0.05;
    let es = vec![wheel(0, [0.0; 3], r, 0.5, 5e-8, None), mass(1, [-r, -1.0, 0.0], 2.0), mass(2, [r, -1.0, 0.0], 1.0)];
    let segs = [Seg { a: 1, b: 0, rest: 1.0, pa: [-r, -1.0, 0.0], pb: [-r, 0.0, 0.0] },
                Seg { a: 0, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, PI * r), (ATTACHMENT, true, 0.0)];
    Scene { es, paths: vec![path(&links, &segs, 1e6, 100.0)], gravity: true }
}
pub fn worn_wheel_atwood() -> Scene {
    let r = 0.05;
    let es = vec![wheel(0, [0.0; 3], r, 0.5, 5e-6, Some(0.02)), mass(1, [-r, -1.0, 0.0], 2.0), mass(2, [r, -1.0, 0.0], 1.0)];
    let segs = [Seg { a: 1, b: 0, rest: 1.0, pa: [-r, -1.0, 0.0], pb: [-r, 0.0, 0.0] },
                Seg { a: 0, b: 2, rest: 1.0, pa: [r, 0.0, 0.0], pb: [r, -1.0, 0.0] }];
    let links = [(ATTACHMENT, true, 0.0), (ROLLING, true, PI * r), (ATTACHMENT, true, 0.0)];
    Scene { es, paths: vec![path(&links, &segs, 1e6, 100.0)], gravity: true }
}
pub fn motor_spool(kind: f64, closed: bool, torque_mode: bool) -> Scene {
    let mut s = wheel(0, [0.0; 3], R, 0.0, 1e-5, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = 0.5;
    s[ent::POLE_PAIRS] = 50.0;
    s[ent::MOTOR_DAMPING] = 0.01;
    s[ent::MAX_SPEED] = 600.0;
    s[ent::CLOSED_LOOP] = f64::from(closed);
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[1e-5, 0.002, 0.003, 1.0, 0.0, 50.0]);
    if torque_mode { s[ent::TORQUE_MODE] = 1.0; s[ent::TARGET_TORQUE] = 0.6 * 9.81 * R * 1.2; }
    let m = mass(1, [R, -1.0, 0.0], 0.6);
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [R, 0.0, 0.0], pb: [R, -1.0, 0.0] }];
    let links = [(kind, false, 2.0), (ATTACHMENT, false, 0.0)];
    Scene { es: vec![s, m], paths: vec![path(&links, &segs, 2e4, 5.0)], gravity: true }
}

