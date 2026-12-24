//! Scenario builders shared by the analytic cable tests.
#![allow(dead_code, unused_imports)]
pub use hp_sim5_cable_solver::{
    engine::{PhysicsWorld, HEADER, LINK, SEGMENT},
    layout::{component as comp, entity as ent, link, link_kind, options as opt, path as hdr, segment as seg},
    Entity,
};
pub use std::f64::consts::PI;

pub const G: f64 = 9.81;
pub const ATTACHMENT: f64 = link_kind::ATTACHMENT as f64;
pub const ROLLING: f64 = link_kind::ROLLING as f64;
pub const PINHOLE: f64 = link_kind::PINHOLE as f64;

pub fn base(id: usize, p: [f64; 3]) -> Entity {
    let mut e = [0.0; ent::LEN];
    e[ent::POSITION..ent::POSITION + 3].copy_from_slice(&p);
    e[ent::PREV_POSITION..ent::PREV_POSITION + 3].copy_from_slice(&p);
    // Identity quaternions (w = 1).
    for quat in [
        ent::ORIENTATION,
        ent::PREV_ORIENTATION,
        ent::LOCAL_ORIENTATION,
        ent::SPIN_REFERENCE,
        ent::SPOOL_REFERENCE_ORIENTATION,
        ent::BODY_SYNCED_ORIENTATION,
        ent::PREV_ATTACHMENT_ORIENTATION,
        ent::PREV_ATTACHMENT_LOCAL_ORIENTATION,
    ] {
        e[quat + 3] = 1.0;
    }
    e[ent::PARENT] = -1.0;
    e[ent::HAS_POSITION] = 1.0;
    e[ent::HAS_PREV_POSITION] = 1.0;
    e[ent::RADIUS] = f64::NAN;
    e[ent::PHYSICAL_MASS] = f64::NAN;
    e[ent::WINDAGE..=ent::COGGING_PERIODS].fill(f64::NAN);
    e[ent::MISSED_STEP_ENCODER_OFFSET] = f64::NAN;
    e[ent::WINDING_CURRENT..ent::WINDING_CURRENT + 2].fill(f64::NAN);
    e[ent::ECS_ID] = id as f64;
    e[ent::CABLE_PLANE_NORMAL..ent::CABLE_PLANE_NORMAL + 3].copy_from_slice(&[0.0, 0.0, 1.0]);
    e[ent::PREV_ATTACHMENT_POSITION..ent::PREV_ATTACHMENT_POSITION + 3].copy_from_slice(&p);
    e[ent::PREV_ATTACHMENT_ORIENTATION..ent::PREV_ATTACHMENT_ORIENTATION + 4].copy_from_slice(&[0.0, 0.0, 0.0, 1.0]);
    e[ent::PREV_ATTACHMENT_LOCAL_ORIENTATION..ent::PREV_ATTACHMENT_LOCAL_ORIENTATION + 4].copy_from_slice(&[0.0, 0.0, 0.0, 1.0]);
    e
}
/// A fixed point the cable is tied to or threaded through.
pub fn fixed(id: usize, p: [f64; 3], mu: f64) -> Entity {
    let mut e = base(id, p);
    e[ent::COMPONENTS] = f64::from(comp::CABLE_LINK);
    e[ent::FRICTION] = mu;
    e
}
/// A point mass under gravity.
pub fn mass(id: usize, p: [f64; 3], m: f64) -> Entity {
    let mut e = base(id, p);
    e[ent::COMPONENTS] = (comp::VEL | comp::GRAVITY | comp::MASS | comp::CABLE_LINK) as f64;
    e[ent::MASS] = m;
    e
}
/// A pulley in the xy plane. `inertia` 0 makes it a fixed (non-spinning) roller.
pub fn pulley(id: usize, p: [f64; 3], r: f64, mu: f64, inertia: f64) -> Entity {
    let mut e = base(id, p);
    e[ent::COMPONENTS] = (comp::CABLE_LINK | comp::RADIUS) as f64;
    e[ent::RADIUS] = r;
    e[ent::FRICTION] = mu;
    if inertia > 0.0 {
        e[ent::HAS_ORIENTATION] = 1.0;
        e[ent::HAS_PREV_ORIENTATION] = 1.0;
        e[ent::COMPONENTS] = (comp::OMEGA | comp::INERTIA | comp::CABLE_LINK | comp::LOCAL_AXIS | comp::RADIUS) as f64;
        e[ent::CABLE_PLANE_NORMAL_LOCAL..ent::CABLE_PLANE_NORMAL_LOCAL + 3].copy_from_slice(&[0.0, 0.0, 1.0]);
        for k in 0..3 {
            e[ent::INERTIA + 4 * k] = inertia;
            e[ent::INV_INERTIA + 4 * k] = 1.0 / inertia;
        }
        e[ent::SPINS] = 1.0;
    }
    e
}

/// A free-spinning wheel in the xy plane with an encoder. A `bearing` friction
/// torque makes its bearing worn.
pub fn wheel(id: usize, p: [f64; 3], r: f64, mu: f64, inertia: f64, bearing: Option<f64>) -> Entity {
    let mut e = pulley(id, p, r, mu, inertia);
    e[ent::COMPONENTS] += f64::from(comp::SPOOL);
    e[ent::SPOOL_AXIS_LOCAL..ent::SPOOL_AXIS_LOCAL + 3].copy_from_slice(&[0.0, 0.0, 1.0]);
    e[ent::SPOOL_REFERENCE_ORIENTATION..ent::SPOOL_REFERENCE_ORIENTATION + 4].copy_from_slice(&[0.0, 0.0, 0.0, 1.0]);
    e[ent::HAS_ENCODER] = 1.0;
    if let Some(torque) = bearing {
        e[ent::COMPONENTS] += f64::from(comp::BEARING);
        e[ent::BEARING_TORQUE] = torque;
    }
    e
}

pub struct Seg {
    pub a: usize,
    pub b: usize,
    pub rest: f64,
    pub pa: [f64; 3],
    pub pb: [f64; 3],
}
/// `links` are (kind, cw, stored) for each of the `segs.len() + 1` links.
pub fn path(links: &[(f64, bool, f64)], segs: &[Seg], stiffness: f64, damping: f64) -> Vec<f64> {
    let n = segs.len();
    assert_eq!(links.len(), n + 1);
    let mut d = vec![0.0; HEADER + (n + 1) * LINK + n * SEGMENT];
    let total: f64 = segs.iter().map(|s| s.rest).sum::<f64>() + links.iter().map(|l| l.2).sum::<f64>();
    d[hdr::COUNT] = n as f64;
    d[hdr::ID] = 1000.0;
    d[hdr::STIFFNESS_PER_LENGTH] = stiffness;
    d[hdr::COMPLIANCE_PER_LENGTH] = 1.0 / stiffness;
    d[hdr::DAMPING_PER_LENGTH] = damping;
    d[hdr::TOTAL_REST_LENGTH] = total;
    for (i, &(kind, cw, stored)) in links.iter().enumerate() {
        let o = HEADER + i * LINK;
        d[o + link::KIND] = kind;
        d[o + link::CW] = f64::from(cw);
        d[o + link::STORED] = stored;
        d[o + link::KNOT_ANGLE] = f64::NAN;
    }
    for (i, s) in segs.iter().enumerate() {
        let o = HEADER + (n + 1) * LINK + i * SEGMENT;
        d[o + seg::ID] = 2000.0 + i as f64;
        d[o + seg::ENTITY_A] = s.a as f64;
        d[o + seg::ENTITY_B] = s.b as f64;
        d[o + seg::REST] = s.rest;
        d[o + seg::POINT_A..o + seg::POINT_A + 3].copy_from_slice(&s.pa);
        d[o + seg::POINT_B..o + seg::POINT_B + 3].copy_from_slice(&s.pb);
    }
    d
}
pub fn world(entities: Vec<Entity>, paths: Vec<Vec<f64>>) -> PhysicsWorld {
    let mut w = PhysicsWorld::new(entities, paths);
    w.options[opt::GRAVITY + 1] = -G;
    w.options[opt::UPDATE_ATTACHMENTS] = 1.0; // attachment updates
    w.options[opt::CLAMP_REST_LENGTH] = 1.0; // rest-length clamping
    w.options[9] = -1.0; // reserved
    w.options[opt::HYSTERESIS_RECOVERY_TIME] = 1.0;
    w.options[opt::OPEN_LOOP_TORQUE_SCALE] = 1.0;
    w
}
pub fn seg_count(w: &mut PhysicsWorld, p: usize) -> usize {
    w.path_data(p)[hdr::COUNT] as usize
}
pub fn seg_field(w: &mut PhysicsWorld, p: usize, i: usize, slot: usize) -> f64 {
    let n = seg_count(w, p);
    w.path_data(p)[HEADER + (n + 1) * LINK + i * SEGMENT + slot]
}
pub fn tension(w: &mut PhysicsWorld, p: usize, i: usize) -> f64 {
    seg_field(w, p, i, seg::TENSION)
}
pub fn rest(w: &mut PhysicsWorld, p: usize, i: usize) -> f64 {
    seg_field(w, p, i, seg::REST)
}
pub fn stored(w: &mut PhysicsWorld, p: usize, li: usize) -> f64 {
    w.path_data(p)[HEADER + li * LINK + link::STORED]
}
pub fn material(w: &mut PhysicsWorld, p: usize) -> f64 {
    let n = seg_count(w, p);
    (0..n).map(|i| rest(w, p, i)).sum::<f64>() + (0..=n).map(|li| stored(w, p, li)).sum::<f64>()
}
pub fn y(w: &PhysicsWorld, id: usize) -> f64 {
    w.entities[id][ent::POSITION + 1]
}
pub fn vy(w: &PhysicsWorld, id: usize) -> f64 {
    w.entities[id][ent::VELOCITY + 1]
}

