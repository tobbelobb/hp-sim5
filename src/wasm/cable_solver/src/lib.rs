//! f64 XPBD cable rows, spool spins and mounted-rotor coupling used by
//! `engine::PhysicsWorld`. No ECS calls inside the loop.
use std::f64::consts::PI;

const EPS: f64 = 1e-9;
const INERTIA_EPS: f64 = 1e-12;
pub const E: usize = ent::LEN;
const J: usize = joint::LEN;
type V = [f64; 3];
type Q = [f64; 4];
pub type Entity = [f64; E];
type Joint = [f64; J];

// Use Rust's math on both targets: no calls across the JS/WASM boundary.
fn sin(x: f64) -> f64 {
    x.sin()
}
fn cos(x: f64) -> f64 {
    x.cos()
}
fn acos(x: f64) -> f64 {
    x.acos()
}
fn atan2(y: f64, x: f64) -> f64 {
    y.atan2(x)
}
mod abi;
pub mod layout;
pub mod solver;
pub mod engine;
use layout::{attachment as attach, entity as ent, joint, link, link_kind, options as opt, path, segment as seg};
pub use solver::{active_set_step, ActiveSetWork, LinearError};
fn length(v: V) -> f64 {
    let squared = dot(v, v);
    if squared.is_normal() || v == [0.0; 3] {
        squared.sqrt()
    } else {
        v[0].hypot(v[1]).hypot(v[2])
    }
}
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(v: V) -> V {
    let l = length(v);
    if l > 0.0 {
        scale(v, 1.0 / l)
    } else {
        v
    }
}
fn v(a: &[f64], i: usize) -> V {
    [a[i], a[i + 1], a[i + 2]]
}
fn q(a: &[f64], i: usize) -> Q {
    [a[i], a[i + 1], a[i + 2], a[i + 3]]
}
fn put_v(a: &mut [f64], i: usize, b: V) {
    a[i..i + 3].copy_from_slice(&b);
}
fn put_q(a: &mut [f64], i: usize, b: Q) {
    a[i..i + 4].copy_from_slice(&b);
}
fn qnorm(a: Q) -> Q {
    let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2] + a[3] * a[3]).sqrt();
    if l == 1.0 {
        return a;
    }
    if l == 0.0 {
        [0.0, 0.0, 0.0, 1.0]
    } else {
        let s = 1.0 / l;
        [a[0] * s, a[1] * s, a[2] * s, a[3] * s]
    }
}
fn conj(a: Q) -> Q {
    [-a[0], -a[1], -a[2], a[3]]
}
fn mul(a: Q, b: Q) -> Q {
    let [x, y, z, w] = a;
    let [u, v, t, s] = b;
    [
        x * s + w * u + y * t - z * v,
        y * s + w * v + z * u - x * t,
        z * s + w * t + x * v - y * u,
        w * s - x * u - y * v - z * t,
    ]
}
fn rotate(a: Q, b: V) -> V {
    if a == [0.0, 0.0, 0.0, 1.0] {
        return b;
    }
    let [qx, qy, qz, qw] = a;
    let [x, y, z] = b;
    let ix = qw * x + qy * z - qz * y;
    let iy = qw * y + qz * x - qx * z;
    let iz = qw * z + qx * y - qy * x;
    let iw = -qx * x - qy * y - qz * z;
    [
        ix * qw + iw * (-qx) + iy * (-qz) - iz * (-qy),
        iy * qw + iw * (-qy) + iz * (-qx) - ix * (-qz),
        iz * qw + iw * (-qz) + ix * (-qy) - iy * (-qx),
    ]
}
fn axis_angle(axis: V, angle: f64) -> Q {
    let half = angle / 2.0;
    let s = sin(half);
    [axis[0] * s, axis[1] * s, axis[2] * s, cos(half)]
}
fn matrix_vec(a: &[f64], i: usize, b: V) -> V {
    [
        a[i] * b[0] + a[i + 1] * b[1] + a[i + 2] * b[2],
        a[i + 3] * b[0] + a[i + 4] * b[1] + a[i + 5] * b[2],
        a[i + 6] * b[0] + a[i + 7] * b[1] + a[i + 8] * b[2],
    ]
}
fn world_inverse(e: &Entity, grad: V) -> V {
    let local = rotate(qnorm(conj(q(e, ent::ORIENTATION))), grad);
    rotate(qnorm(q(e, ent::ORIENTATION)), matrix_vec(e, ent::INV_INERTIA, local))
}
fn positive_inertia(x: f64) -> f64 {
    if x.is_finite() && x > INERTIA_EPS {
        x
    } else {
        0.0
    }
}
fn rotation_vector(e: &Entity) -> V {
    if e[ent::HAS_PREV_ORIENTATION] == 0.0 || e[ent::HAS_ORIENTATION] == 0.0 {
        return [0.0; 3];
    }
    let mut delta = qnorm(mul(q(e, ent::ORIENTATION), qnorm(conj(q(e, ent::PREV_ORIENTATION)))));
    if delta[3] < 0.0 {
        for x in &mut delta {
            *x *= -1.0;
        }
    }
    let w = delta[3].clamp(-1.0, 1.0);
    let s = length([delta[0], delta[1], delta[2]]);
    let angle = 2.0 * atan2(s, w);
    if angle <= EPS {
        return [0.0; 3];
    }
    if s <= EPS {
        return [0.0; 3];
    }
    scale([delta[0] / s, delta[1] / s, delta[2] / s], angle)
}
fn spin_angle(e: &Entity) -> f64 {
    if e[ent::HAS_SPIN_REFERENCE] == 0.0 {
        return 0.0;
    }
    let curr = if e[ent::PARENT] >= 0.0 && e[ent::MEMBER_FLAGS] as u32 & ent::MEMBER_HAS_LOCAL_ORIENTATION != 0 {
        q(e, ent::LOCAL_ORIENTATION)
    } else {
        q(e, ent::ORIENTATION)
    };
    let rel = qnorm(mul(qnorm(conj(q(e, ent::SPIN_REFERENCE))), curr));
    let axis = norm(v(e, ent::CABLE_PLANE_NORMAL_LOCAL));
    let projection = rel[0] * axis[0] + rel[1] * axis[1] + rel[2] * axis[2];
    let twist = [
        axis[0] * projection,
        axis[1] * projection,
        axis[2] * projection,
        rel[3],
    ];
    if twist[0] * twist[0] + twist[1] * twist[1] + twist[2] * twist[2] + twist[3] * twist[3] <= EPS
    {
        return 0.0;
    }
    let twist = qnorm(twist);
    let s = twist[0] * axis[0] + twist[1] * axis[1] + twist[2] * axis[2];
    let mut angle = 2.0 * atan2(s, twist[3]);
    while angle > PI {
        angle -= 2.0 * PI;
    }
    while angle < -PI {
        angle += 2.0 * PI;
    }
    angle
}
fn world_pos(es: &[Entity], id: usize) -> Option<V> {
    let e = &es[id];
    if e[ent::PARENT] >= 0.0 {
        let body = &es[e[ent::PARENT] as usize];
        if body[ent::HAS_POSITION] != 0.0 && body[ent::HAS_ORIENTATION] != 0.0 && e[ent::MEMBER_FLAGS] as u32 & ent::MEMBER_HAS_LOCAL_POSITION != 0 {
            return Some(add(v(body, ent::POSITION), rotate(q(body, ent::ORIENTATION), v(e, ent::LOCAL_POSITION))));
        }
    }
    if e[ent::HAS_POSITION] != 0.0 {
        Some(v(e, ent::POSITION))
    } else {
        None
    }
}
fn world_quat(es: &[Entity], id: usize) -> Option<Q> {
    let e = &es[id];
    if e[ent::PARENT] >= 0.0 {
        let body = &es[e[ent::PARENT] as usize];
        if body[ent::HAS_ORIENTATION] != 0.0 && e[ent::MEMBER_FLAGS] as u32 & ent::MEMBER_HAS_LOCAL_ORIENTATION != 0 {
            return Some(qnorm(mul(q(body, ent::ORIENTATION), q(e, ent::LOCAL_ORIENTATION))));
        }
    }
    if e[ent::HAS_ORIENTATION] != 0.0 {
        Some(qnorm(q(e, ent::ORIENTATION)))
    } else {
        None
    }
}
/// An entity's id with its world position and, when it has one, orientation.
type Frame = (usize, Option<V>, Option<Q>);
fn frame(es: &[Entity], id: usize) -> Frame {
    let pos = world_pos(es, id);
    (id, pos, if pos.is_some() { world_quat(es, id) } else { None })
}
fn place(f: &Frame, local: V) -> V {
    let Some(pos) = f.1 else {
        return local;
    };
    add(pos, f.2.map_or(local, |q| rotate(q, local)))
}
fn attachment(es: &[Entity], id: usize, local: V) -> V {
    place(&frame(es, id), local)
}
fn update_local(es: &mut [Entity], id: usize) {
    let (parent, oriented) = (es[id][ent::PARENT], es[id][ent::HAS_ORIENTATION]);
    if parent < 0.0 || oriented == 0.0 {
        return;
    }
    let body = &es[parent as usize];
    if body[ent::HAS_ORIENTATION] == 0.0 {
        return;
    }
    let local = qnorm(mul(qnorm(conj(q(body, ent::ORIENTATION))), q(&es[id], ent::ORIENTATION)));
    put_q(&mut es[id], ent::LOCAL_ORIENTATION, local);
    es[id][ent::LOCAL_UPDATED] = 1.0;
}

// Attachment geometry uses caller-prepared live endpoint frames. Each result
// is independent; winding/topology/history remain owned by the JS update.
#[derive(Clone, Copy)]
struct Basis {
    n: V,
    u: V,
    v: V,
}
fn basis(n: V) -> Basis {
    if dot(n, n) <= EPS {
        return Basis {
            n: [0.0, 0.0, 1.0],
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
        };
    }
    let n = norm(n);
    let reference = if n[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let mut u = sub(reference, scale(n, dot(n, reference)));
    if dot(u, u) <= EPS {
        let r = [0.0, 0.0, 1.0];
        u = sub(r, scale(n, dot(n, r)));
    }
    let u = norm(u);
    Basis {
        n,
        u,
        v: cross(n, u),
    }
}
fn project(point: V, origin: V, b: Basis) -> [f64; 2] {
    let rel = sub(point, origin);
    [dot(rel, b.u), dot(rel, b.v)]
}
fn lift(point: [f64; 2], origin: V, b: Basis) -> V {
    add(add(origin, scale(b.u, point[0])), scale(b.v, point[1]))
}
// A unit tangent normal has a known projection along the line of centres.
// Choose the winding side with the sign of its perpendicular component.
fn tangent_normal(delta: [f64; 2], distance: f64, projection: f64, left: bool) -> [f64; 2] {
    let c = projection.clamp(-1.0, 1.0);
    let s = ((1.0 - c) * (1.0 + c)).sqrt() * if left { 1.0 } else { -1.0 };
    [
        (c * delta[0] - s * delta[1]) / distance,
        (c * delta[1] + s * delta[0]) / distance,
    ]
}
fn circle_point(point: [f64; 2], center: [f64; 2], r: f64, cw: bool, first: bool) -> [f64; 2] {
    let delta = [point[0] - center[0], point[1] - center[1]];
    let d_sq = delta[0] * delta[0] + delta[1] * delta[1];
    let d = d_sq.sqrt();
    let normal = if d_sq <= r * r + EPS {
        if d_sq > EPS {
            [delta[0] / d, delta[1] / d]
        } else {
            [-1.0, 0.0]
        }
    } else {
        tangent_normal(delta, d, r / d, cw != first)
    };
    [center[0] + r * normal[0], center[1] + r * normal[1]]
}
fn circle_circle(
    a: [f64; 2],
    ra: f64,
    cwa: bool,
    b: [f64; 2],
    rb: f64,
    cwb: bool,
) -> ([f64; 2], [f64; 2]) {
    let delta = [b[0] - a[0], b[1] - a[1]];
    let d = delta[0].hypot(delta[1]);
    if d < EPS {
        return ([a[0] + ra, a[1]], [b[0] + rb, b[1]]);
    }
    let signed_rb = if cwa == cwb { rb } else { -rb };
    let normal = tangent_normal(delta, d, (ra - signed_rb) / d, cwa);
    (
        [a[0] + ra * normal[0], a[1] + ra * normal[1]],
        [b[0] + signed_rb * normal[0], b[1] + signed_rb * normal[1]],
    )
}
fn rolling_attachment(
    center: Option<V>,
    other: Option<V>,
    r: f64,
    has_radius: bool,
    n: V,
    cw: bool,
    first: bool,
) -> Option<V> {
    let center = center?;
    let Some(mut other) = other else {
        return Some(center);
    };
    if !has_radius {
        return Some(center);
    }
    if dot(n, n) > EPS {
        let n = norm(n);
        other = sub(other, scale(n, dot(sub(other, center), n)));
    }
    let b = basis(n);
    // A rolling endpoint uses sphere-to-point (first=false); B uses the reverse.
    let tangent = circle_point(
        project(other, center, b),
        [0.0; 2],
        r,
        cw,
        !first,
    );
    Some(lift(tangent, center, b))
}
fn rotate_axis(point: V, axis: V, angle: f64) -> V {
    let n = norm(axis);
    let c = cos(angle);
    let s = sin(angle);
    add(
        add(scale(point, c), scale(cross(n, point), s)),
        scale(n, dot(point, n) * (1.0 - c)),
    )
}
fn attachment_data(data: &mut [f64]) {
    let a = &data[..attach::END];
    let b = &data[attach::END..2 * attach::END];
    let flags_a = a[attach::FLAGS] as u32;
    let flags_b = b[attach::FLAGS] as u32;
    let pa = if flags_a & attach::HAS_POSITION != 0 {
        Some(v(a, attach::POSITION))
    } else {
        None
    };
    let pb = if flags_b & attach::HAS_POSITION != 0 {
        Some(v(b, attach::POSITION))
    } else {
        None
    };
    let na = v(a, attach::NORMAL);
    let nb = v(b, attach::NORMAL);
    let rotated_a = a[attach::HYBRID_ATTACHMENT] != 0.0 && a[attach::DELTA].abs() > EPS;
    let rotated_b = b[attach::HYBRID_ATTACHMENT] != 0.0 && b[attach::DELTA].abs() > EPS;
    let parallel = dot(na, na) > EPS
        && dot(nb, nb) > EPS
        && (dot(norm(na), norm(nb)).abs() - 1.0).abs() <= 1e-6;
    let common = a[attach::ROLLING] != 0.0 && b[attach::ROLLING] != 0.0 && parallel && !rotated_a && !rotated_b;
    let mut current_a = pa;
    let mut current_b = pb;
    if common {
        if let (Some(pa), Some(pb)) = (pa, pb) {
            if flags_a & attach::HAS_RADIUS != 0 && flags_b & attach::HAS_RADIUS != 0 {
                let basis = basis(na);
                let offset = dot(sub(pb, pa), basis.n);
                let (ta, tb) = circle_circle(
                    [0.0; 2],
                    a[attach::RADIUS],
                    a[attach::CW] != 0.0,
                    project(pb, pa, basis),
                    b[attach::RADIUS],
                    b[attach::CW] != 0.0,
                );
                current_a = Some(lift(ta, pa, basis));
                current_b = Some(add(lift(tb, pa, basis), scale(basis.n, offset)));
            }
        }
    } else {
        let tracked = attach::HAS_POSITION | attach::HAS_PREV;
        for side in 0..2 {
            let e = if side == 0 { a } else { b };
            let flags = e[attach::FLAGS] as u32;
            let rotated = if side == 0 { rotated_a } else { rotated_b };
            if (rotated || e[attach::ROLLING] == 0.0) && e[attach::HYBRID] != 0.0 && flags & tracked == tracked {
                let old = v(e, attach::OLD_POINT);
                let prev = v(e, attach::PREV);
                let rotation_delta =
                    sub(add(rotate_axis(sub(old, prev), v(e, attach::NORMAL), e[attach::DELTA]), prev), old);
                let result = Some(add(add(old, sub(v(e, attach::POSITION), prev)), rotation_delta));
                if side == 0 {
                    current_a = result;
                } else {
                    current_b = result;
                }
            }
        }
        if a[attach::ROLLING] != 0.0 && !rotated_a {
            current_a = rolling_attachment(
                pa,
                current_b,
                a[attach::RADIUS],
                flags_a & attach::HAS_RADIUS != 0,
                na,
                a[attach::CW] != 0.0,
                true,
            );
        }
        if b[attach::ROLLING] != 0.0 && !rotated_b {
            current_b = rolling_attachment(
                pb,
                current_a,
                b[attach::RADIUS],
                flags_b & attach::HAS_RADIUS != 0,
                nb,
                b[attach::CW] != 0.0,
                false,
            );
        }
    }
    if let Some(a) = current_a {
        put_v(data, attach::POINT_A, a);
    }
    if let Some(b) = current_b {
        put_v(data, attach::POINT_B, b);
    }
    data[attach::HAS_POINT_A] = if current_a.is_some() { 1.0 } else { 0.0 };
    data[attach::HAS_POINT_B] = if current_b.is_some() { 1.0 } else { 0.0 };
}


#[derive(Clone, Copy, Default)]
struct Spin {
    id: usize,
    active: bool,
    axis: V,
    inv: f64,
    // Torque per unit tension about the spool axis (the row's shortening
    // per radian), and the same scaled by the segment's share of the row
    // tension.
    grad: f64,
    grad_f: f64,
    load_grad: f64,
    disp: f64,
    flags: u32,
}
fn spin(es: &[Entity], joint: &Joint, side: usize, point: V, grad: V, known: &Frame) -> Spin {
    let offset = if side == 0 { joint::SPOOL_A } else { joint::SPOOL_B };
    if joint[offset] < 0.0 {
        return Spin::default();
    }
    let id = joint[offset] as usize;
    let e = &es[id];
    if e[ent::SPINS] == 0.0 || e[ent::HAS_ORIENTATION] == 0.0 {
        return Spin::default();
    }
    let (_, pos, quat) = if known.0 == id { *known } else { frame(es, id) };
    let Some(center) = pos else {
        return Spin::default();
    };
    let orient = quat.unwrap_or(q(e, ent::ORIENTATION));
    let axis = rotate(orient, v(e, ent::CABLE_PLANE_NORMAL_LOCAL));
    if dot(axis, axis) <= EPS {
        return Spin::default();
    }
    let axis = norm(axis);
    // Match both normalizations in effectiveInertiaAboutWorldAxis/localAxis.
    let local = norm(rotate(qnorm(conj(orient)), norm(axis)));
    let inertia = positive_inertia(dot(local, matrix_vec(e, ent::INERTIA, local)));
    // A motor that yields keeps its losses' damping (`ent::PASSIVE_DAMPING_DT2`): it sheds only
    // the drive's stiffness.
    let free = if inertia > INERTIA_EPS {
        1.0 / (inertia + e[ent::PASSIVE_DAMPING_DT2])
    } else {
        0.0
    };
    if free <= EPS {
        return Spin::default();
    }
    // Torque-mode rotors move after the solve, and perfect servos are prescribed.
    let inv = if e[ent::TORQUE_MODE] != 0.0 || e[ent::SERVO_PRESCRIBED] != 0.0 {
        0.0
    } else if e[ent::MOTOR_STIFFNESS] > EPS {
        // dt² is packed into stiffness by the adapter, except for its threshold.
        let effective = inertia + e[ent::MOTOR_STIFFNESS_DT2];
        if effective > EPS {
            1.0 / effective
        } else {
            free
        }
    } else {
        free
    };
    // The stored hybrid gradient is a lengthening per radian: negate it to
    // match `geom`.
    let geom = dot(cross(sub(point, center), grad), axis);
    let flags = joint[joint::SPIN_FLAGS_A + side] as u32;
    let stored = -joint[joint::STORED_GRAD_A + side];
    let solve_grad = if flags & joint::SPIN_STORED_GRAD != 0 && e[ent::TORQUE_MODE] != 0.0 {
        stored
    } else {
        geom
    };
    let weight = joint[joint::WEIGHT];
    Spin {
        id,
        active: true,
        axis,
        inv,
        grad: solve_grad,
        grad_f: weight * solve_grad,
        load_grad: weight * if flags & joint::SPIN_STORED_LOAD != 0 { stored } else { solve_grad },
        disp: solve_grad * spin_angle(e),
        flags,
    }
}
/// Rotor members (spools/rollers mounted on a body) of each body. They
/// counter-spin when a cable turns their carrier, so they enter its mass
/// matrix. Wheels turned by the material passing them this step are excluded.
pub(crate) fn fill_rotor_members(es: &[Entity], kinematic: &[bool], members: &mut Vec<Vec<usize>>) {
    members.resize_with(es.len(), Vec::new);
    for m in members.iter_mut() {
        m.clear();
    }
    for id in 0..es.len() {
        if !kinematic[id] && rotor(es, id).is_some() {
            members[es[id][ent::PARENT] as usize].push(id);
        }
    }
}
fn rotor(es: &[Entity], id: usize) -> Option<(V, V, f64)> {
    let e = &es[id];
    if e[ent::PARENT] < 0.0 || e[ent::SPINS] == 0.0 || e[ent::ROTATES] != 0.0 {
        return None;
    }
    let orient = world_quat(es, id)?;
    let axis = norm(rotate(orient, v(e, ent::CABLE_PLANE_NORMAL_LOCAL)));
    let local = norm(rotate(qnorm(conj(orient)), axis));
    let inertia = positive_inertia(dot(local, matrix_vec(e, ent::INERTIA, local)));
    if inertia <= INERTIA_EPS {
        return None;
    }
    let coupling = rotate(orient, matrix_vec(e, ent::INERTIA, local));
    let inverse = if e[ent::TORQUE_MODE] != 0.0 || e[ent::SERVO_PRESCRIBED] != 0.0 {
        0.0
    } else {
        1.0 / (inertia + e[ent::MOTOR_STIFFNESS_DT2])
    };
    Some((axis, coupling, inverse))
}
/// One body touched by a row: summed geometric (c) and tension-weighted (f)
/// gradients. `arm` keeps the unconditional rotational arm for damping.
#[derive(Clone, Copy, Default)]
struct Body {
    id: usize,
    gc: V,
    gf: V,
    ac: V,
    af: V,
    arm: V,
    coupled: bool,
}
// Coupled carrier / relative-rotor mass matrix. Include unloaded rotors:
// they counter-spin when a cable turns their carrier.
#[derive(Default)]
struct AngularResponse {
    bodies: Vec<(usize, V)>,
    rotors: Vec<(usize, V, f64, Q)>,
}
impl AngularResponse {
    fn owns(&self, id: usize) -> bool { self.rotors.iter().any(|r| r.0 == id) }
}
fn angular_response(
    es: &[Entity],
    members: &[Vec<usize>],
    bodies: &mut [Body],
    spins: &[Spin],
    groups: &mut Vec<(usize, V, V)>,
    rotors: &mut Vec<(usize, V, V, f64, f64, f64)>,
    result: &mut AngularResponse,
) {
    result.bodies.clear();
    result.rotors.clear();
    groups.clear();
    for b in bodies.iter_mut() {
        let parent = es[b.id][ent::PARENT];
        let carrier = if parent >= 0.0 { parent as usize } else { b.id };
        if members[carrier].is_empty() {
            continue;
        }
        b.coupled = true;
        let index = groups.iter().position(|g| g.0 == carrier).unwrap_or_else(|| {
            groups.push((carrier, [0.0; 3], [0.0; 3]));
            groups.len() - 1
        });
        if parent < 0.0 {
            groups[index].1 = add(groups[index].1, b.ac);
            groups[index].2 = add(groups[index].2, b.af);
        }
    }
    for &(carrier, _, gf) in groups.iter() {
        let orient = qnorm(q(&es[carrier], ent::ORIENTATION));
        let axes = [
            rotate(orient, [1.0, 0.0, 0.0]),
            rotate(orient, [0.0, 1.0, 0.0]),
            rotate(orient, [0.0, 0.0, 1.0]),
        ];
        let mut tensor = [0.0; 9];
        for r in 0..3 {
            for c in 0..3 {
                for k in 0..3 {
                    for j in 0..3 {
                        tensor[r * 3 + c] += axes[k][r] * es[carrier][ent::INERTIA + k * 3 + j] * axes[j][c];
                    }
                }
            }
        }
        let mut rhs = gf;
        rotors.clear();
        for &id in &members[carrier] {
            let Some((axis, coupling, mut inverse)) = rotor(es, id) else {
                continue;
            };
            let mut grad = 0.0;
            let mut grad_f = 0.0;
            for spin in spins {
                if spin.active && spin.id == id {
                    inverse = spin.inv;
                    grad += spin.grad;
                    grad_f += spin.grad_f;
                }
            }
            for r in 0..3 {
                for c in 0..3 {
                    tensor[r * 3 + c] -= inverse * coupling[r] * coupling[c];
                }
            }
            rhs = add(rhs, scale(coupling, -inverse * grad_f));
            rotors.push((id, axis, coupling, inverse, grad, grad_f));
        }
        let angular = matrix_vec(&engine::inverse_tensor(tensor), 0, rhs);
        result.bodies.push((carrier, angular));
        for &(id, axis, coupling, inverse, _, grad_f) in rotors.iter() {
            let angle = inverse * (grad_f - dot(coupling, angular));
            result.rotors.push((id, axis, angle, orient));
        }
    }
}
/// One XPBD row. A single cable segment, or several segments that share one
/// tension because the guides between them slip (frictionless, or at the
/// capstan limit). Material moves freely inside a row, so its constraint is
/// the row's total length C = Σdᵢ − Σrᵢ, while segment i pulls with ρᵢ·T:
/// forces use the weighted gradient Σρᵢ∇dᵢ.
#[derive(Clone, Copy, Default)]
pub(crate) struct Row {
    pub start: usize,
    pub end: usize,
    /// Damping only: the cable has no stiffness.
    pub zero: bool,
    /// Σρᵢcᵢ / dt², with cᵢ = rᵢ / EA.
    pub alpha: f64,
    /// Relaxation time B/EA over dt (the same for every segment).
    pub gamma: f64,
    pub damping_step: f64,
    pub inv_dt2: f64,
    /// Row stiffness and damping seen by motors.
    pub spring: f64,
    pub damping: f64,
}
/// Cable torque on a spool, about its axis (tension −λ/dt² times the
/// gradient). Position motors keep it for the next step's
/// servo current limit; only torque mode also records its observation flags
/// and stiffness/damping coefficients.
fn load(es: &mut [Entity], s: Spin, row: &Row, lambda: f64, record_coefficients: bool) {
    if !s.active || row.inv_dt2 <= 0.0 || s.load_grad.abs() <= EPS {
        return;
    }
    let torque = -lambda * row.inv_dt2 * s.load_grad;
    if torque == 0.0 {
        return;
    }
    let e = &mut es[s.id];
    e[ent::CABLE_LOAD_TORQUE] += torque;
    if e[ent::TORQUE_MODE] == 0.0 {
        return;
    }
    e[ent::CABLE_LOAD_FLAGS] = (e[ent::CABLE_LOAD_FLAGS] as u32 | ent::LOAD_TORQUE) as f64;
    if s.flags & joint::SPIN_COEFFICIENTS != 0 && record_coefficients {
        let g = s.load_grad * s.load_grad;
        if row.spring > 0.0 {
            e[ent::CABLE_LOAD_STIFFNESS] += row.spring * g;
            e[ent::CABLE_LOAD_FLAGS] = (e[ent::CABLE_LOAD_FLAGS] as u32 | ent::LOAD_STIFFNESS) as f64;
        }
        if row.damping > 0.0 {
            e[ent::CABLE_LOAD_DAMPING] += row.damping * g;
            e[ent::CABLE_LOAD_FLAGS] = (e[ent::CABLE_LOAD_FLAGS] as u32 | ent::LOAD_DAMPING) as f64;
        }
    }
}
fn transfer(js: &mut [Joint], id: f64, force: f64) {
    if id >= 0.0 && force.is_finite() && force > 0.0 {
        let j = &mut js[id as usize];
        j[joint::TRANSFER] = j[joint::TRANSFER].max(force);
    }
}
// Transfer only final force estimates, never intermediate iteration peaks.
pub(crate) fn finalize_force_transfers(js: &mut [Joint]) {
    for idx in 0..js.len() {
        let j = js[idx];
        let flags = j[joint::FLAGS] as u32;
        if flags == 0 {
            continue;
        }
        transfer(js, j[joint::TRANSFER_PREV], j[joint::TENSION]);
        transfer(js, j[joint::TRANSFER_NEXT], j[joint::TENSION]);
    }
}
/// A row's current geometry: returns its total error and writes each
/// segment's direction and spin flags, and the row's bodies and spins.
fn gather(
    es: &[Entity],
    js: &[Joint],
    row: &Row,
    bodies: &mut Vec<Body>,
    spins: &mut Vec<Spin>,
    directions: &mut Vec<V>,
    joint_flags: &mut Vec<u32>,
) -> f64 {
    bodies.clear();
    spins.clear();
    directions.clear();
    directions.resize(row.end - row.start, [0.0; 3]);
    joint_flags.clear();
    joint_flags.resize(row.end - row.start, 1);
    let mut error = 0.0;
    // Consecutive segments meet at one entity: reuse its frame.
    let mut shared: Frame = (usize::MAX, None, None);
    for (k, j) in js[row.start..row.end].iter().enumerate() {
        let weight = j[joint::WEIGHT];
        let (a, b) = (j[joint::ENTITY_A] as usize, j[joint::ENTITY_B] as usize);
        let first = if shared.0 == a { shared } else { frame(es, a) };
        shared = if b == a { first } else if shared.0 == b { shared } else { frame(es, b) };
        let frames = [first, shared];
        let points = [place(&frames[0], v(j, joint::LOCAL_A)), place(&frames[1], v(j, joint::LOCAL_B))];
        let distance = length(sub(points[1], points[0]));
        error += distance - j[joint::REST];
        if distance <= EPS {
            continue;
        }
        let direction = scale(sub(points[1], points[0]), 1.0 / distance);
        directions[k] = direction;
        for side in 0..2 {
            // A member carried by its body acts on that body: the forces of a
            // span between two members of one body cancel on it.
            let mut id = j[joint::BODY_A + side] as usize;
            if es[id][ent::PARENT] >= 0.0 && es[id][ent::MEMBER_FLAGS] as u32 & ent::MEMBER_HAS_LOCAL_POSITION != 0 {
                id = es[id][ent::PARENT] as usize;
            }
            if es[id][ent::HAS_POSITION] == 0.0 {
                continue;
            }
            let grad = if side == 0 { direction } else { scale(direction, -1.0) };
            let s = spin(es, j, side, points[side], grad, &frames[side]);
            if s.active {
                joint_flags[k] |= 2 << side;
                match spins.iter_mut().find(|x| x.id == s.id) {
                    Some(x) => {
                        x.grad += s.grad;
                        x.grad_f += s.grad_f;
                        x.load_grad += s.load_grad;
                        x.disp += s.disp;
                    }
                    None => spins.push(s),
                }
            }
            let arm = cross(sub(points[side], v(&es[id], ent::POSITION)), grad);
            let slot = match bodies.iter().position(|b| b.id == id) {
                Some(slot) => slot,
                None => {
                    bodies.push(Body { id, ..Body::default() });
                    bodies.len() - 1
                }
            };
            let b = &mut bodies[slot];
            b.gc = add(b.gc, grad);
            b.gf = add(b.gf, scale(grad, weight));
            b.arm = add(b.arm, arm);
            if es[id][ent::ROTATES] != 0.0 {
                b.ac = add(b.ac, arm);
                b.af = add(b.af, scale(arm, weight));
            }
        }
    }
    error
}
#[no_mangle]
pub extern "C" fn abi_version() -> u32 {
    8
}
#[no_mangle]
pub extern "C" fn alloc_buffer(len: usize) -> *mut f64 {
    Box::into_raw(vec![0.0; len].into_boxed_slice()) as *mut f64
}
/// The JS owner supplies the exact allocation length; buffers never alias.
///
/// # Safety
/// `ptr` and `len` must be an outstanding allocation from `alloc_buffer`.
#[no_mangle]
pub unsafe extern "C" fn free_buffer(ptr: *mut f64, len: usize) {
    drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(ptr, len)));
}
