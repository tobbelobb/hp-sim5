//! Tangent geometry, swivel forks and the motion of cable attachments.

use super::*;
use super::constraints::segment_tension;
use super::sheave::passive_wheel;
use super::spool::{
    angle_shift, path_theta, spool_rho, stored_delta, stored_theta, sync_cable_spools, theta_stored,
};

pub(super) fn arc(a: V, b: V, center: V, r: f64, cw: bool, n: V, positive: bool) -> f64 {
    let basis = basis(n);
    let a = project(a, center, basis);
    let b = project(b, center, basis);
    let mut angle = atan2(b[1], b[0]) - atan2(a[1], a[0]);
    if angle > PI {
        angle -= TAU;
    }
    if angle < -PI {
        angle += TAU;
    }
    if cw {
        angle *= -1.0;
    }
    if positive && angle < 0.0 {
        angle += TAU;
    }
    r * angle
}

#[derive(Clone, Copy)]
pub(super) struct Endpoint {
    pos: Option<V>,
    prev: Option<V>,
    normal: V,
    quat: Q,
    prev_quat: Q,
    frame: Q,
    prev_frame: Q,
    delta: f64,
}
pub(super) fn internal(es: &[Entity], a: usize, b: usize) -> bool {
    es[a][ent::PARENT] >= 0.0 && es[a][ent::PARENT] == es[b][ent::PARENT]
}
pub(super) fn endpoint(es: &[Entity], id: usize, other: usize) -> Endpoint {
    let e = &es[id];
    let orientation = world_quat(es, id);
    let quat = orientation.unwrap_or(IDENTITY);
    let prev_quat = q(e, ent::PREV_ATTACHMENT_ORIENTATION);
    let frame = if internal(es, id, other) {
        q(e, ent::LOCAL_ORIENTATION)
    } else {
        quat
    };
    let prev_frame = if internal(es, id, other) {
        q(e, ent::PREV_ATTACHMENT_LOCAL_ORIENTATION)
    } else {
        prev_quat
    };
    let normal = plane_with_orientation(e, || orientation);
    let delta = if !has(e, CABLE_LINK) || e[ent::HAS_ORIENTATION] == 0.0 || frame == prev_frame {
        0.0
    } else if has(e, LOCAL_AXIS) {
        twist(qnorm(mul(qnorm(conj(prev_frame)), frame)), v(e, ent::CABLE_PLANE_NORMAL_LOCAL), EPS)
    } else {
        let rel = qnorm(mul(quat, qnorm(conj(prev_quat))));
        let w = rel[3].clamp(-1.0, 1.0);
        let mut a = 2.0 * acos(w);
        if a < EPS {
            0.0
        } else {
            let s = (1.0 - w * w).max(0.0).sqrt();
            let axis = if s < EPS {
                norm(normal)
            } else {
                [rel[0] / s, rel[1] / s, rel[2] / s]
            };
            let d = dot(axis, normal);
            if d == 0.0 {
                a
            } else {
                if a > PI {
                    a -= TAU;
                }
                a * d.signum()
            }
        }
    };
    Endpoint {
        pos: world_pos(es, id),
        prev: if has(e, CABLE_LINK) {
            Some(v(e, ent::PREV_ATTACHMENT_POSITION))
        } else {
            None
        },
        normal,
        quat,
        prev_quat,
        frame,
        prev_frame,
        delta,
    }
}
type AttachmentGeometry = ([Option<V>; 2], [Endpoint; 2], [(f64, f64); 2]);
fn geometry(c: &Cable, i: usize, es: &[Entity], layering: bool) -> AttachmentGeometry {
    let ids = [c.entity(i, 0), c.entity(i, 1)];
    let endpoints = [endpoint(es, ids[0], ids[1]), endpoint(es, ids[1], ids[0])];
    let radii = [
        c.radius(es, i, ids[0], layering),
        c.radius(es, i + 1, ids[1], layering),
    ];
    let mut buf = [0.0; attach::LEN];
    for side in 0..2 {
        let e = endpoints[side];
        let o = side * attach::END;
        let kind = c.kind(i + side);
        if let Some(pos) = if kind == link_kind::CONTACT { Some(c.point(i, side)) } else { e.pos } {
            put_v(&mut buf, o + attach::POSITION, pos);
        }
        if let Some(prev) = e.prev {
            put_v(&mut buf, o + attach::PREV, prev);
        }
        put_v(&mut buf, o + attach::NORMAL, e.normal);
        put_v(&mut buf, o + attach::OLD_POINT, c.point(i, side));
        buf[o + attach::DELTA] = e.delta;
        let bit = |set: bool, flag: u32| if set { flag } else { 0 };
        buf[o + attach::FLAGS] = (bit(e.pos.is_some(), attach::HAS_POSITION)
            | bit(e.prev.is_some(), attach::HAS_PREV)
            | bit(radii[side].0.is_finite(), attach::HAS_RADIUS)) as f64;
        buf[o + attach::RADIUS] = radii[side].0;
        buf[o + attach::CW] = f64::from(c.cw(i + side, side == 0));
        buf[o + attach::ROLLING] = f64::from(rolling(kind));
        buf[o + attach::HYBRID] = f64::from(hybrid(kind));
        buf[o + attach::HYBRID_ATTACHMENT] = f64::from(kind == link_kind::HYBRID_ATTACHMENT);
        // The feed line meets a swivel pulley at its fixed entry point.
        if has(&es[ids[side]], SWIVEL) && es[ids[side]][ent::SWIVEL_FEED] == ids[1 - side] as f64 {
            put_v(&mut buf, o + attach::POSITION, v(&es[ids[side]], ent::SWIVEL_ENTRY));
            buf[o + attach::ROLLING] = 0.0;
        }
    }
    // The same pure tangent kernel used by the standalone ABI.
    attachment_data(&mut buf);
    (
        [
            if buf[attach::HAS_POINT_A] != 0.0 {
                Some(v(&buf, attach::POINT_A))
            } else {
                None
            },
            if buf[attach::HAS_POINT_B] != 0.0 {
                Some(v(&buf, attach::POINT_B))
            } else {
                None
            },
        ],
        endpoints,
        radii,
    )
}
pub(super) fn relative_angle(es: &[Entity], id: usize, e: Endpoint, point: V) -> f64 {
    let rel = sub(point, e.pos.unwrap_or([0.0; 3]));
    if has(&es[id], LOCAL_AXIS) {
        let rel = rotate(qnorm(conj(e.quat)), rel);
        let b = basis(v(&es[id], ent::CABLE_PLANE_NORMAL_LOCAL));
        atan2(dot(rel, b.v), dot(rel, b.u))
    } else {
        let b = basis(e.normal);
        wrap(atan2(dot(rel, b.v), dot(rel, b.u)) - angle_for(es, id, e.quat, e.frame))
    }
}
fn rotate_entity(es: &mut [Entity], id: usize, axis: V, angle: f64) {
    if !angle.is_finite() || angle.abs() <= EPS || dot(axis, axis) <= EPS {
        return;
    }
    let result = qnorm(mul(axis_angle(norm(axis), angle), q(&es[id], ent::ORIENTATION)));
    put_q(&mut es[id], ent::ORIENTATION, result);
    update_local(es, id);
}

/// Turns each swivel pulley's fork about its entry axis towards the line
/// leaving it: the wheel centre sits one radius from the entry point, in the
/// plane of the axis and the leaving line's far end.
pub(super) fn swivel(c: &Cable, es: &mut [Entity], layering: bool) {
    for li in 1..c.count() {
        let id = c.entity(li - 1, 1);
        if !has(&es[id], SWIVEL) {
            continue;
        }
        let (entry, axis) = (v(&es[id], ent::SWIVEL_ENTRY), norm(v(&es[id], ent::SWIVEL_AXIS)));
        // The line arrives along the axis, so the far end lies off it.
        let far = |seg: usize, side: usize, link: usize| {
            let p = if attachment_kind(c.kind(link)) {
                world_pos(es, c.entity(seg, side)).unwrap_or(c.point(seg, side))
            } else {
                c.point(seg, side)
            };
            let rel = sub(p, entry);
            sub(rel, scale(axis, dot(rel, axis)))
        };
        let (before, after) = (far(li - 1, 0, li - 1), far(li, 1, li + 1));
        let (radial, feed) = if length(after) >= length(before) {
            (after, c.entity(li - 1, 0))
        } else {
            (before, c.entity(li, 1))
        };
        es[id][ent::SWIVEL_FEED] = feed as f64;
        let r = c.radius(es, li, id, layering).0;
        if length(radial) <= EPS || !r.is_finite() {
            continue;
        }
        let out = norm(radial);
        put_v(&mut es[id], ent::POSITION, add(entry, scale(out, r)));
        put_v(&mut es[id], ent::CABLE_PLANE_NORMAL, norm(cross(out, axis)));
    }
}
/// `rel`, taken about a swivel wheel's previous centre `prev`, turned with its
/// fork to the current centre `pos`.
fn swivel_turn(e: &Entity, prev: V, pos: V, rel: V) -> V {
    let (entry, axis) = (v(e, ent::SWIVEL_ENTRY), norm(v(e, ent::SWIVEL_AXIS)));
    let radial = |p: V| {
        let d = sub(p, entry);
        sub(d, scale(axis, dot(d, axis)))
    };
    let (from, to) = (radial(prev), radial(pos));
    let angle = atan2(dot(cross(from, to), axis), dot(from, to));
    rotate(axis_angle(axis, angle), rel)
}

pub(super) fn update_attachments(c: &mut Cable, es: &mut [Entity], layering: bool, clamp: bool) {
    let half = if layering { c.data[path::HALF_WIDTH] } else { 0.0 };
    sync_cable_spools(c, es, layering);
    let (k_r, strained, init_f) = c.spool_config();
    let spool_physics = k_r != 0.0 || strained;
    let cpl = c.data[path::COMPLIANCE_PER_LENGTH];
    let n_segs = c.count();
    // Sample both stations before moving any material between spans or coils.
    let end_forces = [0, n_segs].map(|link| {
        if spool_physics && n_segs > 0 && hybrid(c.kind(link)) {
            segment_tension(c, link.min(n_segs - 1), es, layering)
        } else {
            0.0
        }
    });
    for i in 0..n_segs {
        let ids = [c.entity(i, 0), c.entity(i, 1)];
        let (points, mut ends, radii) = geometry(c, i, es, layering);
        for side in 0..2 {
            let li = i + side;
            let lo = c.lo(li);
            let id = ids[side];
            if c.kind(li) != link_kind::HYBRID
                || (side == 0 && i != 0)
                || (side == 1 && i + 1 != n_segs)
                || es[id][ent::HAS_HYBRID_KNOT] == 0.0
            {
                continue;
            }
            if c.data[lo + link::KNOT_STATE] == 2.0 {
                if es[id][ent::HYBRID_KNOT_COUNT] == 0.0 {
                    c.data[lo + link::KNOT_STATE] = 1.0;
                    es[id][ent::HYBRID_KNOT_COUNT] += 1.0;
                } else {
                    c.data[lo + link::KNOT_ANGLE] = f64::NAN;
                    c.data[lo + link::KNOT_STATE] = 0.0;
                }
            }
            if c.data[lo + link::KNOT_ANGLE].is_finite() {
                continue;
            }
            let e = ends[side];
            if e.prev.is_none() {
                continue;
            }
            let previous = Endpoint {
                pos: e.prev,
                quat: e.prev_quat,
                frame: e.prev_frame,
                ..e
            };
            let theta = stored_theta(c.geom_stored(li), es[id][ent::RADIUS], half).abs();
            let sign = if c.cw(li, side == 0) == (side == 0) {
                -1.0
            } else {
                1.0
            };
            c.data[lo + link::KNOT_ANGLE] =
                wrap(relative_angle(es, id, previous, c.point(i, side)) - sign * theta);
            c.data[lo + link::KNOT_STATE] = 1.0;
            es[id][ent::HYBRID_KNOT_COUNT] += 1.0;
        }
        let mut geom_shifts = [0.0; 2];
        let mut relative_turns = [ends[0].delta, ends[1].delta];
        for side in 0..2 {
            let e = ends[side];
            let (radius, theta) = radii[side];
            let kind = c.kind(i + side);
            if !rolling(kind) || !radius.is_finite() {
                continue;
            }
            let (Some(prev), Some(pos), Some(point)) = (e.prev, e.pos, points[side]) else {
                continue;
            };
            let old = c.point(i, side);
            if length(sub(old, prev)) < 1e-4 {
                continue;
            }
            let mut old_rel = sub(old, prev);
            let mut new_rel = sub(point, pos);
            let mut normal = e.normal;
            if internal(es, ids[0], ids[1]) {
                let old_body = qnorm(mul(e.prev_quat, qnorm(conj(e.prev_frame))));
                let new_body = qnorm(mul(e.quat, qnorm(conj(e.frame))));
                old_rel = rotate(qnorm(conj(old_body)), old_rel);
                new_rel = rotate(qnorm(conj(new_body)), new_rel);
                normal = rotate(qnorm(conj(new_body)), normal);
                if dot(normal, normal) > EPS {
                    normal = norm(normal);
                }
            }
            if has(&es[ids[side]], SWIVEL) {
                old_rel = swivel_turn(&es[ids[side]], prev, pos, old_rel);
            }
            let cw = c.cw(i + side, side == 0);
            if hybrid(kind) && half > EPS {
                // Integrate the drum turn relative to the exit tangent once.
                // The radius can change during either motion on a layer ramp.
                let tangent = arc(old_rel, new_rel, [0.0; 3], 1.0, false, normal, false);
                relative_turns[side] = e.delta - tangent;
                geom_shifts[side] = stored_delta(
                    path_theta(theta, side), relative_turns[side], cw,
                    es[ids[side]][ent::RADIUS], half, radius,
                );
                continue;
            }
            geom_shifts[side] = arc(old_rel, new_rel, [0.0; 3], radius, cw, normal, false);
            // A wheel no motor turns follows the line; its rotation carries
            // no material (the row moves it, see `transport`).
            geom_shifts[side] += if hybrid(kind) {
                stored_delta(theta, e.delta, cw, es[ids[side]][ent::RADIUS], half, radius)
            } else if passive_wheel(c, i + side, es) {
                0.0
            } else if cw {
                e.delta * radius
            } else {
                -e.delta * radius
            };
        }

        // Compute per-side spool constitutive conversion factors and preview rest transfers
        // BEFORE clamping so clamping enforces the minimum segment rest length in true material units
        // and never mutates the spool coil stack on rolled-back moves.
        let is_end_spool = [
            spool_physics && i == 0 && hybrid(c.kind(i)),
            spool_physics && i + 1 == n_segs && hybrid(c.kind(i + 1)),
        ];
        let rho_now = [
            if is_end_spool[0] { spool_rho(radii[0].0, k_r, cpl, strained, end_forces[0]) } else { 1.0 },
            if is_end_spool[1] { spool_rho(radii[1].0, k_r, cpl, strained, end_forces[1]) } else { 1.0 },
        ];
        let rho_init = [
            if is_end_spool[0] { spool_rho(radii[0].0, k_r, cpl, strained, init_f) } else { 1.0 },
            if is_end_spool[1] { spool_rho(radii[1].0, k_r, cpl, strained, init_f) } else { 1.0 },
        ];
        let mut rest_shifts = [
            if is_end_spool[0] {
                c.spool_ends[0].preview_rest_delta(geom_shifts[0], rho_now[0], rho_init[0])
            } else {
                geom_shifts[0]
            },
            if is_end_spool[1] {
                -c.spool_ends[1].preview_rest_delta(-geom_shifts[1], rho_now[1], rho_init[1])
            } else {
                geom_shifts[1]
            },
        ];

        let rest = c.rest(i);
        if clamp && rest.is_finite() {
            let unclamped = rest - rest_shifts[0] + rest_shifts[1];
            if unclamped < 1e-6 {
                let lift = 1e-6 - unclamped;
                let a = rest_shifts[0].max(0.0);
                let b = (-rest_shifts[1]).max(0.0);
                let da_rest = if a + b > EPS {
                    lift * (a / (a + b))
                } else {
                    0.0
                };
                let db_rest = lift - da_rest;
                let target_rest = [rest_shifts[0] - da_rest, rest_shifts[1] + db_rest];
                let target_geom = [
                    if is_end_spool[0] {
                        c.spool_ends[0].geom_for_rest_delta(target_rest[0], rho_now[0], rho_init[0])
                    } else {
                        target_rest[0]
                    },
                    if is_end_spool[1] {
                        -c.spool_ends[1].geom_for_rest_delta(-target_rest[1], rho_now[1], rho_init[1])
                    } else {
                        target_rest[1]
                    },
                ];
                let corr_geom = [target_geom[0] - geom_shifts[0], target_geom[1] - geom_shifts[1]];
                geom_shifts = target_geom;
                for side in [1, 0] {
                    let shift = corr_geom[side];
                    let kind = c.kind(i + side);
                    let e = ends[side];
                    if !hybrid(kind) && !rolling(kind) {
                        continue;
                    }
                    let cw = c.cw(i + side, side == 0);
                    let (r, t) = radii[side];
                    let angle = if hybrid(kind) {
                        angle_shift(
                            path_theta(t, side), relative_turns[side], cw,
                            es[ids[side]][ent::RADIUS], half, shift, r,
                        )
                    } else if r.abs() > EPS {
                        shift / ((if cw { 1.0 } else { -1.0 }) * r)
                    } else {
                        0.0
                    };
                    rotate_entity(es, ids[side], e.normal, angle);
                    if angle.abs() > EPS {
                        ends[side].quat = qnorm(mul(axis_angle(norm(e.normal), angle), e.quat));
                    }
                }
            }
        }

        // Commit accepted geometric shifts into the spool history and apply exact material transfers.
        rest_shifts[0] = if is_end_spool[0] {
            c.spool_ends[0].apply_geom_delta(geom_shifts[0], rho_now[0], rho_init[0])
        } else {
            geom_shifts[0]
        };
        rest_shifts[1] = if is_end_spool[1] {
            -c.spool_ends[1].apply_geom_delta(-geom_shifts[1], rho_now[1], rho_init[1])
        } else {
            geom_shifts[1]
        };
        c.set_stored(i, c.stored(i) + rest_shifts[0]);
        let jo = c.jo(i);
        c.data[jo + seg::REST] -= rest_shifts[0];
        c.set_stored(i + 1, c.stored(i + 1) - rest_shifts[1]);
        c.data[jo + seg::REST] += rest_shifts[1];

        // Hybrid-knot geometric synchronization: compare knot-implied geometric drum occupancy
        // against `c.geom_stored(li)` (not unstretched rest length) and transfer any geometric
        // correction consistently through the spool model so geometry and material stay coupled.
        for side in 0..2 {
            let li = i + side;
            let lo = c.lo(li);
            let id = ids[side];
            if !hybrid(c.kind(li))
                || (side == 0 && i != 0)
                || (side == 1 && i + 1 != n_segs)
            {
                continue;
            }
            let knot = c.data[lo + link::KNOT_ANGLE];
            let base = es[id][ent::RADIUS];
            let (Some(point), Some(_)) = (points[side], ends[side].pos) else {
                continue;
            };
            if !knot.is_finite() || !base.is_finite() {
                continue;
            }
            let cur_geom = c.geom_stored(li);
            let theta = stored_theta(cur_geom, base, half).abs();
            let sign = if c.cw(li, side == 0) == (side == 0) {
                -1.0
            } else {
                1.0
            };
            let target = sign
                * unwrap(
                    sign * theta,
                    wrap(relative_angle(es, id, ends[side], point) - knot),
                );
            let target_geom = theta_stored(target, base, half);
            let delta_geom = target_geom - cur_geom;
            if target_geom.is_finite() && delta_geom.abs() > 1e-3 {
                if is_end_spool[side] {
                    let mut d_geom = delta_geom;
                    if clamp {
                        let d_rest_preview =
                            c.spool_ends[side].preview_rest_delta(d_geom, rho_now[side], rho_init[side]);
                        if c.data[jo + seg::REST] - d_rest_preview < 1e-6 {
                            let max_rest = c.data[jo + seg::REST] - 1e-6;
                            d_geom = c.spool_ends[side].geom_for_rest_delta(
                                max_rest,
                                rho_now[side],
                                rho_init[side],
                            );
                        }
                    }
                    let d_rest =
                        c.spool_ends[side].apply_geom_delta(d_geom, rho_now[side], rho_init[side]);
                    c.set_stored(li, c.stored(li) + d_rest);
                    c.data[jo + seg::REST] -= d_rest;
                } else {
                    c.set_stored(li, target_geom);
                    c.data[jo + seg::REST] -= delta_geom;
                }
            }
        }
        for (side, point) in points.iter().enumerate() {
            if let Some(p) = point {
                put_v(&mut c.data, jo + seg::POINT_A + side * 3, *p);
            }
        }
    }
}

pub(super) fn point_tangent(point: V, center: V, r: f64, n: V, cw: bool, first: bool) -> V {
    let b = basis(n);
    lift(
        circle_point(project(point, center, b), [0.0; 2], r, cw, first),
        center,
        b,
    )
}
pub(super) fn sphere_tangents(a: V, ra: f64, cwa: bool, b: V, rb: f64, cwb: bool, n: V) -> (V, V) {
    let basis = basis(n);
    let offset = dot(sub(b, a), basis.n);
    let (ta, tb) = circle_circle([0.0; 2], ra, cwa, project(b, a, basis), rb, cwb);
    (
        lift(ta, a, basis),
        add(lift(tb, a, basis), scale(basis.n, offset)),
    )
}
