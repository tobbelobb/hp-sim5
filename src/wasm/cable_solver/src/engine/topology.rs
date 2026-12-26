//! Transitions between wound and attached ends, and changes in the set of routed wheels.

use super::*;
use super::constraints::segment_tension;
use super::routing::{arc, endpoint, internal, point_tangent, relative_angle, sphere_tangents};
use super::spool::{spool_rho, stored_theta};

fn transition_threshold(c: &Cable) -> f64 {
    if c.data[path::HALF_WIDTH] > EPS {
        (0.25 * c.data[path::HALF_WIDTH]).max(1e-6)
    } else {
        1e-6
    }
}
pub(super) fn hybrid_states(c: &mut Cable, es: &mut [Entity], layering: bool, clamp: bool) {
    if c.count() == 0 {
        return;
    }
    let (k_r, strained, init_f) = c.spool_config();
    let spool_physics = k_r != 0.0 || strained;
    let cpl = c.data[path::COMPLIANCE_PER_LENGTH];
    for li in [0, c.count()] {
        let side = usize::from(li != 0);
        let i = if side == 0 { 0 } else { c.count() - 1 };
        let id = c.entity(i, side);
        let Some(center) = world_pos(es, id) else {
            continue;
        };
        let lo = c.lo(li);
        let jo = c.jo(i);
        let kind = c.kind(li);
        let geom = c.geom_stored(li);
        if kind == link_kind::HYBRID && geom < -transition_threshold(c) {
            let stored_rest = c.stored(li);
            c.data[lo + link::KIND] = f64::from(link_kind::HYBRID_ATTACHMENT);
            let r = c.radius(es, li, id, layering).0;
            let n = plane(es, id);
            c.data[jo + seg::REST] += stored_rest;
            c.set_stored(li, 0.0);
            if spool_physics {
                c.spool_ends[side].reset_empty();
            } else {
                c.spool_ends[side].clear_inactive();
            }
            if r.is_finite() && r > EPS {
                let a = -geom / r * (if c.data[lo + link::CW] != 0.0 { 1.0 } else { -1.0 });
                let point = add(rotate_axis(sub(c.point(i, side), center), n, a), center);
                put_v(&mut c.data, jo + seg::POINT_A + 3 * side, point);
            }
        } else if kind == link_kind::HYBRID_ATTACHMENT {
            let r = c.radius(es, li, id, layering).0;
            if !r.is_finite() || r <= EPS {
                continue;
            }
            let point = c.point(i, side);
            let other = c.point(i, 1 - side);
            if length(sub(point, other)) <= (2.0 * c.data[path::HALF_WIDTH] + 1e-6).max(1e-6) {
                continue;
            }
            let n = plane(es, id);
            let tcw = point_tangent(other, center, r, n, true, false);
            let tccw = point_tangent(other, center, r, n, false, false);
            let acw = arc(point, tcw, center, r, true, n, false);
            let accw = arc(point, tccw, center, r, false, n, false);
            let dcw = dot(sub(point, tcw), sub(point, tcw));
            let dccw = dot(sub(point, tccw), sub(point, tccw));
            let candidate = if accw > 0.0 && dccw < dcw {
                Some((true, tccw, accw))
            } else if acw > 0.0 && dcw < dccw {
                Some((false, tcw, acw))
            } else {
                None
            };
            if let Some((cw, p, geom_arc)) = candidate {
                if geom_arc <= transition_threshold(c) {
                    continue;
                }
                if spool_physics {
                    let force = segment_tension(c, i, es, layering);
                    let rho_now = spool_rho(r, k_r, cpl, strained, force);
                    let rho_init = spool_rho(r, k_r, cpl, strained, init_f);
                    c.spool_ends[side].sync_with_stored(c.stored(li), rho_init);
                    let d_geom = geom_arc - c.geom_stored(li);
                    let d_rest_preview =
                        c.spool_ends[side].preview_rest_delta(d_geom, rho_now, rho_init);
                    // Reject the rewrap cleanly if absorbing the tangent arc would violate the
                    // minimum free-span rest-length invariant, leaving link state and coil stack untouched.
                    if clamp && c.data[jo + seg::REST].is_finite() && c.data[jo + seg::REST] - d_rest_preview < 1e-6
                    {
                        continue;
                    }
                    c.data[lo + link::KIND] = f64::from(link_kind::HYBRID);
                    c.data[lo + link::CW] = f64::from(cw);
                    let d_rest = c.spool_ends[side].apply_geom_delta(d_geom, rho_now, rho_init);
                    c.data[jo + seg::REST] -= d_rest;
                    c.set_stored(li, c.stored(li) + d_rest);
                } else {
                    let d_rest = geom_arc - c.stored(li);
                    if clamp && c.data[jo + seg::REST].is_finite() && c.data[jo + seg::REST] - d_rest < 1e-6 {
                        continue;
                    }
                    c.data[lo + link::KIND] = f64::from(link_kind::HYBRID);
                    c.data[lo + link::CW] = f64::from(cw);
                    c.data[jo + seg::REST] -= d_rest;
                    c.set_stored(li, geom_arc);
                }
                put_v(&mut c.data, jo + seg::POINT_A + side * 3, p);
                if c.data[lo + link::KNOT_STATE] == 2.0 {
                    if es[id][ent::HYBRID_KNOT_COUNT] == 0.0 {
                        c.data[lo + link::KNOT_STATE] = 1.0;
                        es[id][ent::HYBRID_KNOT_COUNT] += 1.0;
                    } else {
                        c.data[lo + link::KNOT_ANGLE] = f64::NAN;
                        c.data[lo + link::KNOT_STATE] = 0.0;
                    }
                }
                if !c.data[lo + link::KNOT_ANGLE].is_finite() {
                    let e = endpoint(es, id, c.entity(i, 1 - side));
                    let half = if layering { c.data[path::HALF_WIDTH] } else { 0.0 };
                    let theta = stored_theta(c.geom_stored(li), es[id][ent::RADIUS], half).abs();
                    let sign = if c.cw(li, side == 0) == (side == 0) {
                        -1.0
                    } else {
                        1.0
                    };
                    c.data[lo + link::KNOT_ANGLE] = wrap(relative_angle(es, id, e, p) - sign * theta);
                    c.data[lo + link::KNOT_STATE] = 1.0;
                    es[id][ent::HYBRID_KNOT_COUNT] += 1.0;
                    es[id][ent::HAS_HYBRID_KNOT] = 1.0;
                }
            }
        }
    }
}
fn path_radius(
    c: &Cable,
    es: &[Entity],
    id: usize,
    preferred: Option<usize>,
    layering: bool,
) -> f64 {
    let mut r = es[id][ent::RADIUS];
    if !has(&es[id], RADIUS) || r <= EPS {
        return r;
    }
    if let Some(li) = preferred {
        r = r.max(c.radius(es, li, id, layering).0);
    }
    for li in 0..=c.count() {
        let match_id = if li == 0 {
            c.entity(0, 0) == id
        } else if li == c.count() {
            c.entity(li - 1, 1) == id
        } else {
            c.entity(li - 1, 1) == id && c.entity(li, 0) == id
        };
        if match_id {
            r = r.max(c.radius(es, li, id, layering).0);
        }
    }
    r
}
fn rebuild(c: &mut Cable, links: Vec<[f64; LINK]>, segments: Vec<[f64; SEGMENT]>) {
    c.data.truncate(HEADER);
    c.data[path::COUNT] = segments.len() as f64;
    for link in links {
        c.data.extend_from_slice(&link);
    }
    for segment in segments {
        c.data.extend_from_slice(&segment);
    }
}
fn records(c: &Cable) -> (Vec<[f64; LINK]>, Vec<[f64; SEGMENT]>) {
    (
        (0..=c.count())
            .map(|i| c.data[c.lo(i)..c.lo(i) + LINK].try_into().unwrap())
            .collect(),
        (0..c.count())
            .map(|i| c.data[c.jo(i)..c.jo(i) + SEGMENT].try_into().unwrap())
            .collect(),
    )
}
pub(super) fn merge(c: &mut Cable, es: &[Entity], layering: bool, version: &mut u32) {
    let mut rerun = true;
    while rerun {
        rerun = false;
        let mut i = 0;
        while i + 1 < c.count() {
            if c.kind(i + 1) != link_kind::ROLLING
                || c.stored(i + 1) >= 0.0
                || c.entity(i, 1) != c.entity(i + 1, 0)
                || (!layering && c.entity(i, 0) == c.entity(i + 1, 1))
            {
                i += 1;
                continue;
            }
            let a = c.entity(i, 0);
            let b = c.entity(i + 1, 1);
            let (Some(pa), Some(pb)) = (world_pos(es, a), world_pos(es, b)) else {
                i += 1;
                continue;
            };
            let ra = path_radius(c, es, a, Some(i), layering);
            let rb = path_radius(c, es, b, Some(i + 2), layering);
            let olda = c.point(i, 0);
            let oldb = c.point(i + 1, 1);
            let ka = c.kind(i);
            let kb = c.kind(i + 2);
            let cwa = c.cw(i, true);
            let cwb = c.data[c.lo(i + 2) + link::CW] != 0.0;
            let (mut ta, mut tb) = (olda, oldb);
            if rolling(ka) && rolling(kb) {
                (ta, tb) = sphere_tangents(pa, ra, cwa, pb, rb, cwb, plane(es, a));
            } else if rolling(ka) && attachment_kind(kb) {
                ta = point_tangent(oldb, pa, ra, plane(es, a), cwa, false);
            } else if attachment_kind(ka) && rolling(kb) {
                tb = point_tangent(olda, pb, rb, plane(es, b), cwb, true);
            }
            let sa = if rolling(ka) {
                arc(olda, ta, pa, ra, cwa, plane(es, a), false)
            } else {
                0.0
            };
            let sb = if rolling(kb) {
                arc(oldb, tb, pb, rb, cwb, plane(es, b), false)
            } else {
                0.0
            };
            let (mut links, mut joints) = records(c);
            joints[i][seg::REST] += joints[i + 1][seg::REST] + links[i + 1][link::STORED];
            joints[i][seg::ENTITY_B] = b as f64;
            links[i][link::STORED] += sa;
            joints[i][seg::REST] -= sa;
            links[i + 2][link::STORED] -= sb;
            joints[i][seg::REST] += sb;
            rerun = links[i][link::STORED] < 0.0 || links[i + 2][link::STORED] < 0.0;
            put_v(&mut joints[i], seg::POINT_A, ta);
            put_v(&mut joints[i], seg::POINT_B, tb);
            joints[i][seg::LAMBDA..seg::LEN].fill(0.0);
            c.reaction_valid.resize(c.count(), false);
            c.reaction_valid[i] = false;
            c.reaction_valid.remove(i + 1);
            joints.remove(i + 1);
            links.remove(i + 1);
            rebuild(c, links, joints);
            *version += 1;
            i += 1;
        }
    }
}
fn intersects(a: V, b: V, p: V, r: f64) -> bool {
    if length(sub(a, p)) <= r || length(sub(b, p)) <= r {
        return false;
    }
    let d = sub(b, a);
    let dl = dot(d, d);
    let mut t = dot(sub(p, a), d);
    if dl > EPS {
        t /= dl;
    }
    (0.0..=1.0).contains(&t) && length(sub(add(a, scale(d, t)), p)) <= r
}
pub(super) fn split(c: &mut Cable, es: &[Entity], layering: bool, next_id: &mut f64, version: &mut u32) {
    let mut i = 0;
    while i < c.count() {
        let pa = c.point(i, 0);
        let pb = c.point(i, 1);
        for (id, e) in es.iter().enumerate() {
            if !has(e, CABLE_LINK)
                || !has(e, RADIUS)
                || e[ent::HAS_POSITION] == 0.0
                || e[ent::MACHINE] != c.data[path::MACHINE]
                || id == c.entity(i, 0)
                || id == c.entity(i, 1)
            {
                continue;
            }
            let Some(center) = world_pos(es, id) else {
                continue;
            };
            let r = path_radius(c, es, id, None, layering);
            if !intersects(pa, pb, center, r) {
                continue;
            }
            let a = c.entity(i, 0);
            let b = c.entity(i, 1);
            let ka = c.kind(i);
            let kb = c.kind(i + 1);
            let (Some(ca), Some(cb)) = (world_pos(es, a), world_pos(es, b)) else {
                continue;
            };
            let ra = path_radius(c, es, a, Some(i), layering);
            let rb = path_radius(c, es, b, Some(i + 1), layering);
            let normal = plane(es, id);
            let cw = dot(cross(sub(pb, pa), sub(v(e, ent::PREV_ATTACHMENT_POSITION), pa)), normal) < 0.0;
            let cwa = c.cw(i, true);
            let cwb = c.data[c.lo(i + 1) + link::CW] != 0.0;
            let (ta, ts) = if rolling(ka) {
                sphere_tangents(ca, ra, cwa, center, r, cw, plane(es, a))
            } else if attachment_kind(ka) {
                (pa, point_tangent(pa, center, r, normal, cw, true))
            } else {
                continue;
            };
            let (st, tb) = if rolling(kb) {
                sphere_tangents(center, r, cw, cb, rb, cwb, plane(es, b))
            } else if attachment_kind(kb) {
                (point_tangent(pb, center, r, normal, cw, false), pb)
            } else {
                continue;
            };
            let sa = if rolling(ka) {
                arc(pa, ta, ca, ra, cwa, plane(es, a), false)
            } else {
                0.0
            };
            let sb = if rolling(kb) {
                arc(pb, tb, cb, rb, cwb, plane(es, b), false)
            } else {
                0.0
            };
            let s = arc(ts, st, center, r, cw, normal, false);
            if s <= 0.0 || s + EPS >= TAU * r {
                continue;
            }
            let da = length(sub(ta, ts));
            let db = length(sub(st, tb));
            let avail = c.rest(i) + sb - sa - s;
            if da + db > EPS && avail < EPS {
                continue;
            }
            let (mut links, mut joints) = records(c);
            let mut new = [0.0; SEGMENT];
            new[seg::ID] = *next_id;
            *next_id += 1.0;
            new[seg::ENTITY_A] = id as f64;
            new[seg::ENTITY_B] = b as f64;
            new[seg::REST] = if da + db > EPS {
                avail * db / (da + db)
            } else {
                0.0
            };
            put_v(&mut new, seg::POINT_A, st);
            put_v(&mut new, seg::POINT_B, tb);
            joints[i][seg::ENTITY_B] = id as f64;
            joints[i][seg::REST] = if da + db > EPS {
                avail * da / (da + db)
            } else {
                0.0
            };
            put_v(&mut joints[i], seg::POINT_A, ta);
            put_v(&mut joints[i], seg::POINT_B, ts);
            joints[i][seg::LAMBDA..seg::LEN].fill(0.0);
            links[i][link::STORED] += sa;
            links[i + 1][link::STORED] -= sb;
            let mut wheel = [0.0; LINK];
            wheel[link::KIND] = f64::from(link_kind::ROLLING);
            wheel[link::CW] = f64::from(cw);
            wheel[link::STORED] = s;
            wheel[link::KNOT_ANGLE] = f64::NAN;
            links.insert(i + 1, wheel);
            c.reaction_valid.resize(c.count(), false);
            c.reaction_valid[i] = false;
            c.reaction_valid.insert(i + 1, false);
            joints.insert(i + 1, new);
            rebuild(c, links, joints);
            *version += 1;
        }
        i += 1;
    }
}

pub(super) fn candidate(e: &Entity) -> bool {
    has(e, LOCAL_AXIS) && e[ent::HAS_ORIENTATION] != 0.0 && e[ent::SPINS] != 0.0
}
pub(super) fn mapped_id(es: &[Entity], id: usize, other: usize) -> usize {
    if es[id][ent::PARENT] >= 0.0 && !internal(es, id, other) {
        es[id][ent::PARENT] as usize
    } else {
        id
    }
}
