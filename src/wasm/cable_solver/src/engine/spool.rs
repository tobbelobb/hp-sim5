//! Drum frames, rope storage, layered winding and frozen payout predictions.

use super::*;
use super::constraints::segment_tension;

pub(super) fn spool_axis(e: &Entity, orientation: Q) -> V {
    let local = if dot(v(e, ent::SPOOL_AXIS_LOCAL), v(e, ent::SPOOL_AXIS_LOCAL)) > 1e-12 {
        norm(v(e, ent::SPOOL_AXIS_LOCAL))
    } else {
        Z
    };
    let axis = rotate(orientation, local);
    if dot(axis, axis) > 1e-12 {
        norm(axis)
    } else {
        local
    }
}
pub(super) fn spool_angle(reference: Q, orientation: Q, axis: V) -> f64 {
    let relative = qnorm(mul(qnorm(conj(qnorm(reference))), qnorm(orientation)));
    twist(relative, axis, 1e-12)
}
pub(super) fn spool_compose(reference: Q, axis: V, angle: f64) -> Q {
    qnorm(mul(
        qnorm(reference),
        qnorm(mul(IDENTITY, axis_angle(norm(axis), angle))),
    ))
}
pub(super) fn spool_frame(es: &[Entity], id: usize) -> (Q, Q, Q) {
    let e = &es[id];
    if e[ent::PARENT] >= 0.0 && es[e[ent::PARENT] as usize][ent::HAS_ORIENTATION] != 0.0 {
        let body = q(&es[e[ent::PARENT] as usize], ent::ORIENTATION);
        let reference = qnorm(mul(qnorm(conj(body)), q(e, ent::SPOOL_REFERENCE_ORIENTATION)));
        (qnorm(mul(body, q(e, ent::LOCAL_ORIENTATION))), reference, q(e, ent::LOCAL_ORIENTATION))
    } else {
        (q(e, ent::ORIENTATION), q(e, ent::SPOOL_REFERENCE_ORIENTATION), q(e, ent::ORIENTATION))
    }
}

/// Maximum coalesced coil entries retained per spool end (bounded memory).
pub(super) const MAX_SPOOL_COILS: usize = 256;
/// Adjacent wound segments whose rest-per-geometric ratio differs by at most this
/// tolerance are coalesced by summing `(geom, rest)`, conserving both exactly.
const SPOOL_COIL_MERGE_TOL: f64 = 1e-6;

/// Coiled rope history on one spool end (`end = 0` for link `0`, `end = 1` for link `count`).
///
/// Invariants when `initialized` is true:
/// - `geom_stored == base_geom + sum(coils.geom_arc)` is the nominal geometric drum arc
///   occupied by wound rope (used for layering radius/theta, hybrid transitions, and knot checks).
/// - `c.stored(li) == base_rest + sum(coils.rest_len)` is the unstretched material length stored
///   on the drum (so `sum(rest) + sum(stored) == totalRestLength` holds at every step).
/// - `(base_geom, base_rest)` stores pre-wound rope from initialization (explicitly wound at
///   `init_storage_tension`, defaulting to 0 N = unstretched).
/// - `coils` is a LIFO stack of `(geom_arc, rest_len)` for rope wound during simulation,
///   with `geom_arc > 0` and `rest_len > 0`.
#[derive(Clone, Default)]
pub(super) struct SpoolEnd {
    pub(super) initialized: bool,
    pub(super) geom_stored: f64,
    pub(super) base_geom: f64,
    pub(super) base_rest: f64,
    pub(super) coils: Vec<(f64, f64)>,
}

impl SpoolEnd {
    pub(super) fn copy_from(&mut self, src: &Self) {
        self.coils.clone_from(&src.coils);
        *self = Self {
            coils: std::mem::take(&mut self.coils),
            ..*src
        };
    }

    fn reset_from_stored(&mut self, stored_rest: f64, rho_init: f64) {
        let rho = if rho_init.is_finite() && rho_init > EPS {
            rho_init
        } else {
            1.0
        };
        self.initialized = true;
        self.base_rest = stored_rest;
        self.base_geom = stored_rest / rho;
        self.geom_stored = self.base_geom;
        self.coils.clear();
    }
    pub(super) fn reset_empty(&mut self) {
        self.initialized = true;
        self.geom_stored = 0.0;
        self.base_geom = 0.0;
        self.base_rest = 0.0;
        self.coils.clear();
    }
    pub(super) fn clear_inactive(&mut self) {
        self.initialized = false;
        self.geom_stored = 0.0;
        self.base_geom = 0.0;
        self.base_rest = 0.0;
        self.coils.clear();
    }
    fn total_rest(&self) -> f64 {
        self.base_rest + self.coils.iter().map(|c| c.1).sum::<f64>()
    }
    fn total_geom(&self) -> f64 {
        self.base_geom + self.coils.iter().map(|c| c.0).sum::<f64>()
    }
    pub(super) fn sync_with_stored(&mut self, stored_rest: f64, rho_init: f64) {
        if !self.initialized || (stored_rest - self.total_rest()).abs() > 1e-7 {
            self.reset_from_stored(stored_rest, rho_init);
        } else {
            self.geom_stored = self.total_geom();
        }
    }
    /// Pure preview of the rest-length delta produced by nominal geometric arc transfer `d_geom`
    /// (`> 0` winding onto spool, `< 0` unwinding off spool). Does not mutate the stack.
    pub(super) fn preview_rest_delta(&self, d_geom: f64, rho_now: f64, rho_init: f64) -> f64 {
        if d_geom > EPS {
            let mut rem = d_geom;
            let mut rest = 0.0;
            if self.geom_stored < 0.0 {
                let recover = rem.min(-self.geom_stored);
                rest += recover * rho_init;
                rem -= recover;
            }
            rest + rem * rho_now
        } else if d_geom < -EPS {
            let mut need = -d_geom;
            let mut paid = 0.0;
            for &(g, r) in self.coils.iter().rev() {
                if need <= EPS {
                    break;
                }
                if need >= g - EPS {
                    paid += r;
                    need = (need - g).max(0.0);
                } else {
                    paid += r * (need / g);
                    need = 0.0;
                }
            }
            if need > EPS && self.base_geom > EPS {
                if need >= self.base_geom - EPS {
                    paid += self.base_rest;
                    need = (need - self.base_geom).max(0.0);
                } else {
                    paid += self.base_rest * (need / self.base_geom);
                    need = 0.0;
                }
            }
            if need > EPS {
                paid += need * rho_init;
            }
            -paid
        } else {
            0.0
        }
    }
    /// Exact inverse of `preview_rest_delta`: returns the nominal geometric arc transfer `d_geom`
    /// that yields rest-length delta `target_d_rest`. Does not mutate the stack.
    pub(super) fn geom_for_rest_delta(&self, target_d_rest: f64, rho_now: f64, rho_init: f64) -> f64 {
        let r_now = rho_now.max(EPS);
        let r_init = rho_init.max(EPS);
        if target_d_rest > EPS {
            let mut rem_r = target_d_rest;
            let mut geom = 0.0;
            if self.geom_stored < 0.0 {
                let neg_r = (-self.geom_stored) * r_init;
                if rem_r >= neg_r {
                    geom += -self.geom_stored;
                    rem_r -= neg_r;
                } else {
                    return rem_r / r_init;
                }
            }
            geom + rem_r / r_now
        } else if target_d_rest < -EPS {
            let mut need_r = -target_d_rest;
            let mut geom = 0.0;
            for &(g, r) in self.coils.iter().rev() {
                if need_r <= EPS {
                    break;
                }
                if need_r >= r - EPS {
                    geom += g;
                    need_r = (need_r - r).max(0.0);
                } else {
                    geom += g * (need_r / r);
                    need_r = 0.0;
                }
            }
            if need_r > EPS && self.base_rest > EPS && self.base_geom > EPS {
                if need_r >= self.base_rest - EPS {
                    geom += self.base_geom;
                    need_r = (need_r - self.base_rest).max(0.0);
                } else {
                    geom += self.base_geom * (need_r / self.base_rest);
                    need_r = 0.0;
                }
            }
            if need_r > EPS {
                geom += need_r / r_init;
            }
            -geom
        } else {
            0.0
        }
    }
    /// Commit nominal geometric arc transfer `d_geom` and return the exact rest-length delta.
    pub(super) fn apply_geom_delta(&mut self, d_geom: f64, rho_now: f64, rho_init: f64) -> f64 {
        let d_rest = if d_geom > EPS {
            let mut rem = d_geom;
            let mut rest = 0.0;
            if self.base_geom < 0.0 && self.coils.is_empty() {
                let recover = rem.min(-self.base_geom);
                let dr = recover * rho_init;
                self.base_geom += recover;
                self.base_rest += dr;
                if self.base_geom.abs() <= EPS {
                    self.base_geom = 0.0;
                    self.base_rest = 0.0;
                }
                rest += dr;
                rem -= recover;
            }
            if rem > EPS {
                let dr = rem * rho_now;
                if let Some(top) = self.coils.last_mut() {
                    if (top.1 / top.0 - rho_now).abs() <= SPOOL_COIL_MERGE_TOL {
                        // Material-preserving coalescing: exact sum of both geom and rest.
                        top.0 += rem;
                        top.1 += dr;
                    } else {
                        self.coils.push((rem, dr));
                    }
                } else {
                    self.coils.push((rem, dr));
                }
                if self.coils.len() > MAX_SPOOL_COILS {
                    let mut best = 0;
                    let mut best_diff = f64::INFINITY;
                    for k in 0..self.coils.len() - 1 {
                        let diff = (self.coils[k].1 / self.coils[k].0
                            - self.coils[k + 1].1 / self.coils[k + 1].0)
                            .abs();
                        if diff < best_diff {
                            best_diff = diff;
                            best = k;
                        }
                    }
                    let next = self.coils.remove(best + 1);
                    self.coils[best].0 += next.0;
                    self.coils[best].1 += next.1;
                }
                rest += dr;
            }
            rest
        } else if d_geom < -EPS {
            let mut need = -d_geom;
            let mut paid = 0.0;
            while need > EPS {
                let Some(top) = self.coils.last_mut() else {
                    break;
                };
                if need >= top.0 - EPS {
                    let (g, r) = self.coils.pop().unwrap();
                    paid += r;
                    need = (need - g).max(0.0);
                } else {
                    let dr = top.1 * (need / top.0);
                    top.0 -= need;
                    top.1 -= dr;
                    paid += dr;
                    need = 0.0;
                }
            }
            if need > EPS && self.base_geom > EPS {
                if need >= self.base_geom - EPS {
                    paid += self.base_rest;
                    need = (need - self.base_geom).max(0.0);
                    self.base_geom = 0.0;
                    self.base_rest = 0.0;
                } else {
                    let dr = self.base_rest * (need / self.base_geom);
                    self.base_geom -= need;
                    self.base_rest -= dr;
                    paid += dr;
                    need = 0.0;
                }
            }
            if need > EPS {
                let dr = need * rho_init;
                self.base_geom -= need;
                self.base_rest -= dr;
                paid += dr;
            }
            -paid
        } else {
            0.0
        };
        self.geom_stored = self.total_geom();
        d_rest
    }
}

pub(super) fn spool_rho(radius: f64, k_r: f64, cpl: f64, strained: bool, tension: f64) -> f64 {
    let f = tension.max(0.0);
    let r_scale = if k_r.is_finite() && k_r != 0.0 && radius > EPS {
        ((radius - k_r * f) / radius).max(0.5)
    } else {
        1.0
    };
    let strain_scale = if strained && cpl.is_finite() && cpl > EPS {
        1.0 / (1.0 + f * cpl)
    } else {
        1.0
    };
    r_scale * strain_scale
}

impl Cable {
    pub(super) fn spool_config(&self) -> (f64, bool, f64) {
        let elastic = self.data[path::COMPLIANCE_PER_LENGTH].is_finite() && self.data[path::COMPLIANCE_PER_LENGTH] > EPS;
        let k_r = self.radial_flattening.unwrap_or(0.0);
        let strained = self.strained_spool.unwrap_or(elastic);
        let init_f = if self.init_storage_tension.is_finite() && self.init_storage_tension > 0.0 {
            self.init_storage_tension
        } else {
            0.0
        };
        (k_r, strained, init_f)
    }
    pub(super) fn geom_stored(&self, i: usize) -> f64 {
        if i == 0 && self.spool_ends[0].initialized {
            self.spool_ends[0].geom_stored
        } else if i == self.count() && self.spool_ends[1].initialized {
            self.spool_ends[1].geom_stored
        } else {
            self.stored(i)
        }
    }
    pub(super) fn radius(&self, es: &[Entity], i: usize, id: usize, layering: bool) -> (f64, f64) {
        let e = &es[id];
        let base = if has(e, RADIUS) { e[ent::RADIUS] } else { f64::NAN };
        let half = if layering { self.data[path::HALF_WIDTH] } else { 0.0 };
        if half <= EPS || !base.is_finite() {
            return (base, 0.0);
        }
        let effective = base + half;
        let geom = self.geom_stored(i);
        if (i == 0 || i == self.count()) && hybrid(self.kind(i)) && geom > EPS {
            let (r, t) = stored_radius(geom.max(0.0), base, half);
            (effective.max(r), t)
        } else {
            (effective, 0.0)
        }
    }
}

// Identical layer/ramp mechanics to the JS reference, with bounded layers.
fn layer(base: f64, half: f64, n: usize) -> (f64, f64, f64, f64, f64) {
    let r = base + half + 2.0 * half * n as f64;
    let ramp = (base.max(0.0) * (PI / 30.0) / (r + half)).clamp(0.0, TAU);
    let phi = TAU - ramp;
    let lc = r * phi;
    (r, ramp, phi, lc, lc + ramp * (r + half))
}
pub(super) fn theta_stored(theta: f64, base: f64, half: f64) -> f64 {
    if !theta.is_finite() || theta.abs() <= EPS {
        return 0.0;
    }
    if theta < 0.0 {
        return -theta_stored(-theta, base, half);
    }
    if base + half <= EPS || 2.0 * half <= EPS {
        return base.max(0.0) * theta;
    }
    let mut theta = theta;
    let mut stored = 0.0;
    let mut n = 0;
    while theta > TAU + EPS && n < 2048 {
        stored += layer(base, half, n).4;
        theta -= TAU;
        n += 1;
    }
    if n >= 2048 {
        return stored + (base + half + 2.0 * half * 2048.0) * theta;
    }
    let (r, ramp, phi, lc, _) = layer(base, half, n);
    let theta = theta.clamp(0.0, TAU);
    stored
        + if ramp <= EPS || theta <= phi + EPS {
            r * phi.min(theta)
        } else {
            let x = theta - phi;
            lc + r * x + (2.0 * half / (2.0 * ramp)) * x * x
        }
}
fn stored_radius(stored: f64, base: f64, half: f64) -> (f64, f64) {
    if base + half <= EPS || 2.0 * half <= EPS {
        let r = base.max(0.0);
        return (r, if r > EPS { stored.max(0.0) / r } else { 0.0 });
    }
    let mut s = stored.max(0.0);
    let mut theta = 0.0;
    for n in 0..2048 {
        let (r, ramp, phi, lc, lw) = layer(base, half, n);
        if s > lw + EPS {
            s -= lw;
            theta += TAU;
            continue;
        }
        if s <= lc + EPS || ramp <= EPS {
            return (r, theta + phi.min(s / r));
        }
        let a = 2.0 * half / (2.0 * ramp);
        let x = ((-r + (r * r + 4.0 * a * (s - lc).max(0.0)).max(0.0).sqrt()) / (2.0 * a))
            .clamp(0.0, ramp);
        return (r + 2.0 * half * (x / ramp), theta + phi + x);
    }
    (base + half + 2.0 * half * 2048.0, theta)
}
pub(super) fn stored_theta(s: f64, base: f64, half: f64) -> f64 {
    if !s.is_finite() || s.abs() <= EPS {
        0.0
    } else if s < 0.0 {
        -stored_radius(-s, base, half).1
    } else {
        stored_radius(s, base, half).1
    }
}
// A positive path shift winds the first drum and unwinds the last.
// Both storage transforms are odd, so sign the angle in path coordinates.
pub(super) fn path_theta(theta: f64, side: usize) -> f64 {
    if side == 0 { theta } else { -theta }
}
pub(super) fn stored_delta(theta: f64, delta: f64, cw: bool, base: f64, half: f64, radius: f64) -> f64 {
    let d = if cw { delta } else { -delta };
    if !d.is_finite() || d.abs() <= EPS {
        return 0.0;
    }
    if half > EPS && base.is_finite() {
        theta_stored(theta + d, base, half) - theta_stored(theta, base, half)
    } else {
        d * radius
    }
}
pub(super) fn angle_shift(
    theta: f64,
    delta: f64,
    cw: bool,
    base: f64,
    half: f64,
    shift: f64,
    radius: f64,
) -> f64 {
    if !shift.is_finite() || shift.abs() <= EPS {
        return 0.0;
    }
    let sign = if cw { 1.0 } else { -1.0 };
    if half > EPS && base.is_finite() {
        let target = theta_stored(theta + sign * delta, base, half) + shift;
        (stored_theta(target, base, half) - theta) / sign - delta
    } else if radius.abs() > EPS {
        shift / (sign * radius)
    } else {
        0.0
    }
}

pub(super) fn project_spool(e: &mut Entity) {
    // Project the relative quaternion onto the shaft's twist directly.
    let reference = qnorm(q(e, ent::SPOOL_REFERENCE_ORIENTATION));
    let relative = qnorm(mul(conj(reference), q(e, ent::ORIENTATION)));
    let axis = norm(v(e, ent::SPOOL_AXIS_LOCAL));
    let parallel = scale(axis, dot(v(&relative, 0), axis));
    let twist = [parallel[0], parallel[1], parallel[2], relative[3]];
    let orient = if twist.iter().map(|x| x * x).sum::<f64>() <= 1e-12 {
        reference
    } else {
        let mut unit = qnorm(twist);
        if unit[3] < 0.0 {
            unit = unit.map(|x| -x);
        }
        qnorm(mul(reference, unit))
    };
    put_q(e, ent::ORIENTATION, orient);
    if has(e, OMEGA) {
        let axis = spool_axis(e, orient);
        let omega = scale(axis, dot(v(e, ent::ANGULAR_VELOCITY), axis));
        put_v(e, ent::ANGULAR_VELOCITY, omega);
    }
}

pub(super) fn sync_cable_spools(c: &mut Cable, es: &[Entity], layering: bool) {
    let (k_r, strained, init_f) = c.spool_config();
    let active = k_r != 0.0 || strained;
    if !active || c.count() == 0 {
        for end in &mut c.spool_ends {
            end.clear_inactive();
        }
        return;
    }
    let cpl = c.data[path::COMPLIANCE_PER_LENGTH];
    let n = c.count();
    for (side, li) in [(0usize, 0usize), (1usize, n)] {
        if !hybrid(c.kind(li)) {
            c.spool_ends[side].clear_inactive();
            continue;
        }
        let seg_i = if side == 0 { 0 } else { n - 1 };
        let id = c.entity(seg_i, side);
        let base_r = c.radius(es, li, id, layering).0;
        let rho_init = spool_rho(base_r, k_r, cpl, strained, init_f);
        let stored_rest = c.stored(li);
        c.spool_ends[side].sync_with_stored(stored_rest, rho_init);
    }
}

impl PhysicsWorld {
    /// Configure per-cable spool constitutive parameters:
    /// - `radial_flattening`: drum running-radius contraction per unit tension (m/N, >= 0).
    /// - `strained_spool`: store coiled rope strained at its winding tension with LIFO memory.
    /// - `init_storage_tension`: explicit tension (N, >= 0) at which pre-wound stored rope was wound.
    ///
    /// Runtime parameter-change semantics:
    /// - Spool parameters are intended to be configured at initialization or between experiments.
    /// - Changing `radial_flattening`, `strained_spool` (while keeping spool physics enabled), or
    ///   cable stiffness mid-run preserves already-wound `(geom, rest)` coil records and applies
    ///   the updated parameters to subsequent winding and current flattening.
    /// - Disabling spool physics (`radial_flattening == 0 && !strained_spool`) clears the internal
    ///   LIFO history; re-enabling later reconstructs from `c.stored(li)` using `init_storage_tension`.
    /// - Changing `init_storage_tension` affects only uninitialized spool ends or future external-edit
    ///   resyncs; it does not retroactively rewrite already-initialized coil history.
    pub fn set_cable_spool_params(
        &mut self,
        index: usize,
        radial_flattening: f64,
        strained_spool: bool,
        init_storage_tension: f64,
    ) {
        let kr = if radial_flattening.is_finite() {
            radial_flattening.max(0.0)
        } else {
            0.0
        };
        self.set_cable_spool_params_raw(
            index,
            kr,
            if strained_spool { 1.0 } else { 0.0 },
            init_storage_tension,
        );
    }
    /// C-ABI / JS helper for per-cable spool parameters.
    /// Negative or non-finite `radial_flattening` / `strained_mode` inherits the solver default. Zero explicitly disables the corresponding effect.
    pub fn set_cable_spool_params_raw(
        &mut self,
        index: usize,
        radial_flattening: f64,
        strained_mode: f64,
        init_storage_tension: f64,
    ) {
        if let Some(c) = self.cables.get_mut(index) {
            c.radial_flattening = if radial_flattening.is_finite() && radial_flattening >= 0.0 {
                Some(radial_flattening)
            } else {
                None
            };
            c.strained_spool = if !strained_mode.is_finite() || strained_mode < 0.0 {
                None
            } else {
                Some(strained_mode != 0.0)
            };
            c.init_storage_tension = if init_storage_tension.is_finite() {
                init_storage_tension.max(0.0)
            } else {
                0.0
            };
        }
    }

    /// Geometric nominal drum arc occupied on spool end `side` (0 = link 0, 1 = link `count`).
    pub fn spool_geom_stored(&self, index: usize, side: usize) -> f64 {
        let Some(c) = self.cables.get(index) else {
            return f64::NAN;
        };
        let li = if side == 0 { 0 } else { c.count() };
        c.geom_stored(li)
    }
    /// Authoritative pure prediction of stored unstretched material length on spool end `side`
    /// after rotating the endpoint motor by `delta_angle` around its spool axis.
    /// Matches `update_attachments` kinematics (`c.cw(li, side == 0)` and `geom_stored` layering)
    /// and previews material transfer through the active LIFO coil stack without mutating state.
    pub fn predict_spool_stored_after_rotation(
        &self,
        index: usize,
        side: usize,
        delta_angle: f64,
        layering: bool,
    ) -> f64 {
        let Some(c) = self.cables.get(index) else {
            return f64::NAN;
        };
        let n = c.count();
        if n == 0 || side > 1 {
            return f64::NAN;
        }
        let li = if side == 0 { 0 } else { n };
        let seg_i = if side == 0 { 0 } else { n - 1 };
        let id = c.entity(seg_i, side);
        let stored_rest = c.stored(li);
        if !delta_angle.is_finite() || delta_angle.abs() <= EPS {
            return stored_rest;
        }
        let e = &self.entities[id];
        let base = if has(e, RADIUS) && e[ent::RADIUS].is_finite() {
            e[ent::RADIUS]
        } else {
            0.0
        };
        let half = if layering { c.data[path::HALF_WIDTH] } else { 0.0 };
        // Convert motor rotation about `spool.axisLocal` into rotation about the cable plane normal.
        let axis_sign = if has(e, SPOOL) && has(e, LOCAL_AXIS) {
            let d = dot(v(e, ent::SPOOL_AXIS_LOCAL), v(e, ent::CABLE_PLANE_NORMAL_LOCAL));
            if d < -EPS { -1.0 } else { 1.0 }
        } else {
            1.0
        };
        let plane_delta = axis_sign * delta_angle;
        let cw_eff = c.cw(li, side == 0);
        let (k_r, strained, init_f) = c.spool_config();
        let spool_physics = k_r != 0.0 || strained;
        let geom_now = if spool_physics && c.spool_ends[side].initialized {
            c.spool_ends[side].geom_stored
        } else if spool_physics {
            let r_init = c.radius(&self.entities, li, id, layering).0;
            let rho_init = spool_rho(r_init, k_r, c.data[path::COMPLIANCE_PER_LENGTH], strained, init_f);
            if rho_init > EPS { stored_rest / rho_init } else { stored_rest }
        } else {
            stored_rest
        };
        let shift = if c.kind(li) != link_kind::HYBRID {
            (if cw_eff { 1.0 } else { -1.0 }) * plane_delta * (base + half)
        } else {
            let theta = stored_theta(geom_now, base, half);
            stored_delta(path_theta(theta, side), plane_delta, cw_eff, base, half, base + half)
        };
        // In `update_attachments`, link 0 adds `shift` to stored while link `n` subtracts `shift`.
        let d_geom = if side == 0 { shift } else { -shift };
        if !spool_physics || !hybrid(c.kind(li)) {
            return stored_rest + d_geom;
        }
        let r_now = if half > EPS && base.is_finite() && geom_now > EPS {
            (base + half).max(stored_radius(geom_now, base, half).0)
        } else {
            base + half
        };
        let force = segment_tension(c, seg_i, &self.entities, layering);
        let rho_now = spool_rho(r_now, k_r, c.data[path::COMPLIANCE_PER_LENGTH], strained, force);
        let rho_init = spool_rho(r_now, k_r, c.data[path::COMPLIANCE_PER_LENGTH], strained, init_f);
        let d_rest = if c.spool_ends[side].initialized {
            c.spool_ends[side].preview_rest_delta(d_geom, rho_now, rho_init)
        } else {
            let mut tmp = SpoolEnd::default();
            tmp.reset_from_stored(stored_rest, rho_init);
            tmp.preview_rest_delta(d_geom, rho_now, rho_init)
        };
        stored_rest + d_rest
    }
    /// Number of coalesced coil entries currently in the LIFO stack of spool end `side`.
    pub fn spool_coil_count(&self, index: usize, side: usize) -> usize {
        self.cables[index].spool_ends[side.min(1)].coils.len()
    }
}
