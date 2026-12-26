//! Rigid body integration, inertia and mounted components.

use super::*;
use super::spool::project_spool;

impl PhysicsWorld {
    pub(super) fn sync_shared(&mut self, source: Option<usize>) {
        for owners in &self.shared {
            let selected =
                source.and_then(|p| owners.iter().rev().find(|(owner, _)| *owner == p).copied());
            let (p, i) = match selected {
                Some(owner) => owner,
                None if source.is_none() => *owners.last().unwrap(),
                _ => continue,
            };
            let o = self.cables[p].jo(i);
            let state: [f64; SEGMENT] = self.cables[p].data[o..o + SEGMENT].try_into().unwrap();
            for &(p, i) in owners {
                let o = self.cables[p].jo(i);
                self.cables[p].data[o..o + SEGMENT].copy_from_slice(&state);
            }
        }
    }
    pub(super) fn previous(&mut self) {
        for e in &mut self.entities {
            if e[ent::HAS_POSITION] != 0.0 && e[ent::HAS_PREV_POSITION] != 0.0 {
                let a = v(e, ent::POSITION);
                put_v(e, ent::PREV_POSITION, a);
            }
            if e[ent::HAS_ORIENTATION] != 0.0 && e[ent::HAS_PREV_ORIENTATION] != 0.0 {
                let a = q(e, ent::ORIENTATION);
                put_q(e, ent::PREV_ORIENTATION, a);
            }
        }
    }
    pub(super) fn integrate(&mut self, dt: f64) -> Result<Vec<(usize, Q)>, StepError> {
        let mut free = Vec::new();
        let gravity = v(&self.options, opt::GRAVITY);
        let frames: Vec<Q> = self
            .entities
            .iter()
            .map(|e| if e[ent::HAS_PREV_ORIENTATION] != 0.0 { q(e, ent::PREV_ORIENTATION) } else { q(e, ent::ORIENTATION) })
            .collect();
        for (id, e) in self.entities.iter_mut().enumerate() {
            if e[ent::PARENT] < 0.0 {
                if has(e, VEL | GRAVITY) && has(e, VEL) && has(e, GRAVITY) {
                    let vel = add(v(e, ent::VELOCITY), scale(gravity, dt));
                    put_v(e, ent::VELOCITY, vel);
                }
                if e[ent::HAS_POSITION] != 0.0 && has(e, VEL) {
                    let pos = add(v(e, ent::POSITION), scale(v(e, ent::VELOCITY), dt));
                    put_v(e, ent::POSITION, pos);
                }
            }
            if e[ent::HAS_ORIENTATION] == 0.0 || !has(e, OMEGA) {
                continue;
            }
            if e[ent::PARENT] >= 0.0 && has(e, SPOOL) {
                if !has(e, MOTOR) {
                    let omega = rotate(qnorm(conj(frames[e[ent::PARENT] as usize])), v(e, ent::ANGULAR_VELOCITY));
                    let speed = length(omega);
                    if speed > 1e-12 {
                        let old = q(e, ent::LOCAL_ORIENTATION);
                        let local =
                            qnorm(mul(axis_angle(scale(omega, 1.0 / speed), speed * dt), old));
                        let raw = qnorm(mul(mul(q(e, ent::ORIENTATION), qnorm(conj(old))), local));
                        put_q(e, ent::LOCAL_ORIENTATION, local);
                        put_q(e, ent::ORIENTATION, raw);
                    }
                }
                continue;
            }
            let omega = v(e, ent::ANGULAR_VELOCITY);
            let speed = length(omega);
            if speed > 1e-12 {
                if e[ent::PARENT] < 0.0 && has(e, BODY) && has(e, INERTIA) && !has(e, SPOOL)
                    && [0, 4, 8].iter().all(|i| e[ent::INV_INERTIA + i] > 0.0)
                {
                    let orientation = free_rotation(e, omega, dt)?;
                    put_q(e, ent::ORIENTATION, orientation);
                    free.push((id, orientation));
                    continue;
                }
                let a = qnorm(mul(
                    axis_angle(scale(omega, 1.0 / speed), speed * dt),
                    q(e, ent::ORIENTATION),
                ));
                put_q(e, ent::ORIENTATION, a);
            }
        }
        Ok(free)
    }
    pub(super) fn sync_bodies(&mut self, mounted_only: bool) {
        for e in &mut self.entities {
            if !mounted_only && has(e, SPOOL) && e[ent::PARENT] < 0.0 && e[ent::HAS_ORIENTATION] != 0.0 {
                project_spool(e);
            }
        }
        for body in 0..self.entities.len() {
            if !has(&self.entities[body], BODY)
                || self.entities[body][ent::HAS_POSITION] == 0.0
                || self.entities[body][ent::HAS_ORIENTATION] == 0.0
                || self.children[body].is_empty()
                || (mounted_only
                    && !self.children[body]
                        .iter()
                        .any(|&id| has(&self.entities[id], SPOOL)))
            {
                continue;
            }
            let current = qnorm(q(&self.entities[body], ent::ORIENTATION));
            let previous = qnorm(q(&self.entities[body], ent::BODY_SYNCED_ORIENTATION));
            let delta = qnorm(mul(current, qnorm(conj(previous))));
            for &id in &self.children[body] {
                if self.entities[id][ent::HAS_ORIENTATION] != 0.0 {
                    let e = &mut self.entities[id];
                    let orient = qnorm(mul(delta, q(e, ent::ORIENTATION)));
                    put_q(e, ent::ORIENTATION, orient);
                    if has(e, SPOOL) {
                        let reference = qnorm(mul(delta, q(e, ent::SPOOL_REFERENCE_ORIENTATION)));
                        put_q(e, ent::SPOOL_REFERENCE_ORIENTATION, reference);
                    }
                    update_local(&mut self.entities, id);
                    let orient = qnorm(mul(current, q(&self.entities[id], ent::LOCAL_ORIENTATION)));
                    put_q(&mut self.entities[id], ent::ORIENTATION, orient);
                    if has(&self.entities[id], SPOOL) {
                        project_spool(&mut self.entities[id]);
                        update_local(&mut self.entities, id);
                    }
                }
                let (e, b) = (&self.entities[id], &self.entities[body]);
                let offset = rotate(current, v(e, ent::LOCAL_POSITION));
                let pos = (e[ent::HAS_POSITION] != 0.0).then(|| add(v(b, ent::POSITION), offset));
                let vel = has(e, VEL).then(|| {
                    let vel = if has(b, VEL) { v(b, ent::VELOCITY) } else { [0.0; 3] };
                    if has(b, OMEGA) {
                        add(vel, cross(v(b, ent::ANGULAR_VELOCITY), offset))
                    } else {
                        vel
                    }
                });
                if let Some(pos) = pos {
                    put_v(&mut self.entities[id], ent::POSITION, pos);
                }
                if let Some(vel) = vel {
                    put_v(&mut self.entities[id], ent::VELOCITY, vel);
                }
            }
            let pos = v(&self.entities[body], ent::POSITION);
            put_v(&mut self.entities[body], ent::BODY_SYNCED_POSITION, pos);
            put_q(&mut self.entities[body], ent::BODY_SYNCED_ORIENTATION, current);
        }
    }
    pub(super) fn cache(&mut self) {
        for id in 0..self.entities.len() {
            if !has(&self.entities[id], CABLE_LINK) || self.entities[id][ent::HAS_POSITION] == 0.0 {
                continue;
            }
            if let Some(p) = world_pos(&self.entities, id) {
                put_v(&mut self.entities[id], ent::PREV_ATTACHMENT_POSITION, p);
            }
            if let Some(a) = world_quat(&self.entities, id) {
                put_q(&mut self.entities[id], ent::PREV_ATTACHMENT_ORIENTATION, a);
                let local = if self.entities[id][ent::PARENT] >= 0.0 {
                    q(&self.entities[id], ent::LOCAL_ORIENTATION)
                } else {
                    a
                };
                put_q(&mut self.entities[id], ent::PREV_ATTACHMENT_LOCAL_ORIENTATION, local);
            }
        }
    }
    pub(super) fn velocities(&mut self, dt: f64, free: &[(usize, Q)]) {
        let mut predictions = free.iter().copied().peekable();
        if dt <= EPS {
            return;
        }
        for id in 0..self.entities.len() {
            let mut e = self.entities[id];
            let predicted = predictions.next_if(|&(body, _)| body == id);
            let parent = e[ent::PARENT];
            if parent >= 0.0 && !has(&e, SPOOL) {
                continue;
            }
            if parent < 0.0
                && e[ent::HAS_POSITION] != 0.0
                && e[ent::HAS_PREV_POSITION] != 0.0
                && has(&e, VEL)
                && has(&e, MASS)
                && e[ent::MASS] > 0.0
            {
                let vel = scale(sub(v(&e, ent::POSITION), v(&e, ent::PREV_POSITION)), 1.0 / dt);
                put_v(&mut e, ent::VELOCITY, vel);
            }
            if e[ent::HAS_ORIENTATION] != 0.0
                && e[ent::HAS_PREV_ORIENTATION] != 0.0
                && has(&e, OMEGA)
                && has(&e, INERTIA)
                && e[ent::INV_INERTIA..ent::INV_INERTIA + 9].iter().any(|x| x.abs() > 1e-12)
            {
                let (current, previous) = if parent >= 0.0 {
                    let b = &self.entities[parent as usize];
                    (q(&e, ent::LOCAL_ORIENTATION), qnorm(mul(qnorm(conj(q(b, ent::PREV_ORIENTATION))), q(&e, ent::PREV_ORIENTATION))))
                } else {
                    (q(&e, ent::ORIENTATION), q(&e, ent::PREV_ORIENTATION))
                };
                // Recover only the constraint correction on top of the free
                // end velocity. The total turn gives a step average instead.
                let start = predicted.map_or(previous, |(_, orientation)| orientation);
                let mut delta = qnorm(mul(current, qnorm(conj(start))));
                if delta[3] < 0.0 {
                    delta = delta.map(|x| -x);
                }
                let sine = length([delta[0], delta[1], delta[2]]);
                let angle = 2.0 * atan2(sine, delta[3].clamp(-1.0, 1.0));
                // Even a tiny constraint turn can cancel the predicted spin.
                // Use the small-angle limit instead of discarding that impulse.
                let mut omega = if predicted.is_some() && angle <= EPS {
                    scale([delta[0], delta[1], delta[2]], 2.0 / dt)
                } else if sine <= 1e-12 || angle <= EPS {
                    [0.0; 3]
                } else {
                    scale([delta[0], delta[1], delta[2]], angle / (dt * sine))
                };
                if parent >= 0.0 {
                    omega = rotate(q(&self.entities[parent as usize], ent::ORIENTATION), omega);
                }
                if predicted.is_some() {
                    omega = add(omega, v(&e, ent::ANGULAR_VELOCITY));
                }
                put_v(&mut e, ent::ANGULAR_VELOCITY, omega);
            }
            self.entities[id] = e;
        }
    }

    pub(super) fn aggregate_inertia(&self, body: usize) -> Entity {
        let mut out = self.entities[body];
        let mut tensor = [0.0; 9];
        let mut contributed = false;
        for &id in &self.children[body] {
            let e = &self.entities[id];
            if has(e, INERTIA) {
                let [x, y, z, w] = qnorm(q(e, ent::LOCAL_ORIENTATION));
                let (x2, y2, z2) = (x + x, y + y, z + z);
                let (xx, xy, xz, yy, yz, zz, wx, wy, wz) = (
                    x * x2,
                    x * y2,
                    x * z2,
                    y * y2,
                    y * z2,
                    z * z2,
                    w * x2,
                    w * y2,
                    w * z2,
                );
                // Columns of the reference rotation matrix, without three
                // quaternion/vector transforms and their extra rounding.
                let axes = [
                    [1.0 - yy - zz, xy + wz, xz - wy],
                    [xy - wz, 1.0 - xx - zz, yz + wx],
                    [xz + wy, yz - wx, 1.0 - xx - yy],
                ];
                // R I R^T, retaining the JS matrix multiplication order.
                let mut ri = [0.0; 9];
                for r in 0..3 {
                    for c in 0..3 {
                        ri[r * 3 + c] = axes[0][r] * e[ent::INERTIA + c]
                            + axes[1][r] * e[ent::INERTIA + 3 + c]
                            + axes[2][r] * e[ent::INERTIA + 6 + c];
                    }
                }
                for r in 0..3 {
                    for c in 0..3 {
                        tensor[r * 3 + c] += ri[r * 3] * axes[0][c]
                            + ri[r * 3 + 1] * axes[1][c]
                            + ri[r * 3 + 2] * axes[2][c];
                    }
                }
                contributed = true;
            }
            let mass = if e[ent::PHYSICAL_MASS].is_finite() { e[ent::PHYSICAL_MASS] } else { e[ent::MASS] };
            if mass > 0.0 {
                let offset = v(e, ent::LOCAL_POSITION);
                let d = dot(offset, offset);
                for r in 0..3 {
                    for c in 0..3 {
                        tensor[r * 3 + c] += if r == c {
                            mass * (d - offset[r] * offset[c])
                        } else {
                            -mass * offset[r] * offset[c]
                        };
                    }
                }
                contributed = true;
            }
        }
        if contributed {
            out[ent::INERTIA..ent::INERTIA + 9].copy_from_slice(&tensor);
            out[ent::INV_INERTIA..ent::INV_INERTIA + 9].copy_from_slice(&inverse_tensor(tensor));
        }
        out
    }
}

/// Implicit midpoint for body momentum p' = p × I⁻¹p preserves both
/// quadratic invariants. The matching Cayley turn keeps R p fixed in space.
fn free_rotation(e: &mut Entity, omega: V, dt: f64) -> Result<Q, StepError> {
    let mut orientation = q(e, ent::ORIENTATION);
    let mut p = matrix_vec(e, ent::INERTIA, rotate(conj(orientation), omega));
    let mut remaining = dt;
    let mut h = dt;
    while remaining > 0.0 {
        let mut mid = p;
        let mut turn = None;
        for _ in 0..24 {
            let half = scale(matrix_vec(e, ent::INV_INERTIA, mid), 0.5 * h);
            let next = add(p, cross(mid, half));
            if length(sub(next, mid)) <= 1e-14 * length(p) {
                turn = Some(qnorm([half[0], half[1], half[2], 1.0]));
                break;
            }
            mid = next;
        }
        let Some(delta) = turn else {
            // Fast spins may need smaller rotation steps for convergence.
            h *= 0.5;
            if h < dt / 1024.0 {
                return Err(StepError::Unconverged);
            }
            continue;
        };
        orientation = qnorm(mul(orientation, delta));
        p = rotate(conj(delta), p);
        remaining -= h;
        h = h.min(remaining);
    }
    let end = rotate(orientation, matrix_vec(e, ent::INV_INERTIA, p));
    put_v(e, ent::ANGULAR_VELOCITY, end);
    Ok(orientation)
}

pub(crate) fn inverse_tensor(m: [f64; 9]) -> [f64; 9] {
    let max = m.iter().map(|x| x.abs()).fold(0.0, f64::max);
    if max == 0.0 {
        return [0.0; 9];
    }
    let mut a = m.map(|x| x / max);
    let mut vectors = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    for _ in 0..32 {
        let (mut p, mut q) = (0, 1);
        for (i, j) in [(0, 2), (1, 2)] {
            if a[i * 3 + j].abs() > a[p * 3 + q].abs() {
                (p, q) = (i, j);
            }
        }
        if a[p * 3 + q].abs() <= f64::EPSILON {
            break;
        }
        let tau = (a[q * 3 + q] - a[p * 3 + p]) / (2.0 * a[p * 3 + q]);
        let t = (if tau >= 0.0 { 1.0 } else { -1.0 }) / (tau.abs() + tau.hypot(1.0));
        let c = 1.0 / t.hypot(1.0);
        let s = t * c;
        let off = a[p * 3 + q];
        a[p * 3 + p] -= t * off;
        a[q * 3 + q] += t * off;
        a[p * 3 + q] = 0.0;
        a[q * 3 + p] = 0.0;
        for k in 0..3 {
            if k != p && k != q {
                let kp = a[k * 3 + p];
                let kq = a[k * 3 + q];
                a[k * 3 + p] = c * kp - s * kq;
                a[p * 3 + k] = a[k * 3 + p];
                a[k * 3 + q] = s * kp + c * kq;
                a[q * 3 + k] = a[k * 3 + q];
            }
            let vp = vectors[k * 3 + p];
            let vq = vectors[k * 3 + q];
            vectors[k * 3 + p] = c * vp - s * vq;
            vectors[k * 3 + q] = s * vp + c * vq;
        }
    }
    let tolerance = f64::EPSILON * 3.0 * a[0].abs().max(a[4].abs()).max(a[8].abs());
    let mut out = [0.0; 9];
    for k in 0..3 {
        let inv = if a[k * 3 + k] > tolerance {
            1.0 / (a[k * 3 + k] * max)
        } else {
            0.0
        };
        for r in 0..3 {
            for c in 0..3 {
                out[r * 3 + c] += vectors[r * 3 + k] * inv * vectors[c * 3 + k];
            }
        }
    }
    out
}
