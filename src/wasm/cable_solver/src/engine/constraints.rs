//! Span forces and constraint rows, including retries at changing slip states.

use super::*;
use super::sheave::{capstan, FREE, LEFT, passive_wheel, REFINES, Repeat, RIGHT, SOLVES, STICK};
use super::topology::{candidate, mapped_id};

impl Cable {
    fn support_compliance(&self, span: f64, total_span: f64) -> f64 {
        if self.series_compliance == 0.0 {
            0.0
        } else if total_span > EPS {
            self.series_compliance * (span / total_span)
        } else {
            self.series_compliance / self.count().max(1) as f64
        }
    }
}

pub(super) fn segment_tension(c: &Cable, i: usize, es: &[Entity], layering: bool) -> f64 {
    let solved = c.data[c.jo(i) + seg::TENSION];
    // The local constraint reaction includes structural compliance and hard
    // constraints. It does not depend on the availability of rope strain.
    if c.reaction_valid.get(i) == Some(&true) {
        return solved.max(0.0);
    }
    // A guide with unity capstan ratio cannot transmit a tension difference,
    // even if its bearing resists rotation.
    let free = |link| capstan(c, link, es, layering).is_some_and(|ratio| ratio <= 1.0 + 1e-12);
    let mut start = i;
    let mut end = i + 1;
    while start > 0 && free(start) {
        start -= 1;
    }
    while end < c.count() && free(end) {
        end += 1;
    }
    let span: f64 = (start..end).map(|j| c.span(j)).sum();
    let rest: f64 = (start..end).map(|j| c.rest(j)).sum();
    let extension = span - rest;
    if !extension.is_finite() || extension <= 0.0 {
        return 0.0;
    }
    let intrinsic = c.data[path::COMPLIANCE_PER_LENGTH];
    let rope_compliance = if intrinsic == f64::INFINITY { 0.0 } else { intrinsic * span };
    let support_compliance = if c.series_compliance > 0.0 {
        c.support_compliance(span, (0..c.count()).map(|j| c.span(j)).sum())
    } else {
        0.0
    };
    let compliance = rope_compliance + support_compliance;
    if compliance.is_finite() && compliance > 0.0 {
        let estimate = extension / compliance;
        if estimate.is_finite() {
            return estimate;
        }
    }
    0.0
}

impl PhysicsWorld {
    /// Set per-cable L3 series structural compliance in m/N (frame, anchors, drives).
    /// Adds to span XPBD compliance without altering intrinsic rope EA (`path::COMPLIANCE_PER_LENGTH`) or S4 spool storage.
    pub fn set_cable_series_compliance(&mut self, index: usize, series_compliance: f64) {
        if let Some(c) = self.cables.get_mut(index) {
            c.series_compliance = if series_compliance.is_finite() && series_compliance > 0.0 {
                series_compliance
            } else {
                0.0
            };
        }
    }

    pub(super) fn constraints(&mut self, dt: f64) -> Result<(), StepError> {
        let valid_dt = dt.is_finite() && dt > EPS;
        for id in 0..self.entities.len() {
            let es = &self.entities;
            let e = &es[id];
            let parent = e[ent::PARENT];
            let prev = if parent >= 0.0 {
                qnorm(mul(qnorm(conj(q(&es[parent as usize], ent::PREV_ORIENTATION))), q(e, ent::PREV_ORIENTATION)))
            } else {
                q(e, ent::PREV_ORIENTATION)
            };
            let spin = if parent >= 0.0 { e[ent::HAS_PREV_ORIENTATION] * es[parent as usize][ent::HAS_PREV_ORIENTATION] } else { e[ent::HAS_PREV_ORIENTATION] };
            let inverse_mass = if e[ent::MASS] > 0.0 { 1.0 / e[ent::MASS] } else { 0.0 };
            let motor = has(e, MOTOR) && e[ent::TORQUE_MODE] == 0.0;
            // The motor's linearization from motors(), which scales its torque
            // by the same effective inertia.
            let stiffness = if motor { e[ent::MOTOR_STIFFNESS] } else { 0.0 };
            let e = &mut self.entities[id];
            for slot in [
                ent::CABLE_LOAD_DAMPING,
                ent::CABLE_LOAD_TORQUE,
                ent::CABLE_LOAD_STIFFNESS,
                ent::MOVED,
                ent::ROTATED,
                ent::LOCAL_UPDATED,
                ent::CABLE_LOAD_FLAGS,
            ] {
                e[slot] = 0.0;
            }
            e[ent::INV_MASS] = inverse_mass;
            put_q(e, ent::SPIN_REFERENCE, prev);
            e[ent::HAS_SPIN_REFERENCE] = spin;
            e[ent::MOTOR_STIFFNESS] = if dt > EPS { stiffness } else { 0.0 };
            e[ent::MOTOR_STIFFNESS_DT2] = stiffness * dt * dt;
        }
        // A frictional link's state is an assumption of the solve. When the
        // solution contradicts it, the solve is repeated from the same
        // predicted state with the corrected assumption.
        let frictional = self
            .cables
            .iter()
            .any(|c| (1..c.count()).any(|li| c.slip[li] != FREE && c.ratio[li].is_finite()));
        if frictional {
            self.snapshot.clone_from(&self.entities);
        }
        let mut firsts = std::mem::take(&mut self.firsts);
        firsts.reserve(self.cables.len());
        let (mut solves, mut refines) = (0, 0);
        let result = loop {
            self.joints.clear();
            self.rows.clear();
            firsts.clear();
            for p in 0..self.cables.len() {
                let first = self.joints.len();
                firsts.push(first);
                let count = self.cables[p].count();
                // Row boundaries and each segment's share of its row tension.
                self.weights.clear();
                self.weights.resize(count, 1.0);
                {
                    let c = &self.cables[p];
                    for i in 1..count {
                        self.weights[i] = match c.slip[i] {
                            FREE => self.weights[i - 1],
                            RIGHT => self.weights[i - 1] * c.ratio[i],
                            LEFT => self.weights[i - 1] / c.ratio[i],
                            _ => 1.0,
                        };
                    }
                }
                let c = &mut self.cables[p];
                let weights = &self.weights;
                let total_spans: f64 = (0..count).map(|i| c.span(i)).sum();
                let mut start = 0;
                for end in 1..=count {
                    if end < count && (c.slip[end] == FREE || c.slip[end] == LEFT || c.slip[end] == RIGHT) {
                        continue;
                    }
                    // A span's spring constant is EA over its length, as in the
                    // firmware's springKPerUnitLength / distance. L3 series structural
                    // compliance adds directly in series without altering intrinsic rope cpl (S4).
                    let cpl = c.data[path::COMPLIANCE_PER_LENGTH];
                    let zero = cpl == f64::INFINITY;
                    let weighted: f64 = (start..end).map(|i| weights[i] * c.span(i)).sum();
                    let spans: f64 = (start..end).map(|i| c.span(i)).sum();
                    let series_cpl = c.support_compliance(spans, total_spans);
                    let row_zero = zero && series_cpl == 0.0;
                    let compliance = if zero { series_cpl } else { cpl * weighted + series_cpl };
                    if !c.data[path::DAMPING_PER_LENGTH].is_finite() || !weighted.is_finite() || !spans.is_finite() || cpl.is_nan() {
                        return Err(StepError::NonFinite);
                    }
                    let b = c.data[path::DAMPING_PER_LENGTH].max(0.0);
                    let damping = if spans > EPS { b / spans } else { 0.0 };
                    self.rows.push(Row {
                        start: first + start,
                        end: first + end,
                        zero: row_zero,
                        alpha: if !row_zero && valid_dt { compliance / (dt * dt) } else { 0.0 },
                        gamma: if !zero && valid_dt { (cpl * b / dt).max(0.0) } else { 0.0 },
                        damping_step: if valid_dt { damping * dt } else { 0.0 },
                        inv_dt2: if valid_dt { 1.0 / (dt * dt) } else { 0.0 },
                        spring: if compliance > EPS && compliance.is_finite() { 1.0 / compliance } else { 0.0 },
                        damping,
                    });
                    start = end;
                }
                for (i, &weight) in weights.iter().enumerate() {
                    let mut j = [0.0; J];
                    let a = c.entity(i, 0);
                    let b = c.entity(i, 1);
                    let mapped = [
                        mapped_id(&self.entities, a, b),
                        mapped_id(&self.entities, b, a),
                    ];
                    j[joint::ENTITY_A..=joint::BODY_B].copy_from_slice(&[a as f64, b as f64, mapped[0] as f64, mapped[1] as f64]);
                    put_v(&mut j, joint::LOCAL_A, local_point(&self.entities, a, c.point(i, 0)));
                    put_v(&mut j, joint::LOCAL_B, local_point(&self.entities, b, c.point(i, 1)));
                    j[joint::REST] = c.rest(i);
                    j[joint::WEIGHT] = weight;
                    for slot in [joint::SPOOL_A, joint::SPOOL_B, joint::TRANSFER_PREV, joint::TRANSFER_NEXT] {
                        j[slot] = -1.0;
                    }
                    // A spool or free wheel at a row boundary turns with the
                    // material its segment winds on or off. Inside a row a free
                    // wheel passes material on instead (see `transport`).
                    for side in 0..2 {
                        let id = if side == 0 { a } else { b };
                        let li = i + side;
                        if !has(&self.entities[id], SPOOL)
                            || !candidate(&self.entities[id])
                            || c.slip[li] != STICK
                            || passive_wheel(c, li, &self.entities)
                        {
                            continue;
                        }
                        let so = if side == 0 { joint::SPOOL_A } else { joint::SPOOL_B };
                        j[so] = id as f64;
                        let mut stored = 0.0;
                        if hybrid(c.kind(li)) {
                            let r = c.radius(&self.entities, li, id, self.options[opt::LAYERING] != 0.0).0;
                            if r > EPS {
                                let mut r_eff = r;
                                if (i == 0 && side == 0) || (i + 1 == count && side == 1) {
                                    let (k_r, _, _) = c.spool_config();
                                    if k_r != 0.0 {
                                        // Instantaneous liftoff running radius r_eff(F_current).
                                        // Small-strain approximation to dC/dtheta during historical
                                        // coil unwinding: error is O(F/EA + k_r*|F_L - F_S|/R) (<0.3%
                                        // for braided Dyneema/Vectran in the linear-elastic regime).
                                        let force = segment_tension(c, i, &self.entities, self.options[opt::LAYERING] != 0.0);
                                        r_eff = (r - k_r * force).max(0.5 * r);
                                    }
                                }
                                stored = (if c.cw(li, side == 0) { 1.0 } else { -1.0 }) * r_eff;
                                if side == 1 {
                                    stored = -stored;
                                }
                            }
                        }
                        j[joint::STORED_GRAD_A + side] = stored;
                        if stored.abs() > EPS {
                            j[joint::SPIN_FLAGS_A + side] =
                                f64::from(joint::SPIN_STORED_GRAD | joint::SPIN_STORED_LOAD | joint::SPIN_COEFFICIENTS);
                        }
                    }
                    if matches!(c.kind(i), link_kind::PINHOLE | link_kind::CONTACT) && i > 0 {
                        j[joint::TRANSFER_PREV] = (first + i - 1) as f64;
                    }
                    if matches!(c.kind(i + 1), link_kind::PINHOLE | link_kind::CONTACT) && i + 1 < count {
                        j[joint::TRANSFER_NEXT] = (first + i + 1) as f64;
                    }
                    self.joints.push(j);
                }
            }
            self.kinematic.clear();
            self.kinematic.resize(self.entities.len(), false);
            for c in &self.cables {
                for li in 1..c.count() {
                    let id = c.entity(li - 1, 1);
                    if passive_wheel(c, li, &self.entities) {
                        self.kinematic[id] = true;
                    }
                }
            }
            fill_rotor_members(&self.entities, &self.kinematic, &mut self.members);
            if let Err(err) = solver::solve(&mut self.entities, &mut self.joints, &self.members, &self.rows, dt, &mut self.solver) {
                break Err(err);
            }
            finalize_force_transfers(&mut self.joints);
            for (p, c) in self.cables.iter_mut().enumerate() {
                c.reaction_valid.resize(c.count(), true);
                c.reaction_valid.fill(true);
                let first = firsts[p];
                for i in 0..c.count() {
                    let jo = c.jo(i);
                    let j = &self.joints[first + i];
                    c.data[jo + seg::LAMBDA] = j[joint::LAMBDA];
                    c.data[jo + seg::TENSION] = j[joint::TENSION];
                    c.data[jo + seg::TRANSFER] = j[joint::TRANSFER];
                    put_v(&mut c.data, jo + seg::FORCE, v(j, joint::FORCE));
                }
            }
            match self.transport(&firsts, !frictional || solves + 1 == SOLVES, refines < REFINES) {
                Ok(Repeat::Done) => break Ok(()),
                Ok(Repeat::States) => solves += 1,
                Ok(Repeat::Ratios) => refines += 1,
                Err(err) => break Err(err),
            }
            self.entities.clone_from(&self.snapshot);
        };
        if result.is_ok() {
            for owners in &self.shared {
                let mut result = [0.0; 6];
                let mut transfer: f64 = 0.0;
                for &(p, i) in owners {
                    let j = &self.joints[firsts[p] + i];
                    transfer = transfer.max(j[joint::TRANSFER]);
                    if j[joint::FLAGS] != 0.0 {
                        result = [j[joint::LAMBDA], j[joint::TENSION], j[joint::TRANSFER], j[joint::FORCE], j[joint::FORCE + 1], j[joint::FORCE + 2]];
                    }
                }
                result[2] = transfer;
                for &(p, i) in owners {
                    let o = self.cables[p].jo(i);
                    self.cables[p].data[o + seg::LAMBDA..o + seg::LEN].copy_from_slice(&result);
                }
            }
        }
        self.firsts = firsts;
        result
    }
}
