//! Delayed strain under loading and recovery of unloaded cable.

use super::*;

impl PhysicsWorld {
    /// Viscoelastic / retained elongation hysteresis when `options[opt::HYSTERESIS_FRACTION] > 0`.
    /// Active spans develop additional hysteretic strain toward `h * eps_el` on loading
    /// (`tau_load = 0.25 s`) and either retain it permanently (`tau_rec <= 0`) or recover
    /// slowly with time constant `tau_rec = options[opt::HYSTERESIS_RECOVERY_TIME]` on unloading, adjusting active rest
    /// lengths and `totalRestLength` without altering stored spool length.
    pub(super) fn elongation_hysteresis(&mut self, dt: f64) {
        let h = self.options[opt::HYSTERESIS_FRACTION];
        if !(dt.is_finite() && dt > 0.0 && h.is_finite() && h > 0.0) {
            return;
        }
        let tau_rec = self.options[opt::HYSTERESIS_RECOVERY_TIME];
        const TAU_LOAD: f64 = 0.25;
        let mut joint_offset = 0usize;
        for c in &mut self.cables {
            let count = c.count();
            let cpl = c.data[path::COMPLIANCE_PER_LENGTH];
            if cpl.is_finite() && cpl > 0.0 && joint_offset + count <= self.joints.len() {
                let mut stretch_sum = 0.0;
                let mut rest_sum = 0.0;
                for i in 0..count {
                    let rest = c.rest(i);
                    if rest <= EPS {
                        continue;
                    }
                    let j = &self.joints[joint_offset + i];
                    let a = attachment(&self.entities, j[joint::ENTITY_A] as usize, v(j, joint::LOCAL_A));
                    let b = attachment(&self.entities, j[joint::ENTITY_B] as usize, v(j, joint::LOCAL_B));
                    let span = length(sub(b, a));
                    stretch_sum += (span - rest).max(0.0);
                    rest_sum += rest;
                }
                if rest_sum > EPS {
                    let eps_el = stretch_sum / rest_sum;
                    let target = h * eps_el;
                    let diff = target - c.hyst_strain;
                    let delta_eps = if diff > 0.0 {
                        diff * (1.0 - (-dt / TAU_LOAD).exp())
                    } else if diff < 0.0 {
                        if tau_rec.is_finite() && tau_rec > 0.0 {
                            diff * (1.0 - (-dt / tau_rec).exp())
                        } else {
                            0.0
                        }
                    } else {
                        0.0
                    };
                    if delta_eps.abs() > 1e-15 {
                        let scale = delta_eps / (1.0 + c.hyst_strain).max(EPS);
                        let mut delta_total = 0.0;
                        for i in 0..count {
                            let jo = c.jo(i);
                            let rest = c.data[jo + seg::REST];
                            if rest > EPS {
                                let dr = rest * scale;
                                c.data[jo + seg::REST] = (rest + dr).max(EPS);
                                delta_total += dr;
                            }
                        }
                        c.data[path::TOTAL_REST_LENGTH] += delta_total;
                        c.hyst_strain = (c.hyst_strain + delta_eps).max(0.0);
                    }
                }
            }
            joint_offset += count;
        }
    }
}
