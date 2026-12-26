//! Persistent physics world. Prepared f64 records are also the observation/edit
//! interface; the core has no browser, ECS, transport or JavaScript dependency.
use super::*;

pub const HEADER: usize = path::LEN;
pub const LINK: usize = link::LEN;
pub const SEGMENT: usize = seg::LEN;
pub const OPTIONS: usize = opt::LEN;
use crate::layout::component::*;
#[path = "line_contact.rs"]
mod line_contact;
#[path = "print_relief.rs"]
mod print_relief;
pub use line_contact::{Block, OBSERVED};
pub use print_relief::CELL;
const IDENTITY: Q = [0.0, 0.0, 0.0, 1.0];
const Z: V = [0.0, 0.0, 1.0];
const TAU: f64 = 2.0 * PI;

fn has(e: &Entity, flag: u32) -> bool {
    e[ent::COMPONENTS] as u32 & flag != 0
}
fn wrap(mut a: f64) -> f64 {
    if !a.is_finite() {
        return a;
    }
    if a > PI || a < -PI {
        a %= TAU;
        if a > PI {
            a -= TAU;
        } else if a < -PI {
            a += TAU;
        }
    }
    a
}
fn unwrap(reference: f64, a: f64) -> f64 {
    if !reference.is_finite() || !a.is_finite() {
        return a;
    }
    let delta = a - reference;
    if (-PI..=PI).contains(&delta) {
        return a;
    }
    // Reduce in constant time, even when adding TAU cannot change the angle.
    // Separate remainders also avoid overflow for opposite finite extremes.
    let delta = if delta.is_finite() {
        delta
    } else {
        a % TAU - reference % TAU
    };
    reference + wrap(delta)
}
fn twist(a: Q, axis: V, eps: f64) -> f64 {
    let axis = norm(axis);
    let p = dot([a[0], a[1], a[2]], axis);
    let t = [axis[0] * p, axis[1] * p, axis[2] * p, a[3]];
    if t.iter().map(|x| x * x).sum::<f64>() <= eps {
        return 0.0;
    }
    let t = qnorm(t);
    wrap(2.0 * atan2(dot([t[0], t[1], t[2]], axis), t[3]))
}
fn orientation_angle(a: Q, axis: V, epsilon: f64) -> f64 {
    let b = basis(axis);
    let u = rotate(a, b.u);
    let projected = sub(u, scale(b.n, dot(u, b.n)));
    if dot(projected, projected) <= epsilon {
        return 0.0;
    }
    let p = norm(projected);
    atan2(dot(p, b.v), dot(p, b.u))
}
fn plane(es: &[Entity], id: usize) -> V {
    plane_with_orientation(&es[id], || world_quat(es, id))
}
fn plane_with_orientation(e: &Entity, orientation: impl FnOnce() -> Option<Q>) -> V {
    if has(e, LOCAL_AXIS) {
        let local = v(e, ent::CABLE_PLANE_NORMAL_LOCAL);
        if let Some(q) = orientation() {
            let n = rotate(q, local);
            if dot(n, n) > EPS {
                return norm(n);
            }
        }
        if dot(local, local) > EPS {
            return norm(local);
        }
    }
    if has(e, CABLE_LINK) {
        v(e, ent::CABLE_PLANE_NORMAL)
    } else {
        Z
    }
}
fn angle_for(es: &[Entity], id: usize, quat: Q, local: Q) -> f64 {
    if has(&es[id], LOCAL_AXIS) {
        twist(local, v(&es[id], ent::CABLE_PLANE_NORMAL_LOCAL), EPS)
    } else {
        orientation_angle(quat, plane(es, id), EPS)
    }
}
fn local_point(es: &[Entity], id: usize, point: V) -> V {
    let Some(pos) = world_pos(es, id) else {
        return point;
    };
    let rel = sub(point, pos);
    world_quat(es, id).map_or(rel, |q| rotate(qnorm(conj(q)), rel))
}
fn axis_inertia(e: &Entity, orientation: Q, axis: V) -> f64 {
    let local = norm(rotate(qnorm(conj(orientation)), norm(axis)));
    positive_inertia(dot(local, matrix_vec(e, ent::INERTIA, local)))
}
fn spool_axis(e: &Entity, orientation: Q) -> V {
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
fn spool_angle(reference: Q, orientation: Q, axis: V) -> f64 {
    let relative = qnorm(mul(qnorm(conj(qnorm(reference))), qnorm(orientation)));
    twist(relative, axis, 1e-12)
}
fn spool_compose(reference: Q, axis: V, angle: f64) -> Q {
    qnorm(mul(
        qnorm(reference),
        qnorm(mul(IDENTITY, axis_angle(norm(axis), angle))),
    ))
}
fn spool_frame(es: &[Entity], id: usize) -> (Q, Q, Q) {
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
const MAX_SPOOL_COILS: usize = 256;
/// Adjacent wound segments whose rest-per-geometric ratio differs by at most this
/// tolerance are coalesced by summing `(geom, rest)`, conserving both exactly.
const SPOOL_COIL_MERGE_TOL: f64 = 1e-6;
/// Version tag for serialized per-cable spool state. Version 2 adds the
/// state the cable carries between steps: link slip states, segment strains,
/// hysteretic strain and worn wheels' rim travel and speed. Version 3
/// records whether a completed solve supplied the checkpoint's reactions.
const SPOOL_STATE_VERSION: f64 = 3.0;
/// The same, followed by where the line bends over things it touches.
const TOUCHING_STATE_VERSION: f64 = 5.0;
/// The same, before lines could touch the print.
const TOUCHING_BED_STATE_VERSION: f64 = 4.0;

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
struct SpoolEnd {
    initialized: bool,
    geom_stored: f64,
    base_geom: f64,
    base_rest: f64,
    coils: Vec<(f64, f64)>,
}

impl SpoolEnd {
    fn copy_from(&mut self, src: &Self) {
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
    fn reset_empty(&mut self) {
        self.initialized = true;
        self.geom_stored = 0.0;
        self.base_geom = 0.0;
        self.base_rest = 0.0;
        self.coils.clear();
    }
    fn clear_inactive(&mut self) {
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
    fn sync_with_stored(&mut self, stored_rest: f64, rho_init: f64) {
        if !self.initialized || (stored_rest - self.total_rest()).abs() > 1e-7 {
            self.reset_from_stored(stored_rest, rho_init);
        } else {
            self.geom_stored = self.total_geom();
        }
    }
    /// Pure preview of the rest-length delta produced by nominal geometric arc transfer `d_geom`
    /// (`> 0` winding onto spool, `< 0` unwinding off spool). Does not mutate the stack.
    fn preview_rest_delta(&self, d_geom: f64, rho_now: f64, rho_init: f64) -> f64 {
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
    fn geom_for_rest_delta(&self, target_d_rest: f64, rho_now: f64, rho_init: f64) -> f64 {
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
    fn apply_geom_delta(&mut self, d_geom: f64, rho_now: f64, rho_init: f64) -> f64 {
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

fn spool_rho(radius: f64, k_r: f64, cpl: f64, strained: bool, tension: f64) -> f64 {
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

#[derive(Clone)]
struct Cable {
    // Public records are mutable observations/edits. Scratch is kept in Rust.
    data: Vec<f64>,
    // Per link: capstan tension ratio (infinite where no material can cross)
    // and slip state (STICK, FREE, or the tighter side LEFT/RIGHT), which
    // persists between steps, and the states (as bits) this step's solves
    // have assumed. Per segment: whether it shares a row, and its strain when
    // the last step ended.
    ratio: Vec<f64>,
    slip: Vec<f64>,
    tried: Vec<u8>,
    strain: Vec<f64>,
    // Per span. Friction can seed strains before a reaction is available,
    // and a topology edit only invalidates the reactions it replaces.
    reaction_valid: Vec<bool>,
    // Per link on a wheel with a worn bearing.
    wheels: Vec<Option<Wheel>>,
    // Accumulated hysteretic elongation strain (active when options[opt::HYSTERESIS_FRACTION] > 0).
    hyst_strain: f64,
    // Per-cable spool constitutive parameters (None: elastic cables use the defaults, others none).
    radial_flattening: Option<f64>,
    strained_spool: Option<bool>,
    init_storage_tension: f64,
    // L3 series structural compliance along the cable path in m/N (never enters S4 spool storage).
    series_compliance: f64,
    // Geometric occupancy and LIFO coil history for the two spool ends (0 and `count`).
    spool_ends: [SpoolEnd; 2],
}
// Save only the persistent state touched by a trial step. ratio and tried
// are rebuilt by friction() before constraints use them on a retry.
#[derive(Default)]
struct CableCheckpoint {
    data: Vec<f64>,
    slip: Vec<f64>,
    strain: Vec<f64>,
    reactions: Vec<bool>,
    wheels: Vec<Option<Wheel>>,
    hyst_strain: f64,
    ends: [SpoolEnd; 2],
}
impl CableCheckpoint {
    fn save(&mut self, cable: &Cable) {
        self.data.clone_from(&cable.data);
        self.slip.clone_from(&cable.slip);
        self.strain.clone_from(&cable.strain);
        self.reactions.clone_from(&cable.reaction_valid);
        self.wheels.clone_from(&cable.wheels);
        self.hyst_strain = cable.hyst_strain;
        for (saved, end) in self.ends.iter_mut().zip(&cable.spool_ends) {
            saved.copy_from(end);
        }
    }
    fn restore(&self, cable: &mut Cable) {
        cable.data.clone_from(&self.data);
        cable.slip.clone_from(&self.slip);
        cable.strain.clone_from(&self.strain);
        cable.reaction_valid.clone_from(&self.reactions);
        cable.wheels.clone_from(&self.wheels);
        cable.hyst_strain = self.hyst_strain;
        for (end, saved) in cable.spool_ends.iter_mut().zip(&self.ends) {
            end.copy_from(saved);
        }
    }
}
/// A wheel whose bearing resists turning. The line turns it through capstan
/// friction, against the bearing's friction torque and the wheel's inertia.
#[derive(Clone, Copy, Default)]
struct Wheel {
    /// Whether the line's grip overcomes the bearing, so the rim follows the
    /// line. Otherwise the line slides over the wheel.
    grip: bool,
    /// Rim travel the sliding line's drag adds per step, and the bearing
    /// removes.
    drive: f64,
    brake: f64,
    /// The line's capstan ratio over the wheel, and the tension difference
    /// (N) the bearing's friction torque and the wheel's inertia hold.
    capstan: f64,
    force: f64,
    /// Rim travel of the last step, as material gained left of the link,
    /// and the rim's speed (m/s) averaged over `RIM_AVERAGING`.
    travel: f64,
    speed: f64,
}
impl Wheel {
    /// The most tension difference the wheel holds with `lo` on its slack
    /// side: the bearing's, until the line slides over the rim.
    fn band(&self, lo: f64) -> f64 {
        self.force.min((self.capstan - 1.0) * lo)
    }
    /// The capstan ratio of the slack side's tension `lo` and the tighter
    /// side's at the edge of the band.
    fn ratio(&self, lo: f64) -> f64 {
        if lo > EPS { 1.0 + self.band(lo) / lo } else { self.capstan }
    }
    /// Rim travel this step beside a line that travels `line`.
    fn turn(&self, line: f64) -> f64 {
        if self.grip {
            return line;
        }
        let dragged = self.travel + (line - self.travel).clamp(-self.drive, self.drive);
        dragged.signum() * (dragged.abs() - self.brake).max(0.0)
    }
}
const STICK: f64 = 0.0;
const RIGHT: f64 = 1.0;
const LEFT: f64 = -1.0;
const FREE: f64 = 2.0;
/// Solves per step while link states still contradict their solution.
const SOLVES: usize = 16;
/// Further solves per step, with the link states kept, while a slipping worn
/// wheel's drop misses its band at the solved tensions by over `BAND_TOLERANCE`.
const REFINES: usize = 32;
const BAND_TOLERANCE: f64 = 1e-2;
/// What `transport` asks of the step's solve.
enum Repeat {
    Done,
    States,
    Ratios,
}
fn tried(state: f64) -> u8 {
    1 << (state + 1.0) as u8
}
/// Set once a link's sticking and slipping solves have contradicted each
/// other this step: its slipping solve is then kept.
const SETTLED: u8 = 16;
/// A worn wheel's inertial reaction follows its rim's acceleration averaged
/// over this time (s). The rim's travel per step carries the solver's noise,
/// which a reaction from the last steps alone amplifies by I/(r dt)², and
/// that reaction feeds back into the rim's travel.
const RIM_AVERAGING: f64 = 0.01;
/// Closed-loop servos integrate their error with this time constant (s): slow
/// enough not to hunt in the soft sag modes of a cable robot, fast enough to
/// pull a loaded motor back to its target within seconds.
const SERVO_INTEGRAL_TIME: f64 = 1.0;
/// The largest voltage vector a field-oriented drive applies, per volt of
/// bus: ODrive limits the modulation depth to 80% of the inscribed circle
/// of space vector modulation, (2/3)·0.8·(√3/2) (`foc.cpp`).
const SERVO_MODULATION: f64 = 0.8 / 1.732_050_807_568_877_2;
/// An ODrive's control period (8 kHz) and the factor its velocity
/// integrator decays by in each period while the current is limited.
const SERVO_TICK: f64 = 125e-6;
const SERVO_INTEGRATOR_DECAY: f64 = 0.99;

/// A closed-loop motor's field-oriented servo drive (`ent::SERVO_*`), with
/// its gains, bandwidth and limits sped up by `opt::SERVO_SPEEDUP`.
/// Motor-side torques (N·m) and speeds (rad/s).
#[derive(Clone, Copy, Debug)]
struct ServoDrive {
    kt: f64,
    gear: f64,
    current: f64,
    resistance: f64,
    inductance: f64,
    poles: f64,
    voltage: f64,
    bandwidth: f64,
    velocity: f64,
    pos_gain: f64,
    vel_gain: f64,
    integrator: f64,
}
impl ServoDrive {
    fn of(e: &Entity, speedup: f64) -> Option<ServoDrive> {
        let kt = e[ent::SERVO_TORQUE_CONSTANT];
        if !(kt.is_finite() && kt > 0.0) {
            return None;
        }
        let or = |x: f64, default: f64| if x.is_nan() { default } else { x.max(0.0) };
        let s = speedup;
        Some(ServoDrive {
            kt,
            gear: or(e[ent::SERVO_GEAR_RATIO], 1.0).max(1e-9),
            current: or(e[ent::SERVO_CURRENT_LIMIT], f64::INFINITY) * s,
            resistance: or(e[ent::SERVO_PHASE_RESISTANCE], 0.0),
            inductance: or(e[ent::SERVO_PHASE_INDUCTANCE], 0.0),
            poles: or(e[ent::SERVO_POLE_PAIRS], 1.0),
            voltage: or(e[ent::SERVO_BUS_VOLTAGE], f64::INFINITY) * s,
            bandwidth: or(e[ent::SERVO_CURRENT_BANDWIDTH], f64::INFINITY) * s,
            velocity: or(e[ent::SERVO_VELOCITY_LIMIT], f64::INFINITY) * s,
            pos_gain: or(e[ent::SERVO_POS_GAIN], 0.0) * s,
            vel_gain: or(e[ent::SERVO_VEL_GAIN], 0.0) * s,
            integrator: or(e[ent::SERVO_VEL_INTEGRATOR_GAIN], 0.0) * s * s,
        })
    }
    /// The least and most torque the drive can make turning at `w`: its
    /// current limit, and the q-axis currents (d = 0) whose voltage
    /// R·i + k_e·w across the resistance and back-EMF, with p·w·L·i across
    /// the inductance, fits within the modulation limit. k_e = k_t/1.5 in
    /// ODrive's amplitude-invariant dq frame. Where no current fits (above
    /// the no-load speed), the drive's voltage brings the nearest current.
    fn bounds(&self, w: f64) -> (f64, f64) {
        let limit = self.current;
        let most = SERVO_MODULATION * self.voltage;
        let back = self.kt / 1.5 * w;
        let reactance = self.poles * w * self.inductance;
        let a = self.resistance * self.resistance + reactance * reactance;
        if !most.is_finite() || a <= 0.0 {
            return (-limit * self.kt, limit * self.kt);
        }
        let b = 2.0 * self.resistance * back;
        let c = back * back - most * most;
        let disc = b * b - 4.0 * a * c;
        let (lo, hi) = if disc < 0.0 {
            let i = -b / (2.0 * a);
            (i, i)
        } else {
            ((-b - disc.sqrt()) / (2.0 * a), (-b + disc.sqrt()) / (2.0 * a))
        };
        ((-limit).clamp(lo, hi) * self.kt, limit.clamp(lo, hi) * self.kt)
    }
    /// The current loop as a first-order lag: the mean, over a step dt, of a
    /// torque approaching a held command from τ0 is (1 − g)·command + g·τ0,
    /// and τ0's weight at the end is `decay`.
    fn lag(&self, dt: f64) -> (f64, f64) {
        let x = self.bandwidth * dt;
        if !x.is_finite() {
            (0.0, 0.0)
        } else if x < 1e-9 {
            (1.0, 1.0)
        } else {
            (-(-x).exp_m1() / x, (-x).exp())
        }
    }
    /// The velocity loop's command: the position loop's velocity, limited,
    /// against the measured velocity, plus the integrator (motor side).
    fn velocity_command(&self, error: f64) -> f64 {
        (self.pos_gain * self.gear * error).clamp(-self.velocity, self.velocity)
    }
}
/// A closed-loop motor's servo drive torque limits (N·m at the spool) with
/// the spool turning at `speed` (rad/s), sped up by `speedup`: its current
/// limit, and above that the bus voltage. None without a servo drive.
pub fn servo_torque_limits(e: &Entity, speedup: f64, speed: f64) -> Option<(f64, f64)> {
    ServoDrive::of(e, speedup).map(|s| {
        let (lo, hi) = s.bounds(s.gear * speed);
        (s.gear * lo, s.gear * hi)
    })
}
/// A servo drive in torque mode: the requested spool torque at the motor,
/// held within the velocity limit (ODrive's torque-mode velocity limit,
/// vel_gain·(±limit − w)) and the current and voltage limits. Returns the
/// motor torque and, where the velocity limit holds it, its damping
/// (N·m·s/rad at the motor, per spool rad/s ÷ gear).
fn servo_torque_command(s: &ServoDrive, target: f64, omega: f64) -> (f64, f64) {
    let w = s.gear * omega;
    let wanted = target / s.gear;
    let (slow, fast) = if s.velocity.is_finite() {
        (s.vel_gain * (-s.velocity - w), s.vel_gain * (s.velocity - w))
    } else {
        (f64::NEG_INFINITY, f64::INFINITY)
    };
    let (lo, hi) = s.bounds(w);
    let held = wanted.clamp(slow, fast);
    let command = held.clamp(lo, hi);
    let damper = if held != wanted && command == held { s.vel_gain } else { 0.0 };
    (command, damper)
}
/// The speed (rad/s) at which a rotor held by its static friction creeps
/// when loaded to its breakaway torque.
const STICK_CREEP: f64 = 1e-9;
impl Cable {
    fn count(&self) -> usize {
        self.data[path::COUNT] as usize
    }
    /// Starts the state kept per link and span afresh where it is not from
    /// this path's shape.
    fn fitted(&self) -> bool {
        let n = self.count();
        self.slip.len() == n + 1 && self.strain.len() == n && self.reaction_valid.len() == n
    }
    /// Strain of a segment that has not been solved yet.
    fn stretch(&self, i: usize) -> f64 {
        let d = self.span(i);
        if d > EPS { (d - self.rest(i)).max(0.0) / d } else { 0.0 }
    }
    fn fit(&mut self) {
        let n = self.count();
        if self.slip.len() != n + 1 {
            self.slip = vec![STICK; n + 1];
            self.wheels = vec![None; n + 1];
        }
        if self.strain.len() != n {
            self.strain = (0..n).map(|i| self.stretch(i)).collect();
        }
        self.reaction_valid.resize(n, false);
    }
    fn lo(&self, i: usize) -> usize {
        HEADER + i * LINK
    }
    fn jo(&self, i: usize) -> usize {
        HEADER + (self.count() + 1) * LINK + i * SEGMENT
    }
    fn kind(&self, i: usize) -> u32 {
        self.data[self.lo(i)] as u32
    }
    fn cw(&self, i: usize, first: bool) -> bool {
        (self.data[self.lo(i) + link::CW] != 0.0) ^ (i == 0 && first)
    }
    fn stored(&self, i: usize) -> f64 {
        self.data[self.lo(i) + link::STORED]
    }
    fn set_stored(&mut self, i: usize, s: f64) {
        let o = self.lo(i);
        self.data[o + link::STORED] = s;
    }
    fn spool_config(&self) -> (f64, bool, f64) {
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
    fn geom_stored(&self, i: usize) -> f64 {
        if i == 0 && self.spool_ends[0].initialized {
            self.spool_ends[0].geom_stored
        } else if i == self.count() && self.spool_ends[1].initialized {
            self.spool_ends[1].geom_stored
        } else {
            self.stored(i)
        }
    }
    fn entity(&self, i: usize, side: usize) -> usize {
        self.data[self.jo(i) + seg::ENTITY_A + side] as usize
    }
    fn point(&self, i: usize, side: usize) -> V {
        v(&self.data, self.jo(i) + seg::POINT_A + 3 * side)
    }
    fn rest(&self, i: usize) -> f64 {
        self.data[self.jo(i) + seg::REST]
    }
    fn span(&self, i: usize) -> f64 {
        length(sub(self.point(i, 0), self.point(i, 1)))
    }
    fn support_compliance(&self, span: f64, total_span: f64) -> f64 {
        if self.series_compliance == 0.0 {
            0.0
        } else if total_span > EPS {
            self.series_compliance * (span / total_span)
        } else {
            self.series_compliance / self.count().max(1) as f64
        }
    }
    fn radius(&self, es: &[Entity], i: usize, id: usize, layering: bool) -> (f64, f64) {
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
fn hybrid(kind: u32) -> bool {
    kind == link_kind::HYBRID || kind == link_kind::HYBRID_ATTACHMENT
}
fn rolling(kind: u32) -> bool {
    kind == link_kind::ROLLING || kind == link_kind::HYBRID
}
fn attachment_kind(kind: u32) -> bool {
    kind == link_kind::ATTACHMENT || kind == link_kind::PINHOLE || kind == link_kind::HYBRID_ATTACHMENT
}

// Identical layer/ramp mechanics to the JS reference, with bounded layers.
fn layer(base: f64, half: f64, n: usize) -> (f64, f64, f64, f64, f64) {
    let r = base + half + 2.0 * half * n as f64;
    let ramp = (base.max(0.0) * (PI / 30.0) / (r + half)).clamp(0.0, TAU);
    let phi = TAU - ramp;
    let lc = r * phi;
    (r, ramp, phi, lc, lc + ramp * (r + half))
}
fn theta_stored(theta: f64, base: f64, half: f64) -> f64 {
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
fn stored_theta(s: f64, base: f64, half: f64) -> f64 {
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
fn path_theta(theta: f64, side: usize) -> f64 {
    if side == 0 { theta } else { -theta }
}
fn stored_delta(theta: f64, delta: f64, cw: bool, base: f64, half: f64, radius: f64) -> f64 {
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
fn angle_shift(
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
fn arc(a: V, b: V, center: V, r: f64, cw: bool, n: V, positive: bool) -> f64 {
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
struct Endpoint {
    pos: Option<V>,
    prev: Option<V>,
    normal: V,
    quat: Q,
    prev_quat: Q,
    frame: Q,
    prev_frame: Q,
    delta: f64,
}
fn internal(es: &[Entity], a: usize, b: usize) -> bool {
    es[a][ent::PARENT] >= 0.0 && es[a][ent::PARENT] == es[b][ent::PARENT]
}
fn endpoint(es: &[Entity], id: usize, other: usize) -> Endpoint {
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
fn relative_angle(es: &[Entity], id: usize, e: Endpoint, point: V) -> f64 {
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

#[derive(Debug, PartialEq, Eq)]
pub enum StepError {
    InvalidPosition { row: usize },
    NonFinite,
    Unconverged,
}

// Starting conditions for testing the open-loop drive after the cable solve.
struct OpenLoopTrial {
    id: usize,
    // The rotor's phase against the field when the step starts, and how far
    // the field turns during the step.
    phase: f64,
    shift: f64,
    limit: f64,
    inertia: f64,
    // Torque needed to stop without cable load, and static friction limit.
    sticking: Option<(f64, f64)>,
    // Windings driven by a voltage-limited chopper, with the rotor angle,
    // field start and phase currents the step starts from.
    windings: Option<(Windings, f64, f64, (f64, f64))>,
}

// A position motor's state when the last step ended: its target and rotor
// angle and, for windings, its phase currents (NaN: none).
#[derive(Clone, Copy)]
struct FieldStart {
    target: f64,
    angle: f64,
}
const NO_FIELD: FieldStart = FieldStart { target: f64::NAN, angle: f64::NAN };

/// One continuing world, usable directly from native Rust as well as the C ABI.
pub struct PhysicsWorld {
    solver: solver::Workspace,
    saved_entities: Vec<Entity>,
    saved_cables: Vec<CableCheckpoint>,
    pub entities: Vec<Entity>,
    pub options: [f64; OPTIONS],
    cables: Vec<Cable>,
    children: Vec<Vec<usize>>,
    joints: Vec<Joint>,
    rows: Vec<Row>,
    shared: Vec<Vec<(usize, usize)>>,
    pub topology_version: u32,
    // Entities before the cable solve, restored when it is repeated.
    snapshot: Vec<Entity>,
    open_loop: Vec<OpenLoopTrial>,
    // Cable torque measured on a trial where static friction could not hold.
    breakaway_loads: Vec<(usize, f64)>,
    // Open-loop motors retried with a conservative field stiffness.
    conservative: Vec<usize>,
    // Motors whose step is re-run at this signed current limit.
    saturated: Vec<(usize, f64)>,
    // Each position motor's target and rotor angle when the last step ended
    // (NaN: none). The driver turns the field on from that target during the
    // next step, unless the host has since moved the rotor (a restored
    // checkpoint, a kinematic pose).
    field_starts: Vec<FieldStart>,
    // Phase currents each open-loop motor with windings ends this step with.
    end_currents: Vec<(usize, (f64, f64))>,
    // Reusable per-step scratch buffers for constraints().
    firsts: Vec<usize>,
    weights: Vec<f64>,
    kinematic: Vec<bool>,
    members: Vec<Vec<usize>>,
    contacts: line_contact::Contacts,
    /// Where lines are shown to bend, over more than the solver knows of.
    shown: line_contact::Contacts,
    shown_print: print_relief::Relief,
    bends: Vec<f64>,
    print: print_relief::Relief,
}
impl PhysicsWorld {
    /// Entity records and path records are prepared once by the scene adapter.
    pub fn new(mut entities: Vec<Entity>, paths: Vec<Vec<f64>>) -> Self {
        // Hosts keep views of the entities. Leave room for the one that
        // `step` adds for lines that touch something.
        entities.reserve_exact(1);
        let mut children = vec![Vec::new(); entities.len()];
        for (id, e) in entities.iter().enumerate() {
            // A parent link alone does not opt a member into body sync/inertia.
            // Negative membership order preserves the JS body-inertia fallback.
            if e[ent::PARENT] >= 0.0 && e[ent::MEMBER_ORDER] >= 0.0 {
                children[e[ent::PARENT] as usize].push(id);
            }
        }
        for ids in &mut children {
            ids.sort_by(|a, b| entities[*a][ent::MEMBER_ORDER].total_cmp(&entities[*b][ent::MEMBER_ORDER]));
        }
        let cables: Vec<Cable> = paths
            .into_iter()
            .map(|data| Cable {
                data,
                ratio: Vec::new(),
                slip: Vec::new(),
                tried: Vec::new(),
                strain: Vec::new(),
                reaction_valid: Vec::new(),
                wheels: Vec::new(),
                hyst_strain: 0.0,
                radial_flattening: None,
                strained_spool: None,
                init_storage_tension: 0.0,
                series_compliance: 0.0,
                spool_ends: [SpoolEnd::default(), SpoolEnd::default()],
            })
            .collect();
        let mut by_id = std::collections::BTreeMap::<u64, Vec<(usize, usize)>>::new();
        for (p, c) in cables.iter().enumerate() {
            for i in 0..c.count() {
                by_id
                    .entry(c.data[c.jo(i) + seg::ID] as u64)
                    .or_default()
                    .push((p, i));
            }
        }
        let shared = by_id
            .into_values()
            .filter(|owners| owners.len() > 1)
            .collect();
        let mut options = [0.0; OPTIONS];
        options[opt::SOLVER_DT] = f64::NAN;
        options[opt::BED_FRICTION] = f64::NAN;
        Self {
            solver: solver::Workspace::default(),
            saved_entities: Vec::new(),
            saved_cables: Vec::new(),
            entities,
            options,
            cables,
            children,
            joints: Vec::new(),
            rows: Vec::new(),
            shared,
            topology_version: 0,
            snapshot: Vec::new(),
            open_loop: Vec::new(),
            breakaway_loads: Vec::new(),
            conservative: Vec::new(),
            saturated: Vec::new(),
            field_starts: Vec::new(),
            end_currents: Vec::new(),
            firsts: Vec::new(),
            weights: Vec::new(),
            kinematic: Vec::new(),
            members: Vec::new(),
            contacts: line_contact::Contacts::default(),
            shown: line_contact::Contacts::default(),
            shown_print: print_relief::Relief::default(),
            bends: Vec::new(),
            print: print_relief::Relief::default(),
        }
    }
    /// Deep copy of all persistent state, for comparing solver variants from identical states.
    pub fn fork(&self) -> Self {
        let mut entities = Vec::with_capacity(self.entities.len() + 1);
        entities.extend_from_slice(&self.entities);
        Self {
            solver: solver::Workspace::default(),
            saved_entities: Vec::new(),
            saved_cables: Vec::new(),
            entities,
            options: self.options,
            cables: self.cables.clone(),
            children: self.children.clone(),
            joints: self.joints.clone(),
            rows: self.rows.clone(),
            shared: self.shared.clone(),
            topology_version: self.topology_version,
            snapshot: self.snapshot.clone(),
            open_loop: Vec::new(),
            breakaway_loads: Vec::new(),
            conservative: Vec::new(),
            saturated: self.saturated.clone(),
            field_starts: self.field_starts.clone(),
            end_currents: Vec::new(),
            firsts: Vec::new(),
            weights: Vec::new(),
            kinematic: Vec::new(),
            members: Vec::new(),
            contacts: self.contacts.clone(),
            shown: self.shown.clone(),
            shown_print: self.shown_print.clone(),
            bends: Vec::new(),
            print: self.print.clone(),
        }
    }
    /// Lets the lines touch the print bed, a block centred on the origin and
    /// solid from `top` down to the floor. None, the default, lets them pass
    /// through. Heights and extents are those of the centre of a line lying
    /// there. `friction` is the Coulomb coefficient of line against edge.
    /// While MERGE_JOINTS or SPLIT_JOINTS is on, lines touch nothing.
    pub fn set_line_contact(&mut self, bed: Option<Block>, friction: f64) {
        self.contacts.configure(bed, friction.max(0.0), &self.entities, &self.cables, &self.shared);
    }
    /// Where lines bend over things they touch, in order along each path:
    /// `OBSERVED` values each, the path, the segment, the point, and the
    /// tension just before and after it.
    pub fn line_contacts(&self) -> Vec<f64> {
        let mut out = Vec::new();
        self.contacts.observe(&mut out);
        out
    }
    /// Tells where lines must be shown to bend, over the bed and the print,
    /// whether or not the solver lets them touch. Takes the same values as
    /// `set_line_contact`, and changes nothing in the physics.
    pub fn show_line_contact(&mut self, bed: Option<Block>, friction: f64) {
        self.shown.configure(bed, friction.max(0.0), &self.entities, &self.cables, &self.shared);
    }
    /// Raises the print, given as (column, row, height) for each `CELL` that
    /// got higher. Column 0 and row 0 start at the origin.
    pub fn raise_print(&mut self, cells: &[f64]) {
        if let Some(block) = self.print.raise(cells) {
            self.contacts.beware(&block);
        }
    }
    pub fn clear_print(&mut self) {
        self.print = print_relief::Relief::default();
    }
    /// The same for `line_bends`, which has a print of its own.
    pub fn raise_shown_print(&mut self, cells: &[f64]) {
        if let Some(block) = self.shown_print.raise(cells) {
            self.shown.beware(&block);
        }
    }
    pub fn clear_shown_print(&mut self) {
        self.shown_print = print_relief::Relief::default();
        self.shown.forget();
    }
    /// Whether a line may be inside `block`. While none is near the print, the
    /// host need not raise it.
    pub fn lines_inside(&self, block: &Block) -> bool {
        self.contacts.inside(&self.cables, block)
    }
    /// Like `line_contacts`, without the tensions, for where lines are now and
    /// for the print that is shown. Lines that touch things in the solver go
    /// round them as they do there. Otherwise this is for the bed that
    /// `show_line_contact` set up, and lines keep to the way they went at the
    /// last call, so call this for each picture.
    pub fn line_bends(&mut self) -> &[f64] {
        if let Some(seen) = self.contacts.seen() {
            self.shown = seen;
        }
        self.shown.look(&self.entities, &self.cables, &self.shared, &self.shown_print);
        self.bends.clear();
        self.shown.observe(&mut self.bends);
        &self.bends
    }
    /// What `line_bends` found last.
    pub fn last_line_bends(&self) -> &[f64] {
        &self.bends
    }
    pub fn path_data(&mut self, index: usize) -> &mut [f64] {
        &mut self.cables[index].data
    }
    pub fn path_count(&self) -> usize {
        self.cables.len()
    }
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
    /// Export per-cable spool parameters, both spool ends' winding histories and the cable's
    /// state between steps for checkpointing, ECS re-prepare, or Native↔WASM backend transfer.
    pub fn export_spool_state(&self, index: usize) -> Vec<f64> {
        let Some(c) = self.cables.get(index) else {
            return Vec::new();
        };
        let kr_tag = c.radial_flattening.unwrap_or(-1.0);
        let strained_tag = match c.strained_spool {
            None => -1.0,
            Some(false) => 0.0,
            Some(true) => 1.0,
        };
        let mut touching = Vec::new();
        self.contacts.export(index, &mut touching);
        let mut out = vec![
            if touching.is_empty() { SPOOL_STATE_VERSION } else { TOUCHING_STATE_VERSION },
            kr_tag,
            strained_tag,
            c.init_storage_tension,
        ];
        for end in &c.spool_ends {
            out.push(f64::from(end.initialized));
            out.push(end.geom_stored);
            out.push(end.base_geom);
            out.push(end.base_rest);
            out.push(end.coils.len() as f64);
            for &(g, r) in &end.coils {
                out.push(g);
                out.push(r);
            }
        }
        out.push(c.slip.len() as f64);
        out.extend(&c.slip);
        out.push(c.strain.len() as f64);
        out.extend(&c.strain);
        out.push(c.hyst_strain);
        for wheel in &c.wheels {
            let (worn, travel, speed) = wheel.map_or((0.0, 0.0, 0.0), |w| (1.0, w.travel, w.speed));
            out.extend([worn, travel, speed]);
        }
        out.push(f64::from(c.reaction_valid.len() == c.count() && c.reaction_valid.iter().all(|&valid| valid)));
        out.extend(touching);
        out
    }
    /// Import winding history. Only set `reactions_restored` when the caller
    /// also restored the matching path buffer from a full checkpoint.
    pub fn import_spool_state(&mut self, index: usize, data: &[f64], reactions_restored: bool) -> bool {
        let Some(c) = self.cables.get_mut(index) else {
            return false;
        };
        if data.len() < 4 || ![2.0, SPOOL_STATE_VERSION, TOUCHING_BED_STATE_VERSION, TOUCHING_STATE_VERSION].contains(&data[0]) {
            return false;
        }
        if !data.iter().all(|v| v.is_finite()) {
            return false;
        }
        let radial_flattening = if data[1] < 0.0 { None } else { Some(data[1]) };
        let strained_spool = if data[2] < 0.0 {
            None
        } else {
            Some(data[2] != 0.0)
        };
        let init_storage_tension = data[3].max(0.0);
        let mut cursor = 4;
        let mut ends = [SpoolEnd::default(), SpoolEnd::default()];
        for end in &mut ends {
            if cursor + 5 > data.len() {
                return false;
            }
            end.initialized = data[cursor] != 0.0;
            end.geom_stored = data[cursor + 1];
            end.base_geom = data[cursor + 2];
            end.base_rest = data[cursor + 3];
            let count = data[cursor + 4];
            if count < 0.0 || count.fract() != 0.0 || count as usize > MAX_SPOOL_COILS {
                return false;
            }
            let n = count as usize;
            if end.base_geom < 0.0 && n > 0 {
                return false;
            }
            cursor += 5;
            if cursor + 2 * n > data.len() {
                return false;
            }
            end.coils = Vec::with_capacity(n);
            for k in 0..n {
                let g = data[cursor + 2 * k];
                let r = data[cursor + 2 * k + 1];
                if g <= 0.0 || r <= 0.0 {
                    return false;
                }
                end.coils.push((g, r));
            }
            cursor += 2 * n;
        }
        // A count-prefixed run of `data` at `cursor`.
        let run = |cursor: &mut usize| -> Option<Vec<f64>> {
            let count = *data.get(*cursor)?;
            // Compare as f64 first: a huge count would saturate the conversion and overflow the sum.
            if count < 0.0 || count.fract() != 0.0 || count > (data.len() - *cursor - 1) as f64 {
                return None;
            }
            *cursor += 1 + count as usize;
            Some(data[*cursor - count as usize..*cursor].to_vec())
        };
        let (Some(slip), Some(strain)) = (run(&mut cursor), run(&mut cursor)) else {
            return false;
        };
        let wheels_end = cursor + 1 + 3 * slip.len();
        let solved = if data[0] == 2.0 && data.len() == wheels_end {
            !strain.is_empty()
        } else if (data[0] == SPOOL_STATE_VERSION && data.len() == wheels_end + 1
            || data[0] >= TOUCHING_BED_STATE_VERSION && data.len() > wheels_end + 1)
            && matches!(data[wheels_end], 0.0 | 1.0)
        {
            data[wheels_end] == 1.0
        } else {
            return false;
        };
        let touching = data.get(wheels_end + 1..).unwrap_or_default();
        let Some(spans) = self.contacts.import(index, c, touching, data[0] == TOUCHING_BED_STATE_VERSION) else {
            return false;
        };
        let hyst_strain = data[cursor];
        let wheels = data[cursor + 1..wheels_end]
            .chunks(3)
            .map(|w| (w[0] != 0.0).then(|| Wheel { travel: w[1], speed: w[2], ..Wheel::default() }))
            .collect();
        c.slip = slip;
        // Full checkpoints can supply reactions in the path buffer. Winding
        // and strain history alone (for example after ECS re-prepare) cannot.
        c.reaction_valid.clear();
        c.reaction_valid.resize(c.count(), reactions_restored && solved);
        c.strain = strain;
        c.hyst_strain = hyst_strain;
        c.wheels = wheels;
        c.radial_flattening = radial_flattening;
        c.strained_spool = strained_spool;
        c.init_storage_tension = init_storage_tension;
        c.spool_ends = ends;
        self.contacts.restore(index, spans);
        true
    }
    /// Advances one full step or restores its starting state on numerical failure.
    pub fn step(&mut self, dt: f64) -> Result<(), StepError> {
        if let Some(row) = self
            .entities
            .iter()
            .position(|e| e[ent::HAS_POSITION] != 0.0 && !(e[ent::POSITION..ent::POSITION + 3].iter().all(|x| x.is_finite())))
        {
            return Err(StepError::InvalidPosition { row });
        }
        // A servo predicts its current limit before the solve, with
        // last step's cable torque. When the load changes, the drive the solve
        // ends with can exceed it: the step is then re-run with that motor on
        // its saturated branch. The motors are coupled through the cables (one
        // that yields loads the others), so each re-run tests every motor
        // again. Each motor can trigger one saturation retry. Open-loop
        // motors can also retry once for breakaway and once for field work.
        let all_closed = self.options[opt::ALL_CLOSED_LOOP] != 0.0;
        if !(dt * dt).is_finite() || (!self.options[opt::SOLVER_DT].is_nan() && !self.options[opt::SOLVER_DT].powi(2).is_finite()) {
            return Err(StepError::NonFinite);
        }
        let can_resize = self.options[opt::MERGE_JOINTS] != 0.0 || self.options[opt::SPLIT_JOINTS] != 0.0;
        if can_resize {
            self.contacts.forget();
            self.shown.forget();
        }
        let mut touching = !can_resize && self.contacts.find(&self.entities, &mut self.cables, &self.shared, &self.print, dt);
        let split = touching;
        if split {
            self.contacts.split(&mut self.cables, self.entities.len());
            self.entities.push(self.contacts.surface());
        }
        let (topology_version, options) = (self.topology_version, self.options);
        self.saved_entities.clone_from(&self.entities);
        self.saved_cables
            .resize_with(self.cables.len(), CableCheckpoint::default);
        for (saved, cable) in self.saved_cables.iter_mut().zip(&mut self.cables) {
            saved.save(cable);
            if can_resize {
                // Keep the host allocation alive while a trial can split a span.
                std::mem::swap(&mut cable.data, &mut saved.data);
            }
        }
        let result = loop {
            self.open_loop.clear();
            self.end_currents.clear();
            let result = self.advance(dt);
            if result.is_ok() {
                let mut retry = self.check_open_loop(dt);
                for (id, e) in self.entities.iter().enumerate() {
                    if !has(e, MOTOR) || e[ent::TORQUE_MODE] != 0.0 || e[ent::DRIVE_STIFFNESS] == 0.0
                        || !(all_closed || e[ent::CLOSED_LOOP] != 0.0)
                    {
                        continue;
                    }
                    let (torque, lo, hi) = (e[ent::DRIVE_TORQUE], e[ent::SERVO_DRIVE_MIN], e[ent::SERVO_DRIVE_MAX]);
                    if (torque < lo || torque > hi) && !self.saturated.iter().any(|s| s.0 == id) {
                        self.saturated.push((id, torque.clamp(lo, hi)));
                        retry = true;
                    }
                }
                if !retry {
                    break Ok(());
                }
            }
            // The host views the entity and path buffers: restore them in place.
            self.entities.clone_from(&self.saved_entities);
            for (saved, cable) in self.saved_cables.iter().zip(&mut self.cables) {
                saved.restore(cable);
            }
            (self.topology_version, self.options) = (topology_version, options);
            if result == Err(StepError::Unconverged) && touching {
                // Lines that neither stick nor slip on what they touch may
                // slide freely for one step. That must not stop the machine.
                touching = false;
                for entities in [&mut self.entities, &mut self.saved_entities] {
                    entities.last_mut().unwrap()[ent::FRICTION] = 0.0;
                }
                continue;
            }
            if result.is_err() {
                break result;
            }
        };
        if split {
            self.entities.pop();
        }
        if result.is_ok() {
            self.contacts.join(&mut self.cables);
            for id in 0..self.entities.len() {
                if has(&self.entities[id], MOTOR) {
                    let current = self.end_currents.iter().find(|c| c.0 == id).map_or((f64::NAN, f64::NAN), |c| c.1);
                    (self.entities[id][ent::WINDING_CURRENT], self.entities[id][ent::WINDING_CURRENT + 1]) = current;
                }
            }
            self.field_starts.clear();
            self.field_starts.extend((0..self.entities.len()).map(|id| {
                let e = &self.entities[id];
                if !has(e, MOTOR) || !has(e, SPOOL) || e[ent::HAS_ORIENTATION] == 0.0 || e[ent::TORQUE_MODE] != 0.0 {
                    return NO_FIELD;
                }
                let (_, reference, local) = spool_frame(&self.entities, id);
                FieldStart {
                    target: e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE],
                    angle: spool_angle(reference, local, v(e, ent::SPOOL_AXIS_LOCAL)),
                }
            }));
        } else {
            self.contacts.undo(&mut self.cables);
        }
        if can_resize {
            for (saved, cable) in self.saved_cables.iter_mut().zip(&mut self.cables) {
                if cable.data.len() == saved.data.len() {
                    saved.data.copy_from_slice(&cable.data);
                    std::mem::swap(&mut saved.data, &mut cable.data);
                }
            }
        }
        self.saturated.clear();
        self.conservative.clear();
        self.breakaway_loads.clear();
        result
    }

    fn check_open_loop(&mut self, dt: f64) -> bool {
        let mut retry = false;
        for trial in &self.open_loop {
            let OpenLoopTrial { id, phase, shift, limit, inertia, sticking, windings } = *trial;
            let e = &self.entities[id];
            let (orientation, _, _) = spool_frame(&self.entities, id);
            let speed = dot(v(e, ent::ANGULAR_VELOCITY), spool_axis(e, orientation));
            // The windings over the rotor's actual path, and the currents the
            // step ends with.
            let actual = windings.map(|(w, angle, start, current)| {
                drive(&w, current, angle, speed * dt, start, start + shift, dt)
            });
            if let Some(d) = actual {
                self.end_currents.push((id, d.current));
            }
            if let Some((stop, breakaway)) = sticking {
                // A trial that held the shaft tells us what the cable actually
                // pulled at rest. Use that load to estimate sliding friction.
                let load = e[ent::CABLE_LOAD_TORQUE];
                if (stop - load).abs() > breakaway {
                    self.breakaway_loads.push((id, load));
                    retry = true;
                    continue;
                }
            }
            if limit == 0.0 || self.saturated.iter().any(|s| s.0 == id) {
                continue;
            }
            // With a fixed command the field releases mean torque × sweep.
            // End-speed integration dissipates ½I(Δω)². Check the drive work
            // alone so a falling load can still accelerate the rotor. A
            // turning field is averaged over the phase the rotor sweeps
            // against it.
            // Windings are checked the same way against their mean torque
            // over the actual path.
            let sweep = speed * dt;
            let (mean, limit, damping) = match actual {
                Some(d) => (d.mean, d.bound, 0.0),
                None => (swept(limit, e[ent::POLE_PAIRS], phase, sweep - shift).0, limit, e[ent::MOTOR_DAMPING]),
            };
            let loss = 0.5 * inertia * (speed - e[ent::START_SPEED]).powi(2);
            if (e[ent::DRIVE_TORQUE] - mean) * sweep > loss + 1e-14 && !self.conservative.contains(&id) {
                self.conservative.push(id);
                retry = true;
                continue;
            }
            // Only the electromagnetic part is limited by holding torque.
            let field = e[ent::DRIVE_TORQUE] + damping * speed;
            if field.abs() > limit {
                self.saturated.push((id, limit.copysign(field)));
                retry = true;
            }
        }
        retry
    }

    fn advance(&mut self, dt: f64) -> Result<(), StepError> {
        self.sync_shared(None);
        self.previous();
        self.motors(dt, false);
        let free = self.integrate(dt)?;
        self.sync_bodies(false);
        let layering = self.options[opt::LAYERING] != 0.0;
        for c in &self.cables {
            swivel(c, &mut self.entities, layering);
        }
        for stage in [opt::UPDATE_ATTACHMENTS, opt::MERGE_JOINTS, opt::SPLIT_JOINTS, opt::HYBRID_LINK_STATES] {
            if self.options[stage] == 0.0 {
                continue;
            }
            for p in 0..self.cables.len() {
                let cable = &mut self.cables[p];
                match stage {
                    opt::UPDATE_ATTACHMENTS => update_attachments(
                        cable,
                        &mut self.entities,
                        layering,
                        self.options[opt::CLAMP_REST_LENGTH] != 0.0,
                    ),
                    opt::MERGE_JOINTS => merge(cable, &self.entities, layering, &mut self.topology_version),
                    opt::SPLIT_JOINTS => split(
                        cable,
                        &self.entities,
                        layering,
                        &mut self.options[opt::NEXT_ENTITY_ID],
                        &mut self.topology_version,
                    ),
                    opt::HYBRID_LINK_STATES => hybrid_states(cable, &mut self.entities, layering, self.options[opt::CLAMP_REST_LENGTH] != 0.0),
                    _ => unreachable!(),
                }
                self.sync_shared(Some(p));
            }
        }
        if self
            .cables
            .iter()
            .any(|c| (0..=c.count()).any(|i| c.data[c.lo(i) + link::KNOT_STATE] == 1.0))
        {
            self.topology_version += 1;
        }
        let solver_dt = if self.options[opt::SOLVER_DT].is_nan() {
            dt
        } else {
            self.options[opt::SOLVER_DT]
        };
        self.cache();
        self.friction(solver_dt);
        self.constraints(solver_dt)?;
        self.elongation_hysteresis(solver_dt);
        self.sync_bodies(true);
        self.velocities(dt, &free);
        solver::arrest_bed_rebound(&mut self.entities);
        solver::contact_friction(&mut self.entities, dt, self.options[opt::BED_FRICTION]);
        self.motors(dt, true);
        self.readback(dt);
        self.encoders();
        self.servo_states(dt);
        self.diagnostics();
        for e in &self.entities {
            if (e[ent::HAS_POSITION] != 0.0 && !e[ent::POSITION..ent::POSITION + 3].iter().all(|v| v.is_finite()))
                || (e[ent::HAS_ORIENTATION] != 0.0 && !e[ent::ORIENTATION..ent::ORIENTATION + 4].iter().all(|v| v.is_finite()))
                || !e[ent::CABLE_LOAD_DAMPING..=ent::CABLE_LOAD_STIFFNESS].iter().all(|v| v.is_finite())
                || (has(e, VEL | OMEGA) && !e[ent::VELOCITY..ent::ANGULAR_VELOCITY + 3].iter().all(|v| v.is_finite()))
                || (e[ent::HAS_ENCODER] != 0.0 && !e[ent::ENCODER_ANGLE].is_finite())
                || (has(e, MOTOR) && !e[ent::DRIVE_TORQUE].is_finite())
            {
                return Err(StepError::NonFinite);
            }
        }
        Ok(())
    }
    fn sync_shared(&mut self, source: Option<usize>) {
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
    fn previous(&mut self) {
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
    fn integrate(&mut self, dt: f64) -> Result<Vec<(usize, Q)>, StepError> {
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
    fn sync_bodies(&mut self, mounted_only: bool) {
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
    fn cache(&mut self) {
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
    fn velocities(&mut self, dt: f64, free: &[(usize, Q)]) {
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

fn project_spool(e: &mut Entity) {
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

fn segment_tension(c: &Cable, i: usize, es: &[Entity], layering: bool) -> f64 {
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

fn sync_cable_spools(c: &mut Cable, es: &[Entity], layering: bool) {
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

/// Turns each swivel pulley's fork about its entry axis towards the line
/// leaving it: the wheel centre sits one radius from the entry point, in the
/// plane of the axis and the leaving line's far end.
fn swivel(c: &Cable, es: &mut [Entity], layering: bool) {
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

fn update_attachments(c: &mut Cable, es: &mut [Entity], layering: bool, clamp: bool) {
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

fn point_tangent(point: V, center: V, r: f64, n: V, cw: bool, first: bool) -> V {
    let b = basis(n);
    lift(
        circle_point(project(point, center, b), [0.0; 2], r, cw, first),
        center,
        b,
    )
}
fn sphere_tangents(a: V, ra: f64, cwa: bool, b: V, rb: f64, cwb: bool, n: V) -> (V, V) {
    let basis = basis(n);
    let offset = dot(sub(b, a), basis.n);
    let (ta, tb) = circle_circle([0.0; 2], ra, cwa, project(b, a, basis), rb, cwb);
    (
        lift(ta, a, basis),
        add(lift(tb, a, basis), scale(basis.n, offset)),
    )
}
fn transition_threshold(c: &Cable) -> f64 {
    if c.data[path::HALF_WIDTH] > EPS {
        (0.25 * c.data[path::HALF_WIDTH]).max(1e-6)
    } else {
        1e-6
    }
}
fn hybrid_states(c: &mut Cable, es: &mut [Entity], layering: bool, clamp: bool) {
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
fn merge(c: &mut Cable, es: &[Entity], layering: bool, version: &mut u32) {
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
fn split(c: &mut Cable, es: &[Entity], layering: bool, next_id: &mut f64, version: &mut u32) {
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

pub(super) fn inverse_tensor(m: [f64; 9]) -> [f64; 9] {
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
impl PhysicsWorld {
    fn aggregate_inertia(&self, body: usize) -> Entity {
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
    fn reaction(&mut self, id: usize, axis: V, value: f64, dt: f64, rotation: bool, rotor: f64) {
        let parent = self.entities[id][ent::PARENT];
        if parent < 0.0 || value.abs() <= 1e-12 {
            return;
        }
        let body = parent as usize;
        let moi = self.aggregate_inertia(body);
        if rotation {
            let inertia = axis_inertia(&moi, q(&moi, ent::ORIENTATION), axis);
            if self.entities[body][ent::HAS_ORIENTATION] != 0.0 && inertia > 1e-12 && rotor > 1e-12 {
                let orient = qnorm(mul(
                    axis_angle(axis, -value * (rotor / inertia)),
                    q(&self.entities[body], ent::ORIENTATION),
                ));
                put_q(&mut self.entities[body], ent::ORIENTATION, orient);
            }
        } else if has(&self.entities[body], OMEGA) {
            let omega = add(
                v(&self.entities[body], ent::ANGULAR_VELOCITY),
                world_inverse(&moi, scale(axis, -value * dt)),
            );
            put_v(&mut self.entities[body], ent::ANGULAR_VELOCITY, omega);
        }
    }
    fn servo_speedup(&self) -> f64 {
        let s = self.options[opt::SERVO_SPEEDUP];
        if s.is_nan() { 1.0 } else { s.max(1.0) }
    }
    fn motors(&mut self, dt: f64, torque_mode: bool) {
        let speedup = self.servo_speedup();
        for id in 0..self.entities.len() {
            if !torque_mode {
                self.entities[id][ent::SERVO_PRESCRIBED] = 0.0;
            }
            let e = &self.entities[id];
            if !has(e, MOTOR)
                || !has(e, SPOOL)
                || !has(e, OMEGA)
                || !has(e, INERTIA)
                || e[ent::HAS_ORIENTATION] == 0.0
                || (e[ent::TORQUE_MODE] != 0.0) != torque_mode
            {
                continue;
            }
            let e = *e;
            let (orientation, reference, local) = spool_frame(&self.entities, id);
            let angle = spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL));
            let axis = spool_axis(&e, orientation);
            let omega = dot(v(&e, ent::ANGULAR_VELOCITY), axis);
            let inertia = axis_inertia(&e, orientation, axis);
            let closed = e[ent::CLOSED_LOOP] != 0.0 || self.options[opt::ALL_CLOSED_LOOP] != 0.0;
            if inertia <= if torque_mode { 0.0 } else { 1e-12 } {
                continue;
            }
            let valid_dt = dt.is_finite() && dt > 0.0;
            let target = e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE];
            let perfect = closed && speedup == f64::INFINITY;
            let servo_drive = if closed && !perfect { ServoDrive::of(&e, speedup) } else { None };
            if perfect && !torque_mode {
                // Perfect tracking: the rotor turns to its target through the
                // step at an even rate, and the cable solve cannot turn it
                // (`ent::SERVO_PRESCRIBED`, as a torque-mode rotor). Its drive
                // torque is what that takes (`servo_states`).
                let turn = if valid_dt { (target - unwrap(target, angle)) / dt } else { 0.0 };
                let next = add(v(&e, ent::ANGULAR_VELOCITY), scale(axis, turn - omega));
                let m = &mut self.entities[id];
                put_v(m, ent::ANGULAR_VELOCITY, next);
                m[ent::SERVO_PRESCRIBED] = 1.0;
                m[ent::SERVO_ENGAGED] = 0.0;
                m[ent::START_SPEED] = omega;
                m[ent::MOTOR_STIFFNESS] = 0.0;
                m[ent::PASSIVE_DAMPING_DT2] = 0.0;
                m[ent::DRIVE_STIFFNESS] = 0.0;
                if valid_dt {
                    self.reaction(id, axis, inertia * (turn - omega) / dt, dt, false, inertia);
                }
                if e[ent::PARENT] >= 0.0 {
                    let new = spool_compose(reference, v(&e, ent::SPOOL_AXIS_LOCAL), angle + dot(next, axis) * dt);
                    put_q(&mut self.entities[id], ent::LOCAL_ORIENTATION, new);
                    let orient = qnorm(mul(q(&self.entities[e[ent::PARENT] as usize], ent::ORIENTATION), new));
                    put_q(&mut self.entities[id], ent::ORIENTATION, orient);
                }
                continue;
            }
            // The driver issues its steps through the step, not all at its
            // start: the field turns at an even rate from last step's target
            // to this one. Without one (a new world, a motor leaving torque
            // mode, a rotor the host has moved) it is at this one throughout.
            let last = match self.field_starts.get(id) {
                Some(&f) if valid_dt && f.target.is_finite() && f.angle == angle => f,
                _ => FieldStart { target, ..NO_FIELD },
            };
            let start = last.target;
            let housing = if e[ent::PARENT] >= 0.0 {
                let moi = self.aggregate_inertia(e[ent::PARENT] as usize);
                dot(axis, world_inverse(&moi, axis)).max(0.0)
            } else {
                0.0
            };
            // Angle per torque over one step for the rotor against its housing.
            let compliance = dt * dt * (1.0 / inertia + housing);
            // Passive rotor losses (M4–M6) act in every mode; only the drive
            // differs. Absent attributes are NaN and take these defaults.
            let or = |x: f64, default: f64| if x.is_nan() { default } else { x };
            let windage = or(e[ent::WINDAGE], e[ent::MOTOR_DAMPING] * 1e-3);
            let coulomb = or(e[ent::COULOMB_FRICTION], 0.002 * e[ent::HOLDING_TORQUE]);
            let stiction = or(e[ent::STICTION_TORQUE], 0.003 * e[ent::HOLDING_TORQUE]);
            let stribeck = or(e[ent::STICTION_SPEED], 1.0);
            let (cog, periods) = (or(e[ent::COGGING_TORQUE], 0.01 * e[ent::HOLDING_TORQUE]), or(e[ent::COGGING_PERIODS], e[ent::POLE_PAIRS]));
            // The drive's torque k_t·I and, in position modes, its stiffness
            // ∂τ/∂θ, which the spool's step and the cable solve both treat
            // implicitly. The servo's current limit is applied below.
            let mut trial_windings = None;
            // A servo drive's velocity limit in torque mode, as a damper (N·m·s/rad at the spool).
            let mut limiting = 0.0;
            let (drive, stiffness) = if torque_mode {
                self.entities[id][ent::SERVO_ENGAGED] = 0.0;
                if perfect {
                    (e[ent::TARGET_TORQUE], 0.0)
                } else if let Some(s) = servo_drive {
                    let (command, damper) = servo_torque_command(&s, e[ent::TARGET_TORQUE], omega);
                    let (g, _) = s.lag(dt);
                    let held = if e[ent::SERVO_TORQUE].is_finite() { e[ent::SERVO_TORQUE] } else { 0.0 };
                    limiting = s.gear * s.gear * (1.0 - g) * damper;
                    (s.gear * ((1.0 - g) * command + g * held), 0.0)
                } else {
                    // Back-EMF: the current, and so the torque, falls with speed.
                    let speed = e[ent::MAX_SPEED].max(1e-6);
                    let droop = (1.0 - omega.abs() / speed).clamp(0.0, 1.0);
                    (e[ent::TARGET_TORQUE] * droop - (e[ent::HOLDING_TORQUE] / speed) * omega, 0.0)
                }
            } else if let Some(s) = servo_drive {
                self.servo_drive(id, &s, target, angle, omega, dt)
            } else if closed {
                self.servo(id, target, angle, inertia, dt)
            } else {
                self.entities[id][ent::SERVO_ENGAGED] = 0.0;
                // Open loop: the rotor sits in a detent of the stator field and
                // skips to the next one when pulled past its holding torque.
                // The detent torque is averaged over the electrical phase the
                // rotor sweeps against the turning field this step: sampled
                // once per step, a slipping rotor would alias the field into a
                // net drive and spin away, and a field jumped to its end would
                // pull a fast rotor back by the steps it takes during the step.
                let sweep = if valid_dt { omega * dt - (target - start) } else { 0.0 };
                let limit = e[ent::HOLDING_TORQUE].max(0.0) * self.options[opt::OPEN_LOOP_TORQUE_SCALE].max(0.0);
                let poles = e[ent::POLE_PAIRS];
                let phase = wrap(angle - start);
                // Windings on a voltage-limited driver replace the ideal
                // current source and the damping that stood in for back-EMF.
                let windings = if valid_dt { self.windings(id, limit) } else { None };
                let predicted = windings.map(|w| {
                    // The windings' currents are state (and so in checkpoints):
                    // they do not jump when the host moves the rotor.
                    let stored = (e[ent::WINDING_CURRENT], e[ent::WINDING_CURRENT + 1]);
                    let current = if stored.0.is_finite() && stored.1.is_finite() { stored } else { w.commanded(start) };
                    (w, current, drive(&w, current, angle, omega * dt, start, target, dt))
                });
                let (field, k) = if let Some(&(_, bounded)) = self.saturated.iter().find(|s| s.0 == id) {
                    (bounded, 0.0)
                } else if let Some((w, current, d)) = predicted {
                    if self.conservative.contains(&id) {
                        // As below, with the field the currents make now.
                        let k = 0.5 * d.bound * poles.abs();
                        let p = w.poles * angle;
                        (w.kt * (current.1 * cos(p) - current.0 * sin(p)) - k * sweep, k)
                    } else {
                        (d.mean, d.stiffness)
                    }
                } else if self.conservative.contains(&id) {
                    // |dτ/dθ| ≤ limit·p, so the exact mean over any sweep s
                    // differs from the initial torque by at most limit·p·|s|/2.
                    // The resulting work cannot exceed the field energy released.
                    let k = 0.5 * limit * poles.abs();
                    (-limit * sin(poles * phase) - k * sweep, k)
                } else {
                    // Linearize the midpoint phase: it moves half as far
                    // as the endpoint. Keep the predicted sinc factor fixed.
                    let (mean, slope) = swept(limit, poles, phase, sweep);
                    (mean, 0.5 * slope)
                };
                if let Some((w, current, _)) = predicted {
                    trial_windings = Some((w, angle, start, current));
                    (field, k)
                } else {
                    // Damping must oppose the accepted speed even on a reversal.
                    let damping = if valid_dt { e[ent::MOTOR_DAMPING] / dt } else { 0.0 };
                    (field - e[ent::MOTOR_DAMPING] * omega, k + damping)
                }
            };
            let (delta, drive) = if torque_mode {
                self.entities[id][ent::DRIVE_TORQUE] = drive;
                let drive = drive - cog * sin(periods * angle);
                // The cable, velocity limit and windage are implicit in the
                // end speed. Freeze only the Stribeck magnitude, never the
                // sign of the drag: its work must be non-positive even if
                // the motor stops or the load reverses it within one step.
                let stiffness = e[ent::CABLE_LOAD_STIFFNESS].max(0.0);
                let damping = if stiffness > 0.0 { e[ent::CABLE_LOAD_DAMPING] } else { 0.0 };
                let torque = drive + e[ent::CABLE_LOAD_TORQUE] + (damping + limiting) * omega;
                let drag = windage * omega.abs();
                let effective = inertia + dt * (damping + limiting + drag + dt * stiffness);
                let free = (inertia * omega + dt * torque) / effective;
                let dry = coulomb + if stribeck > 0.0 { stiction * (-omega.abs() / stribeck).exp() } else { 0.0 };
                // Solve x + (dt/effective) dry x/(x + eps) = |free|.
                // Use the conjugate root near rest to avoid cancellation.
                let eps = 1e-3;
                let b = eps + dt * dry / effective - free.abs();
                let root = (b * b + 4.0 * eps * free.abs()).sqrt();
                let speed = if b > 0.0 { 2.0 * eps * free.abs() / (root + b) } else { (root - b) * 0.5 };
                let end = speed.copysign(free);
                let delta = end - omega;
                let drive = drive - (drag + dry / (speed + eps)) * end - limiting * delta;
                if let Some(s) = servo_drive {
                    // The current the step ends with, and the drive's mean torque.
                    let (command, _) = servo_torque_command(&s, e[ent::TARGET_TORQUE], omega + delta);
                    let (g, decay) = s.lag(dt);
                    let m = &mut self.entities[id];
                    let held = if m[ent::SERVO_TORQUE].is_finite() { m[ent::SERVO_TORQUE] } else { 0.0 };
                    m[ent::DRIVE_TORQUE] = s.gear * ((1.0 - g) * command + g * held);
                    m[ent::SERVO_TORQUE] = command + (held - command) * decay;
                }
                (delta, drive)
            } else {
                // Linearly implicit Euler on the rotor's angle relative to its
                // housing: the cable solve sees the same stiffness (see
                // `constraints`), so steady torque balance is exact, and a stiff
                // motor stays stable even when its housing is a light body.
                // The losses are a damper c whose c/dt joins the stiffness: they
                // are −c·ω at the new speed, in this step and in the cable solve,
                // so they never drive the rotor. c is their law's secant at the
                // speed the rotor ends the step with, given last step's cable
                // torque (`ent::CABLE_LOAD_TORQUE`), or a stiff damper while they can hold it
                // (stiction).
                let sweep = if valid_dt { omega * dt } else { 0.0 };
                let (cogging, _) = swept(cog, periods, angle, sweep);
                let measured = self.breakaway_loads.iter().find(|s| s.0 == id);
                let load = measured.map_or(e[ent::CABLE_LOAD_TORQUE], |s| s.1);
                let losses = |drive: f64, k: f64| {
                    if !valid_dt {
                        return 0.0;
                    }
                    let reach = compliance / (1.0 + k * compliance);
                    let free = omega + reach * (drive + cogging + load) / dt;
                    damper(windage * omega.abs(), coulomb, stiction, stribeck, free, reach / dt)
                };
                let mut c = losses(drive, stiffness);
                let (drive, stiffness) = if closed {
                    // The current limit applies to the drive torque at the end
                    // of the step, with the losses, cogging and the cable's
                    // torque. Then the rotor's velocity change is continuous
                    // where the limit engages: a strong servo (stiffness ·
                    // compliance ≳ 4, e.g. 1 Nm at 2 ms) testing its command
                    // instead jumps across its linear band in one step and
                    // limit-cycles between the two current limits.
                    // A servo drive's limits (`servo_drive`), or the holding torque.
                    let limit = e[ent::HOLDING_TORQUE].max(0.0);
                    let (lo, hi) = if servo_drive.is_some() {
                        (self.entities[id][ent::SERVO_DRIVE_MIN], self.entities[id][ent::SERVO_DRIVE_MAX])
                    } else {
                        (-limit, limit)
                    };
                    (self.entities[id][ent::SERVO_DRIVE_MIN], self.entities[id][ent::SERVO_DRIVE_MAX]) = (lo, hi);
                    let k = stiffness + if valid_dt { c / dt } else { 0.0 };
                    let end = drive
                        - stiffness * compliance * (drive + cogging - c * omega + e[ent::CABLE_LOAD_TORQUE])
                            / (1.0 + k * compliance);
                    let forced = self.saturated.iter().find(|s| s.0 == id).map(|s| s.1);
                    let saturated = forced.is_some() || end < lo || end > hi;
                    let end = forced.unwrap_or(end).clamp(lo, hi);
                    // Integrate only while the current is not limited (anti-windup).
                    // A servo drive's integrator follows the step (`servo_states`).
                    if !saturated && valid_dt && servo_drive.is_none() {
                        let e = &mut self.entities[id];
                        let ki = limit * e[ent::POLE_PAIRS] / SERVO_INTEGRAL_TIME;
                        e[ent::SERVO_INTEGRAL_TORQUE] = (e[ent::SERVO_INTEGRAL_TORQUE] + ki * e[ent::SERVO_ERROR] * dt).clamp(-limit, limit);
                    }
                    if saturated {
                        c = losses(end, 0.0);
                        (end, 0.0)
                    } else {
                        (drive, stiffness)
                    }
                } else {
                    (drive, stiffness)
                };
                if !closed && valid_dt {
                    let breakaway = (coulomb + stiction).max(0.0);
                    let sticking = if measured.is_none() && breakaway > 0.0 && c == breakaway / STICK_CREEP {
                        let at_rest = drive + stiffness * sweep - cog * sin(periods * angle);
                        Some((-omega * dt / compliance - at_rest, breakaway))
                    } else {
                        None
                    };
                    self.open_loop.push(OpenLoopTrial {
                        id, inertia, sticking,
                        phase: wrap(angle - start),
                        shift: target - start,
                        limit: e[ent::HOLDING_TORQUE].max(0.0) * self.options[opt::OPEN_LOOP_TORQUE_SCALE].max(0.0),
                        windings: trial_windings,
                    });
                }
                let passive = if valid_dt { c / dt } else { 0.0 };
                let stiffness = if valid_dt { stiffness + passive } else { 0.0 };
                let e = &mut self.entities[id];
                e[ent::MOTOR_STIFFNESS] = stiffness;
                // Passive angular damping persists when the drive saturates.
                e[ent::PASSIVE_DAMPING_DT2] = passive * dt * dt;
                // The drive's torque at the end of the step is read back after
                // the solve (`ent::DRIVE_TORQUE`, see `readback`).
                e[ent::DRIVE_TORQUE] = drive;
                e[ent::DRIVE_STIFFNESS] = if valid_dt { stiffness - passive } else { 0.0 };
                e[ent::START_SPEED] = omega;
                // Cogging is its mean over the angle the rotor will sweep this
                // step, the cable's torque included (a fixed point), and has no
                // tangent: then its work is its potential's change (with
                // θ += ω_end·dt a free rotor's step loses ½I·Δω², never gains),
                // and a rotor held by the cable feels it at its angle.
                // Where the fixed point does not settle (strong, fine cogging
                // on a light rotor), bisection finds it: the mean is within
                // ±cog, so base ± cog brackets it.
                let effective = inertia * (1.0 + stiffness * compliance);
                let base = drive - c * omega;
                let residual = |torque: f64| {
                    let sweep = (omega + (torque + e[ent::CABLE_LOAD_TORQUE]) * dt / effective) * dt;
                    base + swept(cog, periods, angle, sweep).0 - torque
                };
                let tolerance = 1e-15 * cog.abs();
                let mut torque = base + cogging;
                let mut settled = false;
                for _ in 0..8 {
                    let step = residual(torque);
                    torque += step;
                    settled = step.abs() <= tolerance;
                    if settled {
                        break;
                    }
                }
                if !settled {
                    let (mut lo, mut hi) = (base - cog.abs(), base + cog.abs());
                    while hi - lo > tolerance {
                        torque = 0.5 * (lo + hi);
                        if torque <= lo || torque >= hi {
                            break;
                        }
                        if residual(torque) > 0.0 {
                            lo = torque;
                        } else {
                            hi = torque;
                        }
                    }
                }
                (torque * dt / effective, torque)
            };
            let next = add(v(&self.entities[id], ent::ANGULAR_VELOCITY), scale(axis, delta));
            put_v(&mut self.entities[id], ent::ANGULAR_VELOCITY, next);
            // The housing on a moving body takes the torque the rotor received.
            let applied = if torque_mode || !valid_dt { drive } else { delta * inertia / dt };
            self.reaction(id, axis, applied, dt, false, inertia);
            if e[ent::PARENT] >= 0.0 {
                let new = spool_compose(reference, v(&e, ent::SPOOL_AXIS_LOCAL), angle + dot(next, axis) * dt);
                put_q(&mut self.entities[id], ent::LOCAL_ORIENTATION, new);
                let orient = qnorm(mul(q(&self.entities[e[ent::PARENT] as usize], ent::ORIENTATION), new));
                put_q(&mut self.entities[id], ent::ORIENTATION, orient);
            }
        }
    }
    /// An open-loop motor's windings and driver, making `holding` at its
    /// chopper current, or None for an ideal current source.
    fn windings(&self, id: usize, holding: f64) -> Option<Windings> {
        let e = &self.entities[id];
        Windings::of(holding, e[ent::POLE_PAIRS], e[ent::DRIVE_CURRENT], e[ent::PHASE_RESISTANCE], e[ent::PHASE_INDUCTANCE], e[ent::SUPPLY_VOLTAGE])
            .map(|w| w.with_core_loss(e[ent::CORE_LOSS_RESISTANCE]))
    }
    /// A closed-loop stepper: a current-limited PID servo on the multi-turn
    /// encoder angle, tuned from the motor itself. Full current (the holding
    /// torque) is reached about one electrical radian off target, the rotor
    /// alone is critically damped, and the integrator pulls a loaded motor back
    /// to target. Overpowered, it yields and later returns: it never loses
    /// steps. Returns the commanded torque and its stiffness ∂τ/∂θ; `motors`
    /// limits the current and advances the integrator.
    fn servo(&mut self, id: usize, target: f64, angle: f64, inertia: f64, dt: f64) -> (f64, f64) {
        let measured = self.servo_measure(id, target, angle);
        let e = &mut self.entities[id];
        let error = target - measured;
        let kp = e[ent::HOLDING_TORQUE].max(0.0) * e[ent::POLE_PAIRS];
        let kd = 2.0 * (kp * inertia).sqrt();
        let valid_dt = dt.is_finite() && dt > 0.0;
        let rate = if valid_dt { (error - e[ent::SERVO_ERROR]) / dt } else { 0.0 };
        let command = kp * error + e[ent::SERVO_INTEGRAL_TORQUE] + kd * rate;
        e[ent::SERVO_ERROR] = error;
        (command, if valid_dt { kp + kd / dt } else { 0.0 })
    }
    /// A closed-loop motor's measured angle: its multi-turn encoder, or its
    /// rotor's angle nearest the target.
    fn servo_measure(&mut self, id: usize, target: f64, angle: f64) -> f64 {
        let encoded = self.entities[id][ent::HAS_ENCODER] != 0.0 && self.entities[id][ent::ENCODER_ANGLE].is_finite();
        if self.entities[id][ent::SERVO_ENGAGED] == 0.0 {
            // Engaging calibrates the encoder to the step position the rotor
            // holds, to the nearest electrical cycle, then tracks it multi-turn.
            let e = &mut self.entities[id];
            let cycle = TAU / (e[ent::POLE_PAIRS] + 0.5).floor().abs().max(1.0);
            e[ent::MISSED_STEP_ENCODER_OFFSET] = if encoded { ((e[ent::ENCODER_ANGLE] - target) / cycle + 0.5).floor() * cycle } else { 0.0 };
            e[ent::SERVO_INTEGRAL_TORQUE] = 0.0;
            e[ent::SERVO_ERROR] = 0.0;
            e[ent::SERVO_ENGAGED] = 1.0;
        }
        let e = &self.entities[id];
        if encoded { e[ent::ENCODER_ANGLE] - e[ent::MISSED_STEP_ENCODER_OFFSET] } else { unwrap(target, angle) }
    }
    /// A closed-loop motor on a servo drive, in position mode: the position
    /// loop's velocity (P, limited) drives the velocity loop (PI) whose torque
    /// the current loop follows with a lag. As an ODrive taking step and
    /// direction, without feedforward. Returns its mean torque over the step
    /// (at the spool) with the rotor keeping its speed, and its stiffness
    /// ∂τ/∂θ for the step's end angle, whose speed changes by its change
    /// over dt; records its limits for `motors`.
    fn servo_drive(&mut self, id: usize, s: &ServoDrive, target: f64, angle: f64, omega: f64, dt: f64) -> (f64, f64) {
        let measured = self.servo_measure(id, target, angle);
        let e = &mut self.entities[id];
        let error = target - measured;
        e[ent::SERVO_ERROR] = error;
        let held = if e[ent::SERVO_TORQUE].is_finite() { e[ent::SERVO_TORQUE] } else { 0.0 };
        let (lo, hi) = s.bounds(s.gear * omega);
        let valid_dt = dt.is_finite() && dt > 0.0;
        let (g, _) = if valid_dt { s.lag(dt) } else { (1.0, 1.0) };
        let mean = |torque: f64| s.gear * ((1.0 - g) * torque + g * held);
        (e[ent::SERVO_DRIVE_MIN], e[ent::SERVO_DRIVE_MAX]) = (mean(lo), mean(hi));
        if !valid_dt {
            return (mean(held), 0.0);
        }
        // Linearized about the rotor keeping its speed through the step,
        // as `motors` integrates it: the stiffness takes the rest.
        // The integrator integrates over the step (backward Euler, as the
        // drive's own much shorter period): it joins the velocity gain.
        let coasting = error - omega * dt;
        let tracking = (s.pos_gain * s.gear * coasting).abs() <= s.velocity;
        let gain = s.vel_gain + s.integrator * dt;
        let command = gain * (s.velocity_command(coasting) - s.gear * omega) + e[ent::SERVO_INTEGRAL_TORQUE];
        let stiffness = s.gear * s.gear * (1.0 - g) * gain * (if tracking { s.pos_gain } else { 0.0 } + 1.0 / dt);
        (mean(command), stiffness)
    }
    /// After a step: a servo drive's current and velocity integrator follow
    /// the rotor's end state (ODrive's integrator decays while the current
    /// is limited), and a perfect servo reports the torque it took.
    fn servo_states(&mut self, dt: f64) {
        if !(dt.is_finite() && dt > 0.0) {
            return;
        }
        let speedup = self.servo_speedup();
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if !has(e, MOTOR) || !has(e, SPOOL) || !has(e, OMEGA) || !has(e, INERTIA)
                || e[ent::HAS_ORIENTATION] == 0.0 || e[ent::TORQUE_MODE] != 0.0
                || !(e[ent::CLOSED_LOOP] != 0.0 || self.options[opt::ALL_CLOSED_LOOP] != 0.0)
            {
                continue;
            }
            let e = *e;
            let (orientation, reference, local) = spool_frame(&self.entities, id);
            let axis = spool_axis(&e, orientation);
            let omega = dot(v(&e, ent::ANGULAR_VELOCITY), axis);
            if e[ent::SERVO_PRESCRIBED] != 0.0 {
                let inertia = axis_inertia(&e, orientation, axis);
                self.entities[id][ent::DRIVE_TORQUE] = inertia * (omega - e[ent::START_SPEED]) / dt - e[ent::CABLE_LOAD_TORQUE];
                continue;
            }
            let Some(s) = ServoDrive::of(&e, speedup) else { continue };
            if e[ent::SERVO_ENGAGED] == 0.0 {
                continue;
            }
            let target = e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE];
            let angle = spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL));
            let encoded = e[ent::HAS_ENCODER] != 0.0 && e[ent::ENCODER_ANGLE].is_finite();
            let measured = if encoded { e[ent::ENCODER_ANGLE] - e[ent::MISSED_STEP_ENCODER_OFFSET] } else { unwrap(target, angle) };
            let slip = s.velocity_command(target - measured) - s.gear * omega;
            let command = (s.vel_gain + s.integrator * dt) * slip + e[ent::SERVO_INTEGRAL_TORQUE];
            let (lo, hi) = s.bounds(s.gear * omega);
            let limited = command.abs() > s.current * s.kt;
            let command = command.clamp(lo, hi);
            let (_, decay) = s.lag(dt);
            let m = &mut self.entities[id];
            let held = if m[ent::SERVO_TORQUE].is_finite() { m[ent::SERVO_TORQUE] } else { 0.0 };
            m[ent::SERVO_TORQUE] = command + (held - command) * decay;
            m[ent::SERVO_INTEGRAL_TORQUE] = if limited {
                m[ent::SERVO_INTEGRAL_TORQUE] * SERVO_INTEGRATOR_DECAY.powf(dt / SERVO_TICK)
            } else {
                m[ent::SERVO_INTEGRAL_TORQUE] + s.integrator * dt * slip
            };
        }
    }
    /// A position motor's drive torque at the end of the step (`ent::DRIVE_TORQUE`):
    /// evaluate its linear law at the accepted end angle.
    fn readback(&mut self, dt: f64) {
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if !has(e, MOTOR) || e[ent::TORQUE_MODE] != 0.0 || e[ent::DRIVE_STIFFNESS] == 0.0 {
                continue;
            }
            let (orientation, _, _) = spool_frame(&self.entities, id);
            let omega = dot(v(e, ent::ANGULAR_VELOCITY), spool_axis(e, orientation));

            let e = &mut self.entities[id];
            e[ent::DRIVE_TORQUE] -= e[ent::DRIVE_STIFFNESS] * (omega - e[ent::START_SPEED]) * dt;
        }
    }
    fn encoders(&mut self) {
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if e[ent::HAS_ORIENTATION] == 0.0 || e[ent::HAS_ENCODER] == 0.0 {
                continue;
            }
            let e = *e;
            let (axis, angle) = if has(&e, SPOOL) {
                let (orientation, reference, local) = spool_frame(&self.entities, id);
                (
                    spool_axis(&e, orientation),
                    spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL)),
                )
            } else {
                let mut axis = v(&e, ent::ENCODER_AXIS);
                if dot(axis, axis) <= 1e-12 {
                    axis = v(&self.options, opt::DEFAULT_PLANE_NORMAL);
                }
                axis = norm(axis);
                (
                    axis,
                    orientation_angle(
                        world_quat(&self.entities, id).unwrap_or(q(&e, ent::ORIENTATION)),
                        axis,
                        1e-12,
                    ),
                )
            };
            // Like a fast-sampled encoder: follow the shaft pose turn by turn.
            if angle.is_finite() {
                self.entities[id][ent::ENCODER_ANGLE] = unwrap(e[ent::ENCODER_ANGLE], angle);
                put_v(&mut self.entities[id], ent::ENCODER_AXIS, axis);
            }
        }
    }
    fn diagnostics(&mut self) {
        for id in 0..self.entities.len() {
            let e = &self.entities[id];
            if !has(e, MOTOR) || !has(e, SPOOL) {
                continue;
            }
            let e = *e;
            // MISSED_STEPS counts slips (electrical cycles the rotor fell into
            // another detent, in either direction); CURRENT_MISSED_STEPS is the
            // signed net offset.
            let old = if e[ent::MISSED_STEPS].is_finite() {
                (e[ent::MISSED_STEPS] + 0.5).floor().max(0.0)
            } else {
                0.0
            };
            // Torque mode and closed-loop servos do not lose steps.
            if e[ent::TORQUE_MODE] != 0.0 || e[ent::CLOSED_LOOP] != 0.0 || self.options[opt::ALL_CLOSED_LOOP] != 0.0 {
                self.entities[id][ent::CURRENT_MISSED_STEPS] = 0.0;
                self.entities[id][ent::MISSED_STEPS] = old;
                continue;
            }
            let target = e[ent::COMMANDED_ANGLE] - e[ent::DELTA_ANGLE];
            let measured = if e[ent::HAS_ENCODER] != 0.0 && e[ent::ENCODER_ANGLE].is_finite() {
                if !e[ent::MISSED_STEP_ENCODER_OFFSET].is_finite() {
                    self.entities[id][ent::MISSED_STEP_ENCODER_OFFSET] = ((e[ent::ENCODER_ANGLE] - target) / TAU + 0.5).floor() * TAU;
                }
                e[ent::ENCODER_ANGLE] - self.entities[id][ent::MISSED_STEP_ENCODER_OFFSET]
            } else {
                let (_, reference, local) = spool_frame(&self.entities, id);
                unwrap(target, spool_angle(reference, local, v(&e, ent::SPOOL_AXIS_LOCAL)))
            };
            let pairs = (e[ent::POLE_PAIRS] + 0.5).floor().abs().max(1.0);
            let offset = ((measured - target) / (TAU / pairs) + 0.5).floor();
            let previous = if e[ent::CURRENT_MISSED_STEPS].is_finite() { e[ent::CURRENT_MISSED_STEPS] } else { 0.0 };
            self.entities[id][ent::CURRENT_MISSED_STEPS] = offset;
            self.entities[id][ent::MISSED_STEPS] = old + (offset - previous).abs();
        }
    }
    /// Capstan ratio of every interior link and its state for this step's
    /// first solve. Frictionless links are FREE and join their segments into
    /// one row, as do links slipping at the capstan limit; sticking links and
    /// attachments separate rows. A frictional link starts from the state it
    /// ended the last step with; `transport` then checks that state against
    /// the solution.
    ///
    /// A wheel with a worn bearing holds a tension difference of its friction
    /// torque and inertial reaction over its radius, up to what the line's
    /// capstan friction on the wheel can carry. Its ratio here is a first
    /// guess from the tensions the last step reported; `transport` corrects
    /// it to this step's. The ratio must come from the reported tensions,
    /// not the strains: those differ by the solver's damping and residual,
    /// and a ratio from them makes the reported drop T/T_strain times the
    /// band (1.15-1.17 Delta on the HP5r top lines at 40 mm/s).
    fn friction(&mut self, dt: f64) {
        let layering = self.options[opt::LAYERING] != 0.0;
        for c in &mut self.cables {
            let n = c.count();
            c.fit();
            c.ratio.clear();
            c.ratio.resize(n+1, f64::INFINITY);
            for li in 1..n {
                let Some(ratio) = capstan(c, li, &self.entities, layering) else {
                    c.slip[li] = STICK;
                    continue;
                };
                c.ratio[li] = ratio;
                let id = c.entity(li - 1, 1);
                let e = &self.entities[id];
                if passive_wheel(c, li, &self.entities) && has(e, BEARING) {
                    let radius = c.radius(&self.entities, li, id, layering).0;
                    let axis = norm(v(e, ent::CABLE_PLANE_NORMAL_LOCAL));
                    let inertia = positive_inertia(dot(axis, matrix_vec(e, ent::INERTIA, axis)));
                    let tension = c.strain[li - 1].min(c.strain[li]) / c.data[path::COMPLIANCE_PER_LENGTH];
                    let reported = c.data[c.jo(li - 1) + seg::TENSION].min(c.data[c.jo(li) + seg::TENSION]);
                    let mut wheel = c.wheels[li].unwrap_or_default();
                    let toward = match c.slip[li] {
                        LEFT => 1.0,
                        RIGHT => -1.0,
                        _ if wheel.travel != 0.0 => wheel.travel.signum(),
                        _ => 0.0,
                    };
                    let acceleration = if dt.is_finite() && dt > EPS {
                        (wheel.travel / dt - wheel.speed) / RIM_AVERAGING.max(dt)
                    } else {
                        0.0
                    };
                    wheel.speed += acceleration * dt.min(RIM_AVERAGING);
                    wheel.force =
                        (e[ent::BEARING_TORQUE].max(0.0) / radius + toward * inertia * acceleration / (radius * radius)).max(0.0);
                    wheel.capstan = ratio;
                    wheel.grip = wheel.force <= (ratio - 1.0) * tension;
                    wheel.drive = radius * radius * (ratio - 1.0) * tension * dt * dt / inertia;
                    wheel.brake = e[ent::BEARING_TORQUE].max(0.0) * radius * dt * dt / inertia;
                    c.ratio[li] = wheel.ratio(reported);
                    c.wheels[li] = Some(wheel);
                } else {
                    c.wheels[li] = None;
                }
                if c.ratio[li] <= 1.0 + 1e-12 {
                    c.slip[li] = FREE;
                } else if c.slip[li] == FREE {
                    c.slip[li] = STICK;
                }
            }
            c.tried.clear();
            c.tried.extend(c.slip.iter().map(|&state| tried(state)));
        }
    }
    fn constraints(&mut self, dt: f64) -> Result<(), StepError> {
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
    /// Viscoelastic / retained elongation hysteresis when `options[opt::HYSTERESIS_FRACTION] > 0`.
    /// Active spans develop additional hysteretic strain toward `h * eps_el` on loading
    /// (`tau_load = 0.25 s`) and either retain it permanently (`tau_rec <= 0`) or recover
    /// slowly with time constant `tau_rec = options[opt::HYSTERESIS_RECOVERY_TIME]` on unloading, adjusting active rest
    /// lengths and `totalRestLength` without altering stored spool length.
    fn elongation_hysteresis(&mut self, dt: f64) {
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
    /// After the solve, material inside each slipping row settles where every
    /// segment carries its share ρᵢT of the row's tension, conserving the
    /// row's material (see `settle`).
    ///
    /// The outcome is checked against the link states it was solved with.
    /// Material only moves toward a slipping link's tighter side: otherwise
    /// the link holds it and sticks. A sticking link's tensions must lie
    /// inside its capstan cone, a worn wheel's inside its band at this
    /// step's tensions: otherwise it slips. Returns `States`, with the
    /// states corrected and nothing else changed, for the solve to be
    /// repeated with them, or `Ratios` for it to be repeated with only
    /// slipping worn wheels' ratios corrected. A link whose sticking solve calls for the slip
    /// that its slipping solve refused keeps the slipping solve, holding its
    /// material.
    fn transport(&mut self, firsts: &[usize], last: bool, refine: bool) -> Result<Repeat, StepError> {
        let layering = self.options[opt::LAYERING] != 0.0;
        // Per joint: span length (where needed) and rest length.
        let mut spans = vec![f64::NAN; self.joints.len()];
        let mut rests: Vec<f64> = self.joints.iter().map(|j| j[joint::REST]).collect();
        let mut states = Vec::new();
        let mut wheels = Vec::new();
        let frictional: Vec<bool> = self
            .cables
            .iter()
            .map(|c| (1..c.count()).any(|li| c.slip[li] != FREE && c.ratio[li].is_finite()))
            .collect();
        for row in &self.rows {
            let p = firsts.iter().rposition(|&f| f <= row.start).unwrap();
            let count = row.end - row.start;
            if count < 2 && !frictional[p] {
                continue;
            }
            let c = &self.cables[p];
            let s = row.start - firsts[p];
            let lengths = &mut spans[row.start..row.end];
            let settled = &mut rests[row.start..row.end];
            let mut weights = vec![0.0; count];
            for k in 0..count {
                let j = &self.joints[row.start + k];
                let a = attachment(&self.entities, j[joint::ENTITY_A] as usize, v(j, joint::LOCAL_A));
                let b = attachment(&self.entities, j[joint::ENTITY_B] as usize, v(j, joint::LOCAL_B));
                lengths[k] = length(sub(b, a));
                weights[k] = lengths[k] * j[joint::WEIGHT];
                if !weights[k].is_finite() {
                    return Err(StepError::NonFinite);
                }
            }
            if count < 2 {
                continue;
            }
            // The row settles between the links found to hold their material.
            let mut held = vec![false; count + 1];
            held[count] = true;
            let mut state = vec![FREE; count];
            loop {
                for (k, rest) in settled.iter_mut().enumerate() {
                    *rest = c.rest(s + k);
                }
                let mut start = 0;
                let mut moved = 0.0;
                let mut again = false;
                for end in 1..=count {
                    if !held[end] {
                        continue;
                    }
                    let taut = settle(
                        &lengths[start..end],
                        &weights[start..end],
                        &c.strain[s + start..s + end],
                        row.gamma,
                        &mut settled[start..end],
                    );
                    for k in start..end - 1 {
                        // `moved` is the material gained left of link `li`.
                        moved += settled[k] - c.rest(s + k);
                        let li = s + k + 1;
                        state[k + 1] = c.slip[li];
                        if c.slip[li] == FREE {
                            continue;
                        }
                        let toward = if moved > 1e-9 {
                            LEFT
                        } else if moved < -1e-9 {
                            RIGHT
                        } else {
                            c.slip[li]
                        };
                        if toward == c.slip[li] {
                            continue;
                        }
                        // Without tension the direction carries no force.
                        if taut {
                            held[k + 1] = true;
                            again = true;
                        } else {
                            state[k + 1] = toward;
                        }
                    }
                    moved = 0.0;
                    start = end;
                }
                if !again {
                    break;
                }
            }
            let mut moved = 0.0;
            for k in 0..count - 1 {
                moved += settled[k] - c.rest(s + k);
                let li = s + k + 1;
                if held[k + 1] {
                    states.push((p, li, STICK, c.tried[li] & (tried(STICK) | SETTLED) == 0));
                } else if state[k + 1] != c.slip[li] {
                    states.push((p, li, state[k + 1], false));
                }
                if passive_wheel(c, li, &self.entities) {
                    wheels.push((p, li, c.wheels[li].map_or(moved, |wheel| wheel.turn(moved))));
                }
            }
        }
        // Scenes without worn wheels skip their passes.
        let worn = self.cables.iter().any(|c| c.wheels.iter().any(Option::is_some));
        // A worn wheel at a sticking link meets a line that does not travel.
        for (p, c) in self.cables.iter().enumerate().filter(|_| worn) {
            for li in 1..c.count() {
                if let (true, Some(wheel)) = (c.slip[li] == STICK, c.wheels[li]) {
                    wheels.push((p, li, wheel.turn(0.0)));
                }
            }
        }
        let strain = |joint: usize| {
            if spans[joint] > EPS { (spans[joint] - rests[joint]).max(0.0) / spans[joint] } else { 0.0 }
        };
        // A worn wheel's tensions (N) are those the solve reports: its band
        // and ratios must match the forces it reports.
        let reported = |joint: usize| self.joints[joint][joint::TENSION];
        // A sticking worn wheel holds any tension difference inside its band.
        let mut ratios = Vec::new();
        for (p, c) in self.cables.iter().enumerate().filter(|_| worn) {
            for li in 1..c.count() {
                let Some(wheel) = c.wheels[li] else { continue };
                if c.slip[li] != STICK {
                    continue;
                }
                let (left, right) = (reported(firsts[p] + li - 1), reported(firsts[p] + li));
                let lo = left.min(right);
                ratios.push((p, li, wheel.ratio(lo), wheel.force <= (wheel.capstan - 1.0) * lo));
                if (left - right).abs() > wheel.band(lo) * (1.0 + 1e-9) + 1e-12 {
                    states.push((p, li, if left > right { LEFT } else { RIGHT }, c.tried[li] & SETTLED == 0));
                }
            }
        }
        // A slipping worn wheel holds its bearing's tension difference, not
        // the ratio it was solved with from the last step's tensions. Where
        // the solved drops miss it, the solve is repeated with the link states
        // kept, so a jump in tension cannot carry a slipping wheel out of its
        // band. The repeat steps the row's tension by those differences from
        // a start that keeps the row's elongation, Σ T·length: keeping the
        // start tension instead overshoots and diverges at one substep.
        let mut missed = false;
        for row in self.rows.iter().filter(|_| worn) {
            let p = firsts.iter().rposition(|&f| f <= row.start).unwrap();
            let c = &self.cables[p];
            let s = row.start - firsts[p];
            let n = row.end - row.start;
            let slipping = |k: usize| c.wheels[s + k].is_some() && (c.slip[s + k] == LEFT || c.slip[s + k] == RIGHT);
            if !(1..n).any(slipping) {
                continue;
            }
            for k in 1..n {
                let (left, right) = (reported(row.start + k - 1), reported(row.start + k));
                if let (true, Some(wheel)) = (slipping(k), c.wheels[s + k]) {
                    let band = wheel.band(left.min(right));
                    missed |= ((left - right).abs() - band).abs() > BAND_TOLERANCE * band + 1e-12;
                }
            }
            // Tensions along the row from `x` at its start, and their sum over
            // span lengths with its slope in `x`.
            let walk = |x: f64, ratios: &mut Vec<(usize, usize, f64, bool)>| {
                let (mut t, mut slope) = (x, 1.0);
                let (mut sum, mut dsum) = (x * spans[row.start], spans[row.start]);
                for k in 1..n {
                    let li = s + k;
                    let next = match (slipping(k), c.wheels[li]) {
                        (true, Some(wheel)) => {
                            let next = if c.slip[li] == LEFT { (t - wheel.force).max(t / wheel.capstan) } else { t + wheel.band(t) };
                            if wheel.force > (wheel.capstan - 1.0) * t.min(next) {
                                slope *= next / t.max(EPS);
                            }
                            let lo = t.min(next);
                            let ratio = if lo > EPS { t.max(next) / lo } else { wheel.capstan };
                            ratios.push((p, li, ratio, wheel.force <= (wheel.capstan - 1.0) * lo));
                            next
                        }
                        _ => {
                            let ratio = self.joints[row.start + k][joint::WEIGHT] / self.joints[row.start + k - 1][joint::WEIGHT];
                            slope *= ratio;
                            t * ratio
                        }
                    };
                    t = next;
                    sum += t * spans[row.start + k];
                    dsum += slope * spans[row.start + k];
                }
                (sum, dsum)
            };
            let mut x = reported(row.start);
            let kept = ratios.len();
            let target: f64 = (row.start..row.end).map(|joint| reported(joint) * spans[joint]).sum();
            // The bearing and traction limits give different slopes. Crossing
            // that corner can require another Newton update to preserve load.
            let (mut lower, mut upper) = (0.0, f64::INFINITY);
            for attempt in 0..64 {
                ratios.truncate(kept);
                let (sum, slope) = walk(x, &mut ratios);
                if !sum.is_finite() || !slope.is_finite() || !target.is_finite() {
                    return Err(StepError::NonFinite);
                }
                let residual = target - sum;
                if residual.abs() <= 1e-12 * (1.0 + target.abs()) {
                    break;
                }
                if attempt == 63 {
                    return Err(StepError::Unconverged);
                }
                // The sum grows with x. Keep the root bracket when Newton
                // crosses a corner and would jump back to a visited tension.
                if residual > 0.0 { lower = x; } else { upper = x; }
                let next = if slope > 0.0 { x + residual / slope } else { lower };
                x = if next > lower && next < upper {
                    next
                } else if upper.is_finite() {
                    lower + (upper - lower) * 0.5
                } else {
                    2.0 * lower + 1.0
                };
                if !x.is_finite() {
                    return Err(StepError::NonFinite);
                }
            }
        }
        for row in &self.rows {
            let p = firsts.iter().rposition(|&f| f <= row.start).unwrap();
            let c = &self.cables[p];
            // The link a row starts at sticks.
            let li = row.start - firsts[p];
            if li == 0 || !c.ratio[li].is_finite() || c.wheels[li].is_some() {
                continue;
            }
            // Tensions are over EA, by the law the rows are solved with.
            let tension = |joint: usize| {
                if row.zero {
                    self.joints[joint][joint::TENSION]
                } else {
                    let old = c.strain[joint - firsts[p]];
                    (strain(joint) + row.gamma * (strain(joint) - old)).max(0.0)
                }
            };
            let (left, right) = (tension(row.start - 1), tension(row.start));
            let limit = c.ratio[li] * (1.0 + 1e-9);
            let state = if left > limit * right + 1e-12 {
                LEFT
            } else if right > limit * left + 1e-12 {
                RIGHT
            } else {
                continue;
            };
            states.push((p, li, state, c.tried[li] & SETTLED == 0));
        }
        let repeat = states.iter().any(|state| state.3);
        if (last && repeat) || (!repeat && missed && !refine) {
            return Err(StepError::Unconverged);
        }
        for (p, li, ratio, grip) in ratios {
            let c = &mut self.cables[p];
            c.ratio[li] = ratio;
            if let Some(wheel) = &mut c.wheels[li] {
                wheel.grip = grip;
            }
        }
        if !repeat && missed {
            return Ok(Repeat::Ratios);
        }
        for (p, li, state, solve) in states {
            let c = &mut self.cables[p];
            if repeat && solve {
                if c.tried[li] & tried(state) != 0 {
                    c.tried[li] |= SETTLED;
                }
                c.tried[li] |= tried(state);
                c.slip[li] = state;
            } else if !repeat {
                c.slip[li] = state;
            }
        }
        if repeat {
            return Ok(Repeat::States);
        }
        for (p, c) in self.cables.iter_mut().enumerate() {
            for i in 0..c.count() {
                let joint = firsts[p] + i;
                if spans[joint].is_nan() {
                    continue;
                }
                let jo = c.jo(i);
                if !rests[joint].is_finite() {
                    return Err(StepError::NonFinite);
                }
                c.data[jo + seg::REST] = rests[joint];
                c.strain[i] = strain(joint);
            }
        }
        for (p, li, travel) in wheels {
            let c = &mut self.cables[p];
            if let Some(wheel) = &mut c.wheels[li] {
                wheel.travel = travel;
            }
            let id = c.entity(li - 1, 1);
            let wheel = &self.entities[id];
            let radius = c.radius(&self.entities, li, id, layering).0;
            if candidate(wheel) && radius > EPS {
                let angle = travel / if c.cw(li, false) { radius } else { -radius };
                self.turn_wheel(id, angle);
            }
        }
        Ok(Repeat::Done)
    }
    /// Set a free wheel's rotation this step to `angle` about its own axis,
    /// relative to its carrier, replacing any predicted spin.
    fn turn_wheel(&mut self, id: usize, angle: f64) {
        let e = self.entities[id];
        if e[ent::HAS_PREV_ORIENTATION] == 0.0 {
            return;
        }
        let spin = axis_angle(norm(v(&e, ent::CABLE_PLANE_NORMAL_LOCAL)), angle);
        if e[ent::PARENT] >= 0.0 {
            let parent = &self.entities[e[ent::PARENT] as usize];
            let start = qnorm(mul(qnorm(conj(q(parent, ent::PREV_ORIENTATION))), q(&e, ent::PREV_ORIENTATION)));
            let local = qnorm(mul(start, spin));
            let world = qnorm(mul(q(parent, ent::ORIENTATION), local));
            put_q(&mut self.entities[id], ent::LOCAL_ORIENTATION, local);
            put_q(&mut self.entities[id], ent::ORIENTATION, world);
        } else {
            let world = qnorm(mul(q(&e, ent::PREV_ORIENTATION), spin));
            put_q(&mut self.entities[id], ent::ORIENTATION, world);
        }
    }
}
/// Rest lengths of consecutive segments that share their material. The line
/// is a Kelvin–Voigt solid, as in the row solve: with strain εᵢ, strain εᵢⁿ
/// when the last step ended and relaxation time γ·dt, a segment's tension is
/// EA(εᵢ + γ(εᵢ − εᵢⁿ)), and the segments settle where these are in proportion
/// to their weights over length. Slack segments keep their material until
/// another segment pulls it taut. Returns whether the segments are taut.
fn settle(lengths: &[f64], weights: &[f64], strains: &[f64], gamma: f64, rests: &mut [f64]) -> bool {
    let count = rests.len();
    let stretch = lengths.iter().sum::<f64>() - rests.iter().sum::<f64>();
    let weight: f64 = weights.iter().sum();
    if stretch <= 0.0 || weight <= EPS {
        // Taut spans draw their shortage from the slack further along, then
        // from the slack behind them.
        for k in 0..count - 1 {
            let shortage = (lengths[k] - rests[k]).max(0.0);
            rests[k] += shortage;
            rests[k + 1] -= shortage;
        }
        for k in (1..count).rev() {
            let shortage = (lengths[k] - rests[k]).max(0.0);
            rests[k] += shortage;
            rests[k - 1] -= shortage;
        }
        return false;
    }
    let retained = gamma / (1.0 + gamma);
    let held: f64 = (0..count).map(|k| strains[k] * lengths[k]).sum();
    let shared = stretch - retained * held;
    for k in 0..count {
        let old = strains[k] * lengths[k];
        // Damping that cancels the whole tension leaves no share.
        rests[k] = lengths[k]
            - if shared >= 0.0 {
                retained * old + shared * weights[k] / weight
            } else {
                stretch * old / held
            };
    }
    true
}
/// Capstan tension ratio exp(μθ) across interior link `li`, or None when
/// material cannot cross it (attachments bound rows).
fn capstan(c: &Cable, li: usize, es: &[Entity], layering: bool) -> Option<f64> {
    let kind = c.kind(li);
    if kind == link_kind::ATTACHMENT {
        return None;
    }
    let e = &es[c.entity(li - 1, 1)];
    if kind == link_kind::ROLLING && has(e, SPOOL) {
        // A motor holds its material. A wheel on an ideal bearing, of
        // negligible inertia, passes it on at equal tension and turns with
        // it. On a worn bearing the line grips the wheel as it would a roller.
        if has(e, MOTOR) {
            return None;
        }
        if !has(e, BEARING) {
            return Some(1.0);
        }
    }
    if !matches!(kind, link_kind::ROLLING | link_kind::PINHOLE | link_kind::CONTACT) || e[ent::FRICTION] <= EPS {
        return Some(1.0);
    }
    let angle = if kind == link_kind::ROLLING {
        let r = e[ent::RADIUS] + if layering { c.data[path::HALF_WIDTH] } else { 0.0 };
        if r > EPS {
            (c.stored(li) / r).abs()
        } else {
            0.0
        }
    } else {
        // The wrap angle is the turn from the incoming to the outgoing span.
        let incoming = sub(c.point(li - 1, 1), c.point(li - 1, 0));
        let outgoing = sub(c.point(li, 1), c.point(li, 0));
        if dot(incoming, incoming) <= EPS || dot(outgoing, outgoing) <= EPS {
            0.0
        } else {
            acos(dot(norm(incoming), norm(outgoing)).clamp(-1.0, 1.0))
        }
    };
    Some((e[ent::FRICTION] * angle).exp())
}
/// An open-loop stepper's two windings and its chopper driver (M1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Windings {
    /// Torque per ampere of the current vector's amplitude (N·m/A). It is
    /// also the back-EMF constant (V·s/rad, peak per phase).
    pub kt: f64,
    /// The chopper's peak phase current (A): √2 times its RMS setting.
    pub peak: f64,
    pub resistance: f64,
    pub inductance: f64,
    /// The most the driver can put across a phase (V).
    pub volts: f64,
    pub poles: f64,
    /// Iron losses (eddy and hysteresis currents in the laminations): a
    /// resistance (Ω) across each winding's induced voltage L·di_m/dt + e.
    /// Infinite: none.
    pub core: f64,
}
impl Windings {
    /// The motor's windings, or None for an ideal current source (any
    /// attribute missing): its torque, `holding` at the chopper's current,
    /// then does not fall with speed.
    pub fn of(holding: f64, poles: f64, rms: f64, resistance: f64, inductance: f64, volts: f64) -> Option<Windings> {
        let ok = |x: f64| x.is_finite() && x > 0.0;
        if !(ok(holding) && ok(poles) && ok(rms) && ok(resistance) && ok(inductance) && ok(volts)) {
            return None;
        }
        let peak = std::f64::consts::SQRT_2 * rms;
        Some(Windings { kt: holding / peak, peak, resistance, inductance, volts, poles, core: f64::INFINITY })
    }
    /// The same windings with iron losses: a core-loss resistance (Ω) across
    /// each phase's induced voltage. Missing or not positive: none.
    pub fn with_core_loss(self, core: f64) -> Windings {
        Windings { core: if core.is_finite() && core > 0.0 { core } else { f64::INFINITY }, ..self }
    }
    /// The commanded current vector (A, phases a and b) at a motor angle.
    pub fn commanded(&self, angle: f64) -> (f64, f64) {
        (self.peak * cos(self.poles * angle), self.peak * sin(self.poles * angle))
    }
}
/// What the windings do through one step.
#[derive(Clone, Copy, Debug)]
pub struct Drive {
    /// Mean torque on the rotor (N·m) over the step.
    pub mean: f64,
    /// −∂mean/∂(end angle) with the rotor's path stretched to the new end
    /// (its angle and, where the back-EMF or iron losses brake, its speed), ≥ 0.
    pub stiffness: f64,
    /// Phase currents when the step ends (A).
    pub current: (f64, f64),
    /// kt times the largest current amplitude in the step: the most torque
    /// the field can make at any rotor angle.
    pub bound: f64,
}
/// Integrates the phase currents through a step of `dt`, in which the rotor
/// turns evenly from `angle` by `sweep` and the commanded field evenly from
/// `start` to `target` (motor angles, rad), from `current` (A).
///
/// The driver regulates each phase's current to its microstep sine, as a
/// chopper does, but can put at most ±volts across the phase: the winding
/// obeys L·di/dt = v − R·i − e, with back-EMF e = kt·ω·(−sin pθ, cos pθ).
/// While the voltage suffices, the current follows the command and the
/// back-EMF does nothing. At speed, L·di/dt and the back-EMF use up the
/// supply: the current falls short of the command and lags it, so the pull-out
/// torque falls, and the back-EMF drives a current that brakes the rotor.
/// Each substep solves the winding exactly for a constant voltage, the
/// deadbeat voltage clamped to the supply.
pub fn drive(w: &Windings, current: (f64, f64), angle: f64, sweep: f64, start: f64, target: f64, dt: f64) -> Drive {
    let field = w.poles * (target - start);
    // The field turns evenly: rotate the command by a fixed angle per call.
    let (mut c, mut s) = (cos(w.poles * start), sin(w.poles * start));
    let mut turn = None;
    drive_with(w, current, angle, sweep, field, dt, |t| {
        // Called at t = 1/n, 2/n, ...: the first call fixes the turn.
        let (tc, ts) = *turn.get_or_insert_with(|| (cos(field * t), sin(field * t)));
        (c, s) = (c * tc - s * ts, s * tc + c * ts);
        (w.peak * c, w.peak * s)
    })
}
/// `drive` with any command: the current vector the driver wants at each
/// fraction of the step, called once per substep in order, as the field
/// turns by about `field` electrical radians.
pub fn drive_with(w: &Windings, current: (f64, f64), angle: f64, sweep: f64, field: f64, dt: f64, mut command: impl FnMut(f64) -> (f64, f64)) -> Drive {
    let p = w.poles;
    let rotor = p * sweep;
    // Substeps resolve the electrical angle (both the rotor's and the
    // field's) to 0.2 rad and the winding's time constant to a quarter.
    // Iron losses: the core-loss resistance R_c across the induced voltage
    // v_ind = L·di_m/dt + e. The chopper senses i = i_m + v_ind/R_c; the
    // magnetizing current i_m makes the torque and the back-EMF. Then
    // L·di_m/dt = α·(v − R·i_m) − e and i = β·v + α·i_m, with α = R_c/(R + R_c)
    // and β = 1/(R + R_c). Without iron losses α = 1 and β = 0.
    let (alpha, beta) = if w.core.is_finite() { (w.core / (w.resistance + w.core), 1.0 / (w.resistance + w.core)) } else { (1.0, 0.0) };
    let tau = w.inductance / (alpha * w.resistance);
    let n = [1.0, rotor.abs() / 0.2, field.abs() / 0.2, 4.0 * dt / tau]
        .into_iter()
        .fold(0.0, f64::max)
        .ceil()
        .min(4096.0);
    let h = dt / n;
    let x = h / tau;
    let decay = (-x).exp();
    // Current change per volt over the substep, and the mean current's.
    let gain = h / w.inductance * if x < 1e-8 { 1.0 } else { -(-x).exp_m1() / x };
    let mean_gain = h / w.inductance * if x < 1e-4 { 0.5 - x / 6.0 } else { (x - 1.0 + decay) / (x * x) };
    let mean_hold = if x < 1e-8 { 1.0 } else { -(-x).exp_m1() / x };
    let speed = if dt > 0.0 { sweep / dt } else { 0.0 };
    let half = 0.5 * rotor / n;
    let sinc = if half == 0.0 { 1.0 } else { sin(half) / half };
    let (mut a, mut b) = current;
    let mut bound = a.hypot(b);
    let (mut torque, mut stiffness) = (0.0, 0.0);
    // ∂/∂speed of each phase's current, and of the mean torque: the
    // back-EMF and the iron losses make the torque depend on the speed too.
    let (mut da, mut db, mut damping) = (0.0, 0.0, 0.0);
    // The rotor's electrical angle at each substep's middle, by rotation.
    let (mut s, mut c) = (sin(p * angle + half), cos(p * angle + half));
    let (ts, tc) = (sin(2.0 * half), cos(2.0 * half));
    let deadbeat = beta + alpha * alpha * gain;
    for k in 0..n as usize {
        let mid = (k as f64 + 0.5) / n;
        if k > 0 {
            (s, c) = (s * tc + c * ts, c * tc - s * ts);
        }
        let emf = (-w.kt * speed * s, w.kt * speed * c);
        let goal = command((k as f64 + 1.0) / n);
        // The voltage that brings the sensed current to the goal by the
        // substep's end, clamped to the supply; then the magnetizing
        // current's end and mean, and their derivatives by the speed (from
        // the current's `di` and the back-EMF's `de`).
        let phase = |i: f64, e: f64, goal: f64, di: f64, de: f64| {
            let wanted = (goal - alpha * (decay * i - gain * e)) / deadbeat;
            let v = wanted.clamp(-w.volts, w.volts);
            let dv = if v == wanted { (alpha * gain * de - alpha * decay * di) / deadbeat } else { 0.0 };
            let (drive, ddrive) = (alpha * v - e, alpha * dv - de);
            (decay * i + gain * drive, mean_hold * i + mean_gain * drive, decay * di + gain * ddrive, mean_hold * di + mean_gain * ddrive)
        };
        let (na, ma, nda, mda) = phase(a, emf.0, goal.0, da, -w.kt * s);
        let (nb, mb, ndb, mdb) = phase(b, emf.1, goal.1, db, w.kt * c);
        torque += w.kt * sinc * (mb * c - ma * s);
        stiffness += mid * p * w.kt * sinc * (ma * c + mb * s);
        damping -= w.kt * sinc * (mdb * c - mda * s);
        (a, b, da, db) = (na, nb, nda, ndb);
        bound = bound.max(a.hypot(b));
    }
    // Stretching the path also speeds the rotor up (sweep/dt): where the
    // back-EMF or the iron losses brake, that adds to the stiffness. Where
    // they would push (a voltage-limited drive can), the step leaves it out.
    let damping = if dt > 0.0 { (damping / n).max(0.0) / dt } else { 0.0 };
    Drive { mean: torque / n, stiffness: (stiffness / n).max(0.0) + damping, current: (a, b), bound: w.kt * bound }
}
/// A torque −amplitude·sin(periods·θ) averaged over the angle swept from
/// `angle`, and the slope of that mean, ∂τ/∂θ ≥ 0 where it restores.
/// Both are the midpoint's sine and cosine times sinc(half the phase), which
/// keeps the mean exact (its work the potential's change) for any sweep.
fn swept(amplitude: f64, periods: f64, angle: f64, sweep: f64) -> (f64, f64) {
    let half = 0.5 * periods * sweep;
    let mid = periods * angle + half;
    let sinc = if half == 0.0 { 1.0 } else { sin(half) / half };
    (-amplitude * sin(mid) * sinc, (amplitude * periods * cos(mid) * sinc).max(0.0))
}
/// A rotor's losses as a damper c, so that −c·ω is their torque at the speed
/// ω it ends the step with: `free` without them, less `mobility` per unit
/// torque. Windage is the damper k·|ω₀| at the step's start speed, which
/// integrates it exactly when alone. Below breakaway (Coulomb plus Stribeck
/// at rest) they hold the rotor, as a damper stiff enough that it creeps by at
/// most STICK_CREEP.
fn damper(viscous: f64, coulomb: f64, stiction: f64, stribeck: f64, free: f64, mobility: f64) -> f64 {
    let breakaway = (coulomb + stiction).max(0.0);
    if free.abs() <= mobility * breakaway {
        return breakaway / STICK_CREEP;
    }
    let decay = |w: f64| if stribeck > 0.0 { (-w / stribeck).exp() } else { 0.0 };
    let law = |w: f64| viscous * w + coulomb + stiction * decay(w);
    // The law is convex in speed, so Newton from the free speed converges
    // monotonically to the one end speed w + mobility·law(w) = |free|.
    let mut w = free.abs();
    for _ in 0..8 {
        let fall = if stribeck > 0.0 { stiction / stribeck * decay(w) } else { 0.0 };
        let slope = 1.0 + mobility * (viscous - fall);
        w -= (w + mobility * law(w) - free.abs()) / slope;
    }
    law(w) / w.max(STICK_CREEP)
}
/// Whether interior link `li` runs over a wheel no motor turns: the line
/// moves over it, and its rotation follows from the line.
fn passive_wheel(c: &Cable, li: usize, es: &[Entity]) -> bool {
    if li == 0 || li >= c.count() || c.kind(li) != link_kind::ROLLING {
        return false;
    }
    let e = &es[c.entity(li - 1, 1)];
    has(e, SPOOL) && !has(e, MOTOR)
}
fn candidate(e: &Entity) -> bool {
    has(e, LOCAL_AXIS) && e[ent::HAS_ORIENTATION] != 0.0 && e[ent::SPINS] != 0.0
}
fn mapped_id(es: &[Entity], id: usize, other: usize) -> usize {
    if es[id][ent::PARENT] >= 0.0 && !internal(es, id, other) {
        es[id][ent::PARENT] as usize
    } else {
        id
    }
}
