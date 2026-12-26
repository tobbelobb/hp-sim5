//! Persistent physics world. Prepared f64 records are also the observation/edit
//! interface. The core has no browser, ECS, transport or JavaScript dependency.
//!
//! `step` owns the rollback boundary. `advance` fixes the order of the physical
//! updates. The child modules operate on the same world and cable records.
use super::*;
use crate::layout::component::*;

mod body;
mod checkpoint;
mod constraints;
mod contact;
mod hysteresis;
mod line_contact;
mod motor;
mod print_relief;
mod routing;
mod sheave;
mod spool;
mod stepper;
mod topology;

pub use line_contact::{Block, OBSERVED};
pub use motor::servo_torque_limits;
pub use print_relief::CELL;
pub use stepper::{drive, drive_with, Drive, Windings};
pub(super) use body::inverse_tensor;

use motor::{FieldStart, NO_FIELD, OpenLoopTrial};
use routing::{swivel, update_attachments};
use sheave::{STICK, Wheel};
use spool::{spool_angle, spool_frame, SpoolEnd};
use topology::{hybrid_states, merge, split};

pub const HEADER: usize = path::LEN;
pub const LINK: usize = link::LEN;
pub const SEGMENT: usize = seg::LEN;
pub const OPTIONS: usize = opt::LEN;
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

#[derive(Debug, PartialEq, Eq)]
pub enum StepError {
    InvalidPosition { row: usize },
    NonFinite,
    Unconverged,
}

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

    pub fn path_data(&mut self, index: usize) -> &mut [f64] {
        &mut self.cables[index].data
    }
    pub fn path_count(&self) -> usize {
        self.cables.len()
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
}
