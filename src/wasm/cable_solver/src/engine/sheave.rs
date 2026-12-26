//! Capstan slip, bearing dynamics and material transport between adjacent spans.

use super::*;
use super::topology::candidate;

/// A wheel whose bearing resists turning. The line turns it through capstan
/// friction, against the bearing's friction torque and the wheel's inertia.
#[derive(Clone, Copy, Default)]
pub(super) struct Wheel {
    /// Whether the line's grip overcomes the bearing, so the rim follows the
    /// line. Otherwise the line slides over the wheel.
    pub(super) grip: bool,
    /// Rim travel the sliding line's drag adds per step, and the bearing
    /// removes.
    pub(super) drive: f64,
    pub(super) brake: f64,
    /// The line's capstan ratio over the wheel, and the tension difference
    /// (N) the bearing's friction torque and the wheel's inertia hold.
    pub(super) capstan: f64,
    pub(super) force: f64,
    /// Rim travel of the last step, as material gained left of the link,
    /// and the rim's speed (m/s) averaged over `RIM_AVERAGING`.
    pub(super) travel: f64,
    pub(super) speed: f64,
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
pub(super) const STICK: f64 = 0.0;
pub(super) const RIGHT: f64 = 1.0;
pub(super) const LEFT: f64 = -1.0;
pub(super) const FREE: f64 = 2.0;
/// Solves per step while link states still contradict their solution.
pub(super) const SOLVES: usize = 16;
/// Further solves per step, with the link states kept, while a slipping worn
/// wheel's drop misses its band at the solved tensions by over `BAND_TOLERANCE`.
pub(super) const REFINES: usize = 32;
const BAND_TOLERANCE: f64 = 1e-2;
/// What `transport` asks of the step's solve.
pub(super) enum Repeat {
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

impl PhysicsWorld {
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
    pub(super) fn friction(&mut self, dt: f64) {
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
    pub(super) fn transport(&mut self, firsts: &[usize], last: bool, refine: bool) -> Result<Repeat, StepError> {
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
pub(super) fn capstan(c: &Cable, li: usize, es: &[Entity], layering: bool) -> Option<f64> {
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

/// Whether interior link `li` runs over a wheel no motor turns: the line
/// moves over it, and its rotation follows from the line.
pub(super) fn passive_wheel(c: &Cable, li: usize, es: &[Entity]) -> bool {
    if li == 0 || li >= c.count() || c.kind(li) != link_kind::ROLLING {
        return false;
    }
    let e = &es[c.entity(li - 1, 1)];
    has(e, SPOOL) && !has(e, MOTOR)
}
