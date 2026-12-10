//! Coupled solve of the cable rows: an alternative numerical method for the discrete
//! problem `solve_row` iterates on, not a different physical model. **Experimental and off by
//! default** (`options[19]` = 0).
//!
//! The Gauss-Seidel sweeps visit one row at a time. This module gathers every row,
//! linearises them together (sparse gradients over entity translation and rotation
//! slots, plus a separate gradient for the damping displacement), solves the small dense
//! system `(Kc + γ·Kd + α) Δλ = r` with a one-sided active set (cables cannot push, λ ≤ 0),
//! and applies all corrections at once. The matrix is not symmetric in general and its symmetric part
//! need not be positive definite (J, Jd and the weighted response U differ), so the active-set routine
//! is written and tested for general matrices. The residual `r = −C − αλ + γ·d` is evaluated
//! exactly by `gather` at every pass, so the matrix only shapes the step.
//!
//! # Contract
//!
//! `solve` either **accepts** or **declines**; it never returns a partial iterate.
//! * It accepts only when, at the final state, every row's complementarity violation is at
//!   most `tolerance` (λ < 0 ⇒ r = 0, λ = 0 ⇒ r ≥ 0), all residuals and multipliers are finite
//!   (a NaN is never skipped by a running maximum), multipliers are unilateral (λ ≤ 0), and none of
//!   the situations below is present.
//! * It declines (see [`Fallback`]) on an invalid configuration, zero-stiffness rows, singular or
//!   unsettled active-set systems, non-finite or inadmissible steps, motors loaded beyond
//!   `torque_margin` of their torque limit, an exhausted pass budget, corrections too large for a
//!   first-order step (`linearization_limit`), and cables that damping holds taut while they are
//!   geometrically slack.
//! * The caller restores the entities and joints from before the attempt when `solve` declines and
//!   runs the production sweeps from scratch (`PhysicsWorld::constraints`). Tests compare the world
//!   bit for bit with a never-attempted run after declined steps.
//!
//! # What this does not establish
//!
//! Acceptance means the row equations hold at the final state and no known ambiguity gate fired. It
//! does not mean the result equals the production sweeps' result: the one-sided row problem can have
//! several solutions and the end state of a step depends on the path of corrections (see the
//! research topic note `coupled-cable-solve-gaps`). The gates below are empirical heuristics tuned on
//! recorded HP3/HP4 workloads, not derived conditions. One accepted step in a heavy-effector
//! start-up transient differs from the sweeps in spool angle by 0.1° while tensions agree to 0.004%;
//! that is unexplained.
//!
//! Motor torque limits are the reason for the margin. Production yields a motor from the
//! multiplier of an intermediate sweep, which permanently displaces the spool even when the
//! converged no-slip solution respects the limit. Declining when a limited motor carries more than
//! `torque_margin` of its limit avoids the cases of that kind that were found, not all of them.
//!
//! # Why large corrections are declined
//!
//! Each correction moves bodies and spools along gradients frozen when the row was gathered.
//! The final state is therefore `x⁰ − Σ U(xₖ) Δλₖ`, a path integral, not a function of the final
//! multipliers alone. When the corrections are small (a µm of effector motion, a milliradian
//! of spool rotation) every consistent method lands on the same state to within the
//! linearisation error. When a light spool turns by a large angle per correction, the end state
//! depends on how the corrections are chunked: a Newton step of 100% of the correction, one of
//! 3%, and Gauss-Seidel sweeps give three different states (a 0.5 N spread on a 31 N cable in
//! the heavy-effector replay), each satisfying the row equations to 1e-10 m. The first
//! correction's residual measures that effect, so a large one declines the attempt.
use super::*;

/// Numerical settings of the coupled solve. None of them is a physical parameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoupledConfig {
    /// Largest accepted complementarity violation of any row (m).
    pub tolerance: f64,
    /// Most linearised corrections applied before the attempt is declined.
    pub max_passes: usize,
    /// Fraction of a motor's torque limit above which the attempt is declined.
    pub torque_margin: f64,
    /// Largest violation (m) allowed after the first correction. A larger one means the
    /// correction moved the geometry enough that the end state depends on how the corrections
    /// are chunked (see the module notes), so the attempt is declined.
    pub linearization_limit: f64,
    /// Decline when the converged solution has a row held taut by damping while geometrically
    /// slack (the sweeps' answer there depends on visiting order). Analysis can turn it off.
    pub decline_slack_held: bool,
}
impl CoupledConfig {
    pub fn new(tolerance: f64) -> Self {
        Self { tolerance, max_passes: 3, torque_margin: 0.5, linearization_limit: 1e-6, decline_slack_held: true }
    }
    /// True when every threshold is a usable number. A NaN or infinite threshold would make a
    /// comparison in `solve` silently pass (`x > NaN` is false), so a bad configuration is refused
    /// as a whole instead of being interpreted.
    pub fn is_valid(&self) -> bool {
        self.tolerance.is_finite()
            && self.tolerance > 0.0
            && self.torque_margin.is_finite()
            && self.torque_margin >= 0.0
            && self.linearization_limit.is_finite()
            && self.linearization_limit >= 0.0
    }
}

/// Why an attempt was declined.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fallback {
    /// A damping-only row (no stiffness) is present.
    ZeroStiffnessRow,
    /// The active-set system is singular or too ill-conditioned to trust.
    SingularSystem,
    /// The active set did not settle within its iteration budget.
    ActiveSetUnsettled,
    /// A non-finite quantity, or a multiplier that is not unilateral.
    InvalidStep,
    /// A torque-limited motor is loaded beyond `torque_margin` of its limit.
    TorqueMargin,
    /// Not converged within `max_passes` corrections.
    PassBudget,
    /// Damping holds, or would hold, a geometrically slack cable taut.
    SlackDamping,
    /// The first correction moved the geometry too much for a first-order step.
    Nonlinear,
    /// The configuration holds a non-finite or non-positive threshold.
    InvalidConfig,
}
pub const FALLBACKS: [Fallback; 9] = [
    Fallback::ZeroStiffnessRow,
    Fallback::SingularSystem,
    Fallback::ActiveSetUnsettled,
    Fallback::InvalidStep,
    Fallback::TorqueMargin,
    Fallback::PassBudget,
    Fallback::SlackDamping,
    Fallback::Nonlinear,
    Fallback::InvalidConfig,
];
impl Fallback {
    pub fn index(self) -> usize {
        FALLBACKS.iter().position(|f| *f == self).unwrap_or(0)
    }
    pub fn name(self) -> &'static str {
        [
            "zero-stiffness row",
            "singular system",
            "active set unsettled",
            "invalid step",
            "torque margin",
            "pass budget",
            "slack cable held by damping",
            "geometry too nonlinear",
            "invalid configuration",
        ][self.index()]
    }
}

/// Result of one attempt.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Outcome {
    /// `nonlinearity` is the violation left after the first correction (0 when none was needed).
    Accepted { passes: usize, violation: f64, nonlinearity: f64 },
    Declined(Fallback),
}

/// Cumulative counters, so a test or benchmark can tell the coupled solve from the sweeps.
#[derive(Clone, Debug, Default)]
pub struct SolveReport {
    pub attempts: u64,
    pub accepted: u64,
    /// Linearised corrections applied by accepted attempts.
    pub passes: u64,
    pub declined: [u64; FALLBACKS.len()],
    pub last: Option<Outcome>,
}
impl SolveReport {
    pub fn declined_total(&self) -> u64 {
        self.declined.iter().sum()
    }
    pub fn declined_for(&self, reason: Fallback) -> u64 {
        self.declined[reason.index()]
    }
    pub(crate) fn record(&mut self, outcome: Outcome) {
        self.attempts += 1;
        match outcome {
            Outcome::Accepted { passes, .. } => {
                self.accepted += 1;
                self.passes += passes as u64;
            }
            Outcome::Declined(reason) => self.declined[reason.index()] += 1,
        }
        self.last = Some(outcome);
    }
}

/// One row's gathered geometry, retained while all rows are solved together.
#[derive(Default)]
struct RowState {
    bodies: Vec<Body>,
    spins: Vec<Spin>,
    groups: Vec<(usize, V, V)>,
    rotors: Vec<(usize, V, V, f64, f64, f64)>,
    response: AngularResponse,
    directions: Vec<V>,
    joint_flags: Vec<u32>,
    error: f64,
    denom: f64,
    residual: f64,
    // Sparse geometric gradient J and displacement response U (dx = −U λ) over
    // slots 6·entity + {0..3 translation, 3..6 rotation vector}.
    jv: Vec<(usize, f64)>,
    uv: Vec<(usize, f64)>,
    // Gradient of the damping displacement ∇C·(x − xⁿ), which differs from J because
    // rotation of spools is counted through the arm as well.
    dv: Vec<(usize, f64)>,
}

/// Buffers reused by every attempt.
#[derive(Default)]
pub struct Workspace {
    states: Vec<RowState>,
    dense: Vec<f64>,
    touched: Vec<usize>,
    matrix: Vec<f64>,
    live: Vec<usize>,
    delta: Vec<f64>,
    work: ActiveSetWork,
}

fn linearize(es: &[Entity], st: &mut RowState) {
    st.jv.clear();
    st.uv.clear();
    st.dv.clear();
    for b in &st.bodies {
        let e = &es[b.id];
        let o = b.id * 6;
        for a in 0..3 {
            if e[43] > 0.0 {
                st.jv.push((o + a, b.gc[a]));
                st.uv.push((o + a, b.gf[a] * e[43]));
            }
            if e[53] != 0.0 {
                st.dv.push((o + a, b.gc[a]));
            }
        }
        if e[54] != 0.0 && e[52] != 0.0 {
            for a in 0..3 {
                st.dv.push((o + 3 + a, b.arm[a]));
            }
        }
        if !b.coupled && e[55] != 0.0 && e[52] != 0.0 {
            let u = world_inverse(e, b.af);
            for (a, &ua) in u.iter().enumerate() {
                st.jv.push((o + 3 + a, b.ac[a]));
                st.uv.push((o + 3 + a, ua));
            }
        }
    }
    for &(carrier, gc, _) in &st.groups {
        for (a, &g) in gc.iter().enumerate() {
            st.jv.push((carrier * 6 + 3 + a, g));
            st.dv.push((carrier * 6 + 3 + a, g));
        }
    }
    for &(carrier, angular) in &st.response.bodies {
        for (a, &x) in angular.iter().enumerate() {
            st.uv.push((carrier * 6 + 3 + a, x));
        }
    }
    for &(id, axis, coefficient, _) in &st.response.rotors {
        for (a, &x) in axis.iter().enumerate() {
            st.uv.push((id * 6 + 3 + a, coefficient * x));
        }
    }
    for sp in &st.spins {
        if !sp.active {
            continue;
        }
        for a in 0..3 {
            st.jv.push((sp.id * 6 + 3 + a, sp.grad * sp.axis[a]));
            st.dv.push((sp.id * 6 + 3 + a, sp.grad * sp.axis[a]));
        }
        if !st.response.owns(sp.id) && sp.inv > 0.0 && sp.grad.abs() > EPS {
            for a in 0..3 {
                st.uv.push((sp.id * 6 + 3 + a, sp.inv * sp.grad_f * sp.axis[a]));
            }
        }
    }
}

/// Solves `m x = b` in place (dense, partial pivoting, n×n row-major). False when the
/// system is singular or so ill-conditioned that a pivot is below 1e-12 of the largest entry.
fn dense_solve(m: &mut [f64], b: &mut [f64], n: usize) -> bool {
    let scale = m[..n * n].iter().fold(0.0f64, |s, x| s.max(x.abs()));
    if scale <= 0.0 || !scale.is_finite() {
        return false;
    }
    for c in 0..n {
        let mut piv = c;
        for r in c + 1..n {
            if m[r * n + c].abs() > m[piv * n + c].abs() {
                piv = r;
            }
        }
        let p = m[piv * n + c];
        if p.is_nan() || p.abs() <= 1e-12 * scale {
            return false;
        }
        if piv != c {
            for k in 0..n {
                m.swap(c * n + k, piv * n + k);
            }
            b.swap(c, piv);
        }
        let inv = 1.0 / m[c * n + c];
        for r in c + 1..n {
            let f = m[r * n + c] * inv;
            if f != 0.0 {
                for k in c..n {
                    m[r * n + k] -= f * m[c * n + k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    for r in (0..n).rev() {
        let mut acc = b[r];
        for k in r + 1..n {
            acc -= m[r * n + k] * b[k];
        }
        b[r] = acc / m[r * n + r];
    }
    b[..n].iter().all(|x| x.is_finite())
}

#[derive(Default)]
pub struct ActiveSetWork {
    active: Vec<bool>,
    sub_m: Vec<f64>,
    sub_b: Vec<f64>,
}

/// One Newton step for the one-sided problem: find `delta` with `mult + delta ≤ 0`,
/// `matrix·delta = residual` on the active rows, `mult + delta = 0` elsewhere, and the
/// predicted residual of every inactive row at least `−tol`.
///
/// `matrix` is m×m row-major, `residual` and `mult` have length m. Returns an error instead of
/// a step when the system is singular, the active set does not settle, or anything is not finite.
pub fn active_set_step(
    matrix: &[f64],
    m: usize,
    residual: &[f64],
    mult: &[f64],
    tol: f64,
    work: &mut ActiveSetWork,
    delta: &mut [f64],
) -> Result<(), Fallback> {
    if matrix[..m * m].iter().chain(&residual[..m]).chain(&mult[..m]).any(|x| !x.is_finite()) {
        return Err(Fallback::InvalidStep);
    }
    let ActiveSetWork { active, sub_m, sub_b } = work;
    active.clear();
    active.extend((0..m).map(|k| mult[k] < 0.0 || residual[k] < 0.0));
    for _ in 0..4 * m + 8 {
        let mut a = 0;
        for k in 0..m {
            delta[k] = if active[k] { 0.0 } else { -mult[k] };
            a += usize::from(active[k]);
        }
        if a > 0 {
            sub_m.clear();
            sub_m.resize(a * a, 0.0);
            sub_b.clear();
            sub_b.resize(a, 0.0);
            let mut ii = 0;
            for k in 0..m {
                if !active[k] {
                    continue;
                }
                let mut b = residual[k];
                for k2 in 0..m {
                    if !active[k2] {
                        b -= matrix[k * m + k2] * delta[k2];
                    }
                }
                sub_b[ii] = b;
                let mut jj = 0;
                for k2 in 0..m {
                    if active[k2] {
                        sub_m[ii * a + jj] = matrix[k * m + k2];
                        jj += 1;
                    }
                }
                ii += 1;
            }
            if !dense_solve(sub_m, sub_b, a) {
                return Err(Fallback::SingularSystem);
            }
            let mut ii = 0;
            for k in 0..m {
                if active[k] {
                    delta[k] = sub_b[ii];
                    ii += 1;
                }
            }
        }
        // Release rows pushed past λ = 0 first; only when none is, admit rows that want tension.
        let mut changed = false;
        for k in 0..m {
            if active[k] && mult[k] + delta[k] > 0.0 {
                active[k] = false;
                changed = true;
            }
        }
        if !changed {
            for k in 0..m {
                if !active[k] {
                    let mut pred = residual[k];
                    for k2 in 0..m {
                        pred -= matrix[k * m + k2] * delta[k2];
                    }
                    if pred < -tol {
                        active[k] = true;
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            let ok = (0..m).all(|k| (mult[k] + delta[k]).is_finite() && mult[k] + delta[k] <= 0.0);
            return if ok { Ok(()) } else { Err(Fallback::InvalidStep) };
        }
    }
    Err(Fallback::ActiveSetUnsettled)
}

/// Gathers every row and evaluates its discrete equation at the current iterate.
///
/// Returns `(worst complementarity violation, largest slack pull)`. Both are NaN when any row's
/// error or residual is not finite: `f64::max` and `f64::min` return the other operand when one is
/// NaN, so a plain running maximum would silently skip a poisoned row and report convergence.
fn gather_all(es: &[Entity], js: &mut [Joint], rows: &[Row], ws: &mut Workspace, mult: &[f64]) -> (f64, f64) {
    let Workspace { states, live, .. } = ws;
    live.clear();
    let (mut worst, mut slack_pull): (f64, f64) = (0.0, 0.0);
    let mut finite = true;
    for (r, row) in rows.iter().enumerate() {
        let st = &mut states[r];
        let error = gather(es, js, row, &mut st.bodies, &mut st.spins, &mut st.directions, &mut st.joint_flags);
        st.error = error;
        // XPBD damping acts on the row's lengthening this step at the current iterate.
        let mut disp = st.spins.iter().map(|s| s.disp).sum::<f64>();
        for b in st.bodies.iter() {
            let e = &es[b.id];
            if e[53] != 0.0 {
                disp += dot(b.gc, sub(v(e, 0), v(e, 7)));
            }
            disp += dot(b.arm, rotation_vector(e));
        }
        st.residual = -error - row.alpha * mult[r] + row.gamma * disp;
        if !error.is_finite() || !st.residual.is_finite() || !mult[r].is_finite() {
            finite = false;
            continue;
        }
        if error <= EPS && mult[r] == 0.0 {
            // Dormant, as in `solve_row`: a geometrically slack cable carries no force. If damping
            // alone would pull it taut (r < 0), whether the sweeps wake it depends on transient
            // geometry of their own path, which a simultaneous solve does not reproduce.
            slack_pull = slack_pull.max(-st.residual);
            continue;
        }
        live.push(r);
        // Complementarity: λ < 0 needs r = 0; λ = 0 needs r ≥ 0.
        let violation = if mult[r] < 0.0 { st.residual.abs() } else { (-st.residual).max(0.0) };
        worst = worst.max(violation);
        // An active row that is geometrically slack is held only by damping.
        if mult[r] < 0.0 && error < -EPS {
            slack_pull = slack_pull.max(-error);
        }
    }
    if finite { (worst, slack_pull) } else { (f64::NAN, f64::NAN) }
}

/// True when any torque-limited motor of a row would carry more than `margin` of its limit.
fn loads_limit(rows: &[Row], states: &[RowState], live: &[usize], total: impl Fn(usize, usize) -> f64, margin: f64) -> bool {
    live.iter().enumerate().any(|(k, &r)| {
        let row = &rows[r];
        states[r].spins.iter().any(|s| {
            s.active
                && s.limit.is_finite()
                && s.limit >= 0.0
                && row.inv_dt2 > 0.0
                && s.grad_f.abs() > EPS
                && total(k, r).abs() * row.inv_dt2 * s.grad_f.abs() > margin * s.limit + EPS
        })
    })
}

/// Writes the per-joint outputs of the current multipliers and loads the spools with `dl`.
fn write_outputs(es: &mut [Entity], js: &mut [Joint], rows: &[Row], ws: &Workspace, mult: &[f64], dl: &[f64], first: bool) {
    for (k, &r) in ws.live.iter().enumerate() {
        let row = &rows[r];
        let st = &ws.states[r];
        for sp in st.spins.iter() {
            load(es, *sp, row, dl[k], first);
        }
        for (i, j) in js[row.start..row.end].iter_mut().enumerate() {
            let share = j[38] * mult[r];
            j[37] = st.joint_flags[i] as f64;
            j[31] = share;
            put_v(j, 32, scale(st.directions[i], share * row.inv_dt2));
            j[35] = share.abs() * row.inv_dt2;
        }
    }
}

/// One row's state at the end of a solve, for checking the discrete equations directly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RowAudit {
    /// Multiplier (λ ≤ 0 is tension).
    pub lambda: f64,
    /// Constraint value C = Σd − Σr of the final state (m); positive is stretched.
    pub error: f64,
    /// Residual r = −C − αλ + γ·d of the final state. KKT: λ < 0 ⇒ r = 0, λ = 0 ⇒ r ≥ 0.
    pub residual: f64,
    /// Skipped by the production rule for geometrically slack rows (C ≤ ε and λ = 0).
    pub dormant: bool,
}
impl RowAudit {
    /// Complementarity violation (m) in the sense the solvers use.
    pub fn violation(&self) -> f64 {
        if !self.residual.is_finite() || !self.lambda.is_finite() {
            // `f64::max` would turn a NaN residual into 0, i.e. report a poisoned row as satisfied.
            return f64::NAN;
        }
        if self.lambda < 0.0 { self.residual.abs() } else { (-self.residual).max(0.0) }
    }
}
/// Evaluates every row's discrete equation at the current state and multipliers, whichever
/// solver produced them.
pub(crate) fn audit(es: &[Entity], js: &mut [Joint], rows: &[Row], ws: &mut Workspace, mult: &[f64], out: &mut Vec<RowAudit>) {
    if ws.states.len() < rows.len() {
        ws.states.resize_with(rows.len(), RowState::default);
    }
    gather_all(es, js, rows, ws, mult);
    out.clear();
    for (r, row) in rows.iter().enumerate() {
        let st = &ws.states[r];
        let _ = row;
        out.push(RowAudit {
            lambda: mult[r],
            error: st.error,
            residual: st.residual,
            dormant: st.error <= EPS && mult[r] == 0.0,
        });
    }
}

/// Attempts the coupled solve. On `Err` the entities, joints and multipliers hold a
/// half-finished iterate: the caller must restore them (see the module contract).
pub(crate) fn solve(
    es: &mut [Entity],
    js: &mut [Joint],
    members: &[Vec<usize>],
    rows: &[Row],
    mult: &mut [f64],
    ws: &mut Workspace,
    cfg: &CoupledConfig,
) -> Result<(usize, f64, f64), Fallback> {
    if !cfg.is_valid() {
        return Err(Fallback::InvalidConfig);
    }
    let n = rows.len();
    if rows.iter().any(|r| r.zero) {
        return Err(Fallback::ZeroStiffnessRow);
    }
    if ws.states.len() < n {
        ws.states.resize_with(n, RowState::default);
    }
    if ws.dense.len() < es.len() * 6 {
        ws.dense.resize(es.len() * 6, 0.0);
    }
    let mut passes = 0;
    let mut nonlinearity = 0.0;
    loop {
        let (worst, slack_pull) = gather_all(es, js, rows, ws, mult);
        if !worst.is_finite() || mult.iter().any(|m| !m.is_finite() || *m > 0.0) {
            return Err(Fallback::InvalidStep);
        }
        if loads_limit(rows, &ws.states, &ws.live, |_, r| mult[r], cfg.torque_margin) {
            return Err(Fallback::TorqueMargin);
        }
        if passes == 1 {
            nonlinearity = worst;
        }
        if passes == 1 && worst > cfg.linearization_limit {
            return Err(Fallback::Nonlinear);
        }
        if worst <= cfg.tolerance {
            if cfg.decline_slack_held && slack_pull > cfg.tolerance {
                return Err(Fallback::SlackDamping);
            }
            ws.delta.clear();
            ws.delta.resize(ws.live.len(), 0.0);
            write_outputs(es, js, rows, ws, mult, &ws.delta, false);
            return Ok((passes, worst, nonlinearity));
        }
        if passes >= cfg.max_passes {
            return Err(Fallback::PassBudget);
        }
        let Workspace { states, dense, touched, matrix, live, delta, work } = ws;
        for &r in live.iter() {
            let row = &rows[r];
            let st = &mut states[r];
            angular_response(es, members, &mut st.bodies, &st.spins, &mut st.groups, &mut st.rotors, &mut st.response);
            st.denom = mechanical(es, &st.bodies, &st.spins, &st.response);
            // Rows that cannot respond are skipped by the sweeps; one carrying force cannot be.
            if (1.0 + row.gamma) * st.denom + row.alpha <= EPS && mult[r] != 0.0 {
                return Err(Fallback::SingularSystem);
            }
        }
        live.retain(|&r| (1.0 + rows[r].gamma) * states[r].denom + rows[r].alpha > EPS);
        let m = live.len();
        for &r in live.iter() {
            linearize(es, &mut states[r]);
        }
        // matrix[k][j] = Σ J_k·U_j + γ_k Σ Jd_k·U_j + α_k δ_kj
        matrix.clear();
        matrix.resize(m * m, 0.0);
        for (jj, &rj) in live.iter().enumerate() {
            touched.clear();
            for &(slot, u) in &states[rj].uv {
                dense[slot] += u;
                touched.push(slot);
            }
            for (kk, &rk) in live.iter().enumerate() {
                let (mut kc, mut kd) = (0.0, 0.0);
                for &(slot, jv) in &states[rk].jv {
                    kc += jv * dense[slot];
                }
                for &(slot, dv) in &states[rk].dv {
                    kd += dv * dense[slot];
                }
                matrix[kk * m + jj] = kc + rows[rk].gamma * kd + if kk == jj { rows[rk].alpha } else { 0.0 };
            }
            for &slot in touched.iter() {
                dense[slot] = 0.0;
            }
        }
        let residual: Vec<f64> = live.iter().map(|&r| states[r].residual).collect();
        let current: Vec<f64> = live.iter().map(|&r| mult[r]).collect();
        delta.clear();
        delta.resize(m, 0.0);
        active_set_step(matrix, m, &residual, &current, cfg.tolerance, work, delta)?;
        if loads_limit(rows, states, live, |k, r| mult[r] + delta[k], cfg.torque_margin) {
            return Err(Fallback::TorqueMargin);
        }
        for (k, &r) in live.iter().enumerate() {
            mult[r] += delta[k];
        }
        write_outputs(es, js, rows, ws, mult, &ws.delta, passes == 0);
        for (k, &r) in ws.live.iter().enumerate() {
            let l = ws.delta[k];
            let st = &ws.states[r];
            if l == 0.0 || st.denom <= EPS {
                continue;
            }
            st.response.apply(es, l);
            for b in st.bodies.iter() {
                correct(es, b, l);
            }
            for sp in st.spins.iter() {
                if !st.response.owns(sp.id) {
                    correct_spin(es, sp, l);
                }
            }
        }
        passes += 1;
    }
}
