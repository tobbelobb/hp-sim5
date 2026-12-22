//! Linearly implicit unilateral cable constraints. All rows use one prediction
//! of the routed geometry. Solve in multiplier space before committing any
//! translation, shaft rotation or torque to the world.
use super::*;
use crate::engine::StepError;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinearError {
    SingularSystem,
    ActiveSetUnsettled,
    InvalidStep,
}

#[derive(Default)]
struct RowState {
    bodies: Vec<Body>,
    spins: Vec<Spin>,
    groups: Vec<(usize, V, V)>,
    rotors: Vec<(usize, V, V, f64, f64, f64)>,
    response: AngularResponse,
    directions: Vec<V>,
    joint_flags: Vec<u32>,
    // Shortening per coordinate, and inverse-mass response per impulse.
    compliance: f64,
    diagonal: f64,
    jv: Vec<(usize, f64)>,
    uv: Vec<(usize, f64)>,
}

#[derive(Default)]
pub(crate) struct Workspace {
    states: Vec<RowState>,
    motion: Vec<f64>,
    rhs: Vec<f64>,
    lambda: Vec<f64>,
    block: BlockWorkspace,
}

#[derive(Default)]
struct BlockWorkspace {
    matrix: Vec<f64>,
    column: Vec<f64>,
    lambda: Vec<f64>,
    delta: Vec<f64>,
    step: Vec<f64>,
    work: ActiveSetWork,
}

const LENGTH_TOLERANCE: f64 = 1e-12;
const MAX_DENSE_ROWS: usize = 64;
// Passes over the rows a step may use before it is rejected. Ordinary steps balance long
// before this; the cap only bounds pathological workloads.
const MAX_PASSES: usize = 256;

// Only shared mobile coordinates can transmit an impulse between rows.
// Partition large systems so unrelated cables cannot change the method
// used for a small, stiff subsystem.
fn connected_rows(states: &[RowState], coordinates: usize) -> Vec<Vec<usize>> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut parent: Vec<_> = (0..states.len()).collect();
    let mut owner = vec![usize::MAX; coordinates];
    for (r, row) in states.iter().enumerate() {
        for &(i, _) in row.jv.iter().chain(&row.uv) {
            if owner[i] == usize::MAX {
                owner[i] = r;
            } else {
                let a = root(&mut parent, owner[i]);
                let b = root(&mut parent, r);
                parent[b] = a;
            }
        }
    }
    let mut groups = vec![Vec::new(); states.len()];
    for r in 0..states.len() {
        groups[root(&mut parent, r)].push(r);
    }
    groups
}

fn linearize(es: &[Entity], st: &mut RowState) {
    st.jv.clear();
    st.uv.clear();
    for b in &st.bodies {
        let e = &es[b.id];
        let o = b.id * 6;
        for a in 0..3 {
            if e[ent::INV_MASS] > 0.0 {
                st.jv.push((o + a, b.gc[a]));
                st.uv.push((o + a, b.gf[a] * e[ent::INV_MASS]));
            }
        }
        if !b.coupled && e[ent::ROTATES] != 0.0 && e[ent::HAS_ORIENTATION] != 0.0 {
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
        }
        if !st.response.owns(sp.id) && sp.inv > 0.0 && sp.grad.abs() > EPS {
            for a in 0..3 {
                st.uv
                    .push((sp.id * 6 + 3 + a, sp.inv * sp.grad_f * sp.axis[a]));
            }
        }
    }
    st.uv.retain(|&(_, v)| v != 0.0);
    st.jv.retain(|&(_, v)| v != 0.0);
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
) -> Result<(), LinearError> {
    if !tol.is_finite()
        || tol <= 0.0
        || matrix[..m * m]
            .iter()
            .chain(&residual[..m])
            .chain(&mult[..m])
            .any(|x| !x.is_finite())
    {
        return Err(LinearError::InvalidStep);
    }
    let ActiveSetWork {
        active,
        sub_m,
        sub_b,
    } = work;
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
                return Err(LinearError::SingularSystem);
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
                let mut pred = residual[k];
                for k2 in 0..m {
                    pred -= matrix[k * m + k2] * delta[k2];
                }
                if !pred.is_finite() {
                    return Err(LinearError::InvalidStep);
                }
                if !active[k] && pred < -tol {
                    active[k] = true;
                    changed = true;
                } else if active[k] && pred.abs() > tol {
                    return Err(LinearError::ActiveSetUnsettled);
                }
            }
        }
        if !changed {
            let ok = (0..m).all(|k| (mult[k] + delta[k]).is_finite() && mult[k] + delta[k] <= 0.0);
            return if ok {
                Ok(())
            } else {
                Err(LinearError::InvalidStep)
            };
        }
    }
    Err(LinearError::ActiveSetUnsettled)
}

// Backward Euler for a Kelvin–Voigt rope in tension. With extension C,
// T = max(0, k*C + b*(C - max(0, C_previous))/dt). This is zero
// whenever C < 0 and charges damping only for the stretched part of onset.
// Divide each row by its dynamic stiffness to keep the residual in metres.
fn equation(row: &Row, error: f64, displacement: f64) -> (f64, f64) {
    let previous_stretch = (error + displacement).max(0.0);
    if row.zero {
        if row.damping_step > 0.0 {
            (previous_stretch - error, 1.0 / row.damping_step)
        } else {
            (0.0, f64::INFINITY)
        }
    } else {
        let scale = 1.0 / (1.0 + row.gamma);
        (
            row.gamma * scale * previous_stretch - error,
            row.alpha * scale,
        )
    }
}

fn shortening(row: &RowState, motion: &[f64]) -> f64 {
    row.jv.iter().map(|&(i, g)| motion[i] * g).sum()
}

fn solve_multipliers(ws: &mut Workspace) -> Result<(), StepError> {
    let n = ws.states.len();
    ws.motion.fill(0.0);
    for row in &mut ws.states {
        for &(i, u) in &row.uv {
            ws.motion[i] += u;
        }
        row.diagonal = row.compliance + shortening(row, &ws.motion);
        if !row.diagonal.is_finite() {
            return Err(StepError::NonFinite);
        }
        for &(i, _) in &row.uv {
            ws.motion[i] = 0.0;
        }
    }
    if n <= MAX_DENSE_ROWS {
        solve_block(
            &ws.states,
            &ws.rhs,
            0..n,
            &mut ws.motion,
            &mut ws.block,
        )?;
        std::mem::swap(&mut ws.lambda, &mut ws.block.lambda);
    } else {
        ws.lambda.resize(n, 0.0);
        for group in connected_rows(&ws.states, ws.motion.len()) {
            if group.is_empty() {
                continue;
            }
            solve_block(
                &ws.states,
                &ws.rhs,
                group.iter().copied(),
                &mut ws.motion,
                &mut ws.block,
            )?;
            for (r, &lambda) in group.into_iter().zip(&ws.block.lambda) {
                ws.lambda[r] = lambda;
            }
        }
    }
    Ok(())
}

fn solve_block(
    states: &[RowState],
    rhs: &[f64],
    indices: impl ExactSizeIterator<Item = usize> + Clone,
    motion: &mut [f64],
    ws: &mut BlockWorkspace,
) -> Result<(), StepError> {
    let n = indices.len();
    ws.lambda.clear();
    ws.lambda.resize(n, 0.0);
    ws.delta.resize(n, 0.0);
    for pass in 0..MAX_PASSES {
        // Store U*lambda in the shared coordinate vector. A pass costs
        // linear work in the number of row entries, even for large scenes.
        for (r, id) in indices.clone().enumerate() {
            let st = &states[id];
            if st.diagonal <= 0.0 {
                continue;
            }
            let residual = rhs[id] - shortening(st, motion) - st.compliance * ws.lambda[r];
            let trial = ws.lambda[r] + residual / st.diagonal;
            if !trial.is_finite() {
                return Err(StepError::NonFinite);
            }
            let next = trial.min(0.0);
            let delta = next - ws.lambda[r];
            ws.lambda[r] = next;
            for &(i, u) in &st.uv {
                motion[i] += u * delta;
            }
        }
        // A later pass accumulates rounded differences. Check the actual
        // motion that these final multipliers would apply to the bodies.
        if pass > 0 {
            rebuild_motion(states, indices.clone(), &ws.lambda, motion);
        }
        if balanced(states, rhs, indices.clone(), motion, ws)? {
            return Ok(());
        }
        if pass == 0 && n <= MAX_DENSE_ROWS {
            // Assemble the small coupled system only when a pass leaves
            // other rows out of balance. Singular active blocks continue
            // refining the same multipliers in the coordinate vector.
            ws.matrix.resize(n * n, 0.0);
            ws.step.resize(n, 0.0);
            let column = &mut ws.column;
            column.resize(motion.len(), 0.0);
            for (j, id) in indices.clone().enumerate() {
                let st = &states[id];
                for &(i, u) in &st.uv {
                    column[i] += u;
                }
                for (i, other) in indices.clone().enumerate() {
                    let row = &states[other];
                    ws.matrix[i * n + j] = shortening(row, column);
                }
                ws.matrix[j * n + j] = st.diagonal;
                for &(i, _) in &st.uv {
                    column[i] = 0.0;
                }
            }
            if active_set_step(
                &ws.matrix,
                n,
                &ws.delta,
                &ws.lambda,
                LENGTH_TOLERANCE,
                &mut ws.work,
                &mut ws.step,
            )
            .is_ok()
            {
                for (l, d) in ws.lambda.iter_mut().zip(&ws.step) {
                    *l += d;
                }
                rebuild_motion(states, indices.clone(), &ws.lambda, motion);
                if balanced(states, rhs, indices.clone(), motion, ws)? {
                    return Ok(());
                }
            }
        }
    }
    Err(StepError::Unconverged)
}

fn rebuild_motion(
    states: &[RowState],
    indices: impl Iterator<Item = usize> + Clone,
    lambda: &[f64],
    motion: &mut [f64],
) {
    for id in indices.clone() {
        for &(i, _) in &states[id].uv {
            motion[i] = 0.0;
        }
    }
    for (id, l) in indices.zip(lambda) {
        for &(i, u) in &states[id].uv {
            motion[i] += u * l;
        }
    }
}

fn balanced(
    states: &[RowState],
    rhs: &[f64],
    indices: impl Iterator<Item = usize>,
    motion: &[f64],
    ws: &mut BlockWorkspace,
) -> Result<bool, StepError> {
    let mut settled = true;
    for (r, id) in indices.enumerate() {
        let st = &states[id];
        let residual = rhs[id] - shortening(st, motion) - st.compliance * ws.lambda[r];
        if !residual.is_finite() {
            return Err(StepError::NonFinite);
        }
        ws.delta[r] = residual;
        settled &=
            residual >= -LENGTH_TOLERANCE && (ws.lambda[r] == 0.0 || residual <= LENGTH_TOLERANCE);
    }
    Ok(settled)
}

pub(crate) fn solve(
    es: &mut [Entity],
    js: &mut [Joint],
    members: &[Vec<usize>],
    rows: &[Row],
    dt: f64,
    ws: &mut Workspace,
) -> Result<(), StepError> {
    let n = rows.len();
    ws.states.resize_with(n, RowState::default);
    ws.motion.resize(es.len() * 6, 0.0);
    ws.rhs.resize(n, 0.0);
    for (i, (row, st)) in rows.iter().zip(&mut ws.states).enumerate() {
        let error = gather(
            es,
            js,
            row,
            &mut st.bodies,
            &mut st.spins,
            &mut st.directions,
            &mut st.joint_flags,
        );
        let mut disp = 0.0;
        if row.gamma > 0.0 || row.zero {
            for b in &st.bodies {
                let e = &es[b.id];
                if e[ent::HAS_PREV_POSITION] != 0.0 {
                    disp += dot(b.gc, sub(v(e, ent::POSITION), v(e, ent::PREV_POSITION)));
                }
                // A shaft's rotation is already counted by its spin coordinate.
                if !st.spins.iter().any(|sp| sp.id == b.id) {
                    disp += dot(b.arm, rotation_vector(e));
                }
            }
            disp += st.spins.iter().map(|sp| sp.disp).sum::<f64>();
        }
        if !(error + disp).is_finite()
            || !row.alpha.is_finite()
            || !row.gamma.is_finite()
            || !row.damping_step.is_finite()
        {
            return Err(StepError::NonFinite);
        }
        let (rhs, compliance) = equation(row, error, disp);
        ws.rhs[i] = rhs;
        angular_response(
            es,
            members,
            &mut st.bodies,
            &st.spins,
            &mut st.groups,
            &mut st.rotors,
            &mut st.response,
        );
        linearize(es, st);
        if row.zero && row.damping_step == 0.0 {
            st.uv.clear();
            st.jv.clear();
            ws.rhs[i] = 0.0;
            st.compliance = 1.0;
        } else {
            st.compliance = compliance;
        }
    }
    // The unilateral point contacts share the cable solve and its predicted
    // pose. Even a positive gap may close under the other rows' impulses.
    let mut reactions = Vec::new();
    for e in es.iter_mut() {
        e[ent::BED_FORCE] = 0.0;
        e[ent::MATERIAL_FORCE] = 0.0;
        e[ent::CONTACT_LOAD] = 0.0;
    }
    for (index, member) in es.iter().enumerate() {
        let radius = member[ent::BED_RADIUS];
        let probe = radius > 0.0 && member[ent::PARENT] >= 0.0;
        if (!probe && member[ent::NOZZLE_ACTIVE] == 0.0) || dt <= EPS {
            continue;
        }
        let (id, local) = if probe {
            (member[ent::PARENT] as usize, v(member, ent::LOCAL_POSITION))
        } else {
            (index, v(member, ent::TIP_LOCAL))
        };
        let e = &es[id];
        let offset = rotate(q(e, ent::ORIENTATION), local);
        let z = e[ent::POSITION + 2] + offset[2] - if probe { radius } else { 0.0 };
        // The nozzle is always included. Cull frame points well outside
        // contact range to keep the common level-print solve small.
        if probe && z > 0.005 {
            continue;
        }
        let tip = add(v(e, ent::POSITION), offset);
        for (slot, top, compliance) in [
            (ent::BED_FORCE, 0.0, 0.0),
            (ent::MATERIAL_FORCE, e[ent::MATERIAL_TOP], e[ent::MATERIAL_COMPLIANCE]),
            (ent::MATERIAL_FORCE, e[ent::BACKING_TOP], e[ent::BACKING_COMPLIANCE]),
        ] {
            let (normal, gap) = if slot == ent::BED_FORCE {
                ([0.0, 0.0, 1.0], z)
            } else {
                if probe || compliance <= 0.0 {
                    continue;
                }
                let normal = material_normal(e);
                (normal, dot(tip, normal) - top)
            };
            let torque = cross(offset, normal);
            let mut st = RowState::default();
            st.bodies.push(Body {
                id, gc: normal, gf: normal, ac: torque, af: torque, arm: torque, coupled: false,
            });
            angular_response(
                es, members, &mut st.bodies, &st.spins, &mut st.groups,
                &mut st.rotors, &mut st.response,
            );
            linearize(es, &mut st);
            if st.jv.is_empty() || st.uv.is_empty() {
                continue;
            }
            st.compliance = compliance / (dt * dt);
            ws.rhs.push(gap);
            ws.states.push(st);
            reactions.push((id, slot, index));
        }
    }
    solve_multipliers(ws)?;
    // At a guide, |x| has a corner. An independent point mass drawn
    // radially to a fixed guide can stop at its centre. Extending the
    // initial tangent past the centre gives a negative segment length.
    // Once a segment collapses its shortening is fixed at its initial
    // length; the remaining spans and the rope compliance carry the load.
    let mut bounds = Vec::new();
    loop {
        let old_size = ws.rhs.len();
        for (r, row) in rows.iter().enumerate() {
            if row.end - row.start < 2 || ws.lambda[r] == 0.0 {
                continue;
            }
            for (k, j) in js[row.start..row.end].iter().enumerate() {
                for side in 0..2 {
                    let id = j[joint::ENTITY_A + side] as usize;
                    let guide = j[joint::ENTITY_B - side] as usize;
                    let e = &es[id];
                    let inv_mass = e[ent::INV_MASS];
                    if inv_mass <= 0.0
                        || e[ent::PARENT] >= 0.0
                        || e[ent::HAS_ORIENTATION] != 0.0
                        || es[guide][ent::PARENT] >= 0.0
                        || es[guide][ent::INV_MASS] > 0.0
                        || es[guide][ent::HAS_ORIENTATION] != 0.0
                    {
                        continue;
                    }
                    let joint = row.start + k;
                    if bounds.iter().any(|&(index, _)| index == joint) {
                        continue;
                    }
                    let guide_point = attachment(es, guide, v(j, if side == 0 { joint::LOCAL_B } else { joint::LOCAL_A }));
                    let mass_point = attachment(es, id, v(j, if side == 0 { joint::LOCAL_A } else { joint::LOCAL_B }));
                    let arm = sub(guide_point, mass_point);
                    let distance = length(arm);
                    if distance <= EPS
                        || -ws.lambda[r] * inv_mass * j[joint::WEIGHT] <= distance
                        || js
                            .iter()
                            .filter(|j| j[joint::BODY_A] == id as f64 || j[joint::BODY_B] == id as f64)
                            .count()
                            != 1
                    {
                        continue;
                    }
                    // Add length >= 0 to the same complementarity problem.
                    // This mass has just one radial force. Its added row
                    // couples only to that rope and can also become inactive.
                    let mut bound = RowState::default();
                    for (axis, g) in scale(arm, -1.0 / distance).into_iter().enumerate() {
                        bound.jv.push((id * 6 + axis, g));
                        bound.uv.push((id * 6 + axis, inv_mass * g));
                    }
                    ws.states.push(bound);
                    ws.rhs.push(distance);
                    bounds.push((joint, r));
                }
            }
        }
        if old_size == ws.rhs.len() {
            break;
        }
        solve_multipliers(ws)?;
    }
    for ((row, st), &l) in rows.iter().zip(&ws.states).zip(&ws.lambda) {
        for &s in &st.spins {
            load(es, s, row, l, true);
        }
        for (i, j) in js[row.start..row.end].iter_mut().enumerate() {
            let share = j[joint::WEIGHT] * l;
            j[joint::LAMBDA] = share;
            put_v(j, joint::FORCE, scale(st.directions[i], share * row.inv_dt2));
            j[joint::TENSION] = share.abs() * row.inv_dt2;
            if !j[joint::TENSION].is_finite() {
                return Err(StepError::NonFinite);
            }
            j[joint::FLAGS] = st.joint_flags[i] as f64;
        }
    }
    for &(id, _, _) in &reactions {
        es[id][ent::BED_FORCE] = 0.0;
        es[id][ent::MATERIAL_FORCE] = 0.0;
    }
    for (i, &(id, slot, index)) in reactions.iter().enumerate() {
        let load = -ws.lambda[n + i] / (dt * dt);
        es[id][slot] += load;
        if slot == ent::BED_FORCE {
            es[index][ent::CONTACT_LOAD] += load;
        }
    }
    for (k, (j, r)) in bounds.into_iter().enumerate() {
        let reaction = ws.lambda[n + reactions.len() + k];
        let share = js[j][joint::LAMBDA] - reaction;
        let direction = ws.states[r].directions[j - rows[r].start];
        js[j][joint::LAMBDA] = share;
        js[j][joint::TENSION] = share.abs() * rows[r].inv_dt2;
        if !js[j][joint::TENSION].is_finite() {
            return Err(StepError::NonFinite);
        }
        put_v(&mut js[j], joint::FORCE, scale(direction, share * rows[r].inv_dt2));
    }
    // Relative rotor rotations use the predicted carrier frame. Apply them
    // before rotating carriers, then body synchronization composes the two.
    for mounted in [true, false] {
        for (id, d) in ws.motion.chunks_exact(6).enumerate() {
            if (es[id][ent::PARENT] >= 0.0) != mounted {
                continue;
            }
            let translation = scale(v(d, 0), -1.0);
            if translation != [0.0; 3] {
                let pos = add(v(&es[id], ent::POSITION), translation);
                put_v(&mut es[id], ent::POSITION, pos);
                es[id][ent::MOVED] = 1.0;
            }
            let rotation = scale(v(d, 3), -1.0);
            let angle = length(rotation);
            if !angle.is_finite() {
                return Err(StepError::NonFinite);
            }
            if angle > 0.0 {
                let orient = qnorm(mul(
                    axis_angle(scale(rotation, 1.0 / angle), angle),
                    q(&es[id], ent::ORIENTATION),
                ));
                put_q(&mut es[id], ent::ORIENTATION, orient);
                es[id][ent::ROTATED] = 1.0;
                update_local(es, id);
            }
        }
    }
    Ok(())
}

/// Prevent rigid bed depenetration from launching a body upward when it
/// starts a step below z = 0. Zero restitution on active rigid bed contacts.
pub(crate) fn arrest_bed_rebound(es: &mut [Entity]) {
    let normal = [0.0, 0.0, 1.0];
    for _ in 0..8 {
        let mut changed = false;
        for index in 0..es.len() {
            let probe = &es[index];
            let radius = probe[ent::BED_RADIUS];
            let is_probe = radius > 0.0 && probe[ent::PARENT] >= 0.0;
            if probe[ent::CONTACT_LOAD] <= 0.0 {
                continue;
            }
            let (id, local, arm_radius) = if is_probe {
                (probe[ent::PARENT] as usize, v(probe, ent::LOCAL_POSITION), radius)
            } else {
                (index, v(probe, ent::TIP_LOCAL), 0.0)
            };
            let e = &mut es[id];
            if e[ent::INV_MASS] <= 0.0 {
                continue;
            }
            let mut arm = rotate(q(e, ent::ORIENTATION), local);
            arm[2] -= arm_radius;
            let velocity = v(e, ent::VELOCITY);
            let omega = v(e, ent::ANGULAR_VELOCITY);
            let vn = velocity[2] + cross(omega, arm)[2];
            if vn <= EPS {
                continue;
            }
            let torque = cross(arm, normal);
            let angular = if e[ent::ROTATES] != 0.0 { world_inverse(e, torque) } else { [0.0; 3] };
            let inverse_mass = e[ent::INV_MASS];
            let denom = inverse_mass + dot(torque, angular);
            if denom > EPS {
                let impulse = vn / denom;
                put_v(e, ent::VELOCITY, sub(velocity, scale(normal, inverse_mass * impulse)));
                put_v(e, ent::ANGULAR_VELOCITY, sub(omega, scale(angular, impulse)));
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
}

fn material_normal(e: &Entity) -> V {
    let face = e[ent::NOZZLE_ACTIVE];
    let sign = face.signum();
    match face.abs() as u8 {
        2 => [sign, 0.0, 0.0],
        3 => [0.0, sign, 0.0],
        _ => [0.0, 0.0, sign],
    }
}

/// Keep the bed and material impulses separate. At the foot of a wall
/// their tangent planes are perpendicular, even on the same nozzle.
pub(crate) fn contact_friction(es: &mut [Entity], dt: f64, bed_mu: f64) {
    for index in 0..es.len() {
        let probe = &es[index];
        let bed = probe[ent::CONTACT_LOAD];
        let material = probe[ent::MATERIAL_FORCE];
        if bed <= 0.0 && material <= 0.0 {
            continue;
        }
        let mu = probe[ent::CONTACT_FRICTION];
        let radius = probe[ent::BED_RADIUS];
        let is_probe = radius > 0.0 && probe[ent::PARENT] >= 0.0;
        if !is_probe && probe[ent::NOZZLE_ACTIVE] == 0.0 {
            continue;
        }
        let (id, local, arm_radius) = if is_probe {
            (probe[ent::PARENT] as usize, v(probe, ent::LOCAL_POSITION), radius)
        } else {
            (index, v(probe, ent::TIP_LOCAL), 0.0)
        };
        let e = &mut es[id];
        let mut arm = rotate(q(e, ent::ORIENTATION), local);
        arm[2] -= arm_radius;
        let bed_friction = if is_probe || !bed_mu.is_finite() { mu } else { bed_mu };
        apply_friction(e, arm, [0.0, 0.0, 1.0], bed, bed_friction, dt);
        if !is_probe && material > 0.0 {
            apply_friction(e, arm, material_normal(e), material, mu, dt);
        }
    }
}

/// Limit the impulse to the one that arrests slip at the contact point.
fn apply_friction(e: &mut Entity, arm: V, normal: V, load: f64, mu: f64, dt: f64) {
    if load <= 0.0 || !mu.is_finite() || mu <= 0.0 {
        return;
    }
    let velocity = v(e, ent::VELOCITY);
    let omega = v(e, ent::ANGULAR_VELOCITY);
    let point_velocity = add(velocity, cross(omega, arm));
    let slip = sub(point_velocity, scale(normal, dot(point_velocity, normal)));
    let speed = length(slip);
    if speed <= EPS || e[ent::INV_MASS] <= 0.0 {
        return;
    }
    let direction = scale(slip, 1.0 / speed);
    let torque = cross(arm, direction);
    let angular = if e[ent::ROTATES] != 0.0 { world_inverse(e, torque) } else { [0.0; 3] };
    let inverse_mass = e[ent::INV_MASS];
    let stop = speed / (inverse_mass + dot(torque, angular));
    let impulse = (mu * load * dt).min(stop);
    // Apply the same impulse to the step's displacement. Otherwise even a
    // stopped contact keeps the entire predicted tangential drift each step.
    let dv = scale(direction, inverse_mass * impulse);
    let pos = sub(v(e, ent::POSITION), scale(dv, dt));
    put_v(e, ent::POSITION, pos);
    let rate = length(angular);
    if rate > EPS {
        let turn = axis_angle(scale(angular, 1.0 / rate), -rate * impulse * dt);
        let orientation = qnorm(mul(turn, q(e, ent::ORIENTATION)));
        put_q(e, ent::ORIENTATION, orientation);
    }
    put_v(e, ent::VELOCITY, sub(velocity, dv));
    put_v(e, ent::ANGULAR_VELOCITY, sub(omega, scale(angular, impulse)));
}
