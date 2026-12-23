//! Lines that touch things: the engine's own, temporary cable links.
//!
//! Where a free span meets the edge of a solid block, the block pulls on the
//! line as a pinhole with friction would. So for the length of a step the span
//! is split there, with a `link_kind::CONTACT` link on the edge, and the solver
//! needs to know nothing else. Before the step returns, the pieces are joined
//! again: the host never sees them in its path records, and its views of those
//! records stay valid.
//!
//! Almost no line touches anything almost all the time. A clear span records
//! how far its ends can move before it can touch, and until then costs one
//! comparison per end and step. One that can never meet the bed costs nothing
//! until something is printed.
use super::print_relief::{Relief, CELL, GIVE};
use super::*;

/// Lines closer to a surface than this are not lifted out of it (m).
const SLOP: f64 = 1e-5;
/// A line found cutting through a block is laid over its edge with the tension
/// it had, by lending it the length that takes. The loan is called in with
/// this time constant (s), so the line tightens without a jerk.
const LOAN_TIME: f64 = 0.25;
/// No more contacts than this on one span.
const MOST: usize = 24;
/// A line that slides over the print climbs and drops this much at once (m).
const CLIMB: f64 = 1e-3;
/// Values per contact in `PhysicsWorld::line_contacts`: path, segment, point,
/// and the tension of the line before and after it.
pub const OBSERVED: usize = 7;

/// An upright block, solid from its top all the way down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Block {
    pub low: [f64; 2],
    pub high: [f64; 2],
    pub top: f64,
}
impl Block {
    /// How far inside the block a point is, 0 outside.
    fn depth(&self, p: V) -> f64 {
        (0..2).fold(self.top - p[2], |depth, k| depth.min(p[k] - self.low[k]).min(self.high[k] - p[k])).max(0.0)
    }
    /// A lower bound for the distance from the block to the straight line from
    /// `a` to `b`, negative where they overlap: the widest gap along any axis
    /// that can separate them.
    pub fn clearance(&self, a: V, b: V) -> f64 {
        let d = sub(b, a);
        let mut gap = a[2].min(b[2]) - self.top;
        for k in 0..2 {
            gap = gap.max(a[k].min(b[k]) - self.high[k]).max(self.low[k] - a[k].max(b[k]));
            // Square to the line and to the two top edges that cross axis `k`.
            let (n, up) = if d[k] < 0.0 { (d[2], -d[k]) } else { (-d[2], d[k]) };
            let size = n.hypot(up);
            if size > EPS {
                let reach = (n * self.low[k]).max(n * self.high[k]) + up * self.top;
                gap = gap.max((n * a[k] + up * a[2] - reach) / size);
            }
        }
        // Square to the line and to the upright edges.
        let n = [-d[1], d[0]];
        let size = n[0].hypot(n[1]);
        if size > EPS {
            let at = n[0] * a[0] + n[1] * a[1];
            let (x, y) = ([n[0] * self.low[0], n[0] * self.high[0]], [n[1] * self.low[1], n[1] * self.high[1]]);
            gap = gap
                .max((at - x[0].max(x[1]) - y[0].max(y[1])) / size)
                .max((x[0].min(x[1]) + y[0].min(y[1]) - at) / size);
        }
        gap
    }
    /// Whether a contact is on one of this block's own edges, or on the print,
    /// which looks after its own.
    fn owns(&self, contact: &Contact) -> bool {
        contact.printed || (0..3).all(|k| match (contact.out[k], k) {
            (0.0, 2) => contact.ends[1] == self.top,
            (0.0, _) => contact.ends == [self.low[k], self.high[k]],
            (_, 2) => contact.at[2] == self.top,
            (out, _) => contact.at[k] == if out > 0.0 { self.high[k] } else { self.low[k] },
        })
    }
    /// The edge that the straight line from `a` to `b` must bend over first to
    /// stay out of the block, or None when it is clear. Of the ways over the
    /// top and round either side, the shortest move out of the block wins.
    fn crossing(&self, a: V, b: V) -> Option<Contact> {
        let d = sub(b, a);
        // The stretch above or in the block, and the side faces it enters and
        // leaves by: (how far along, axis, outward sign).
        let mut enter = (f64::NEG_INFINITY, 0, 0.0);
        let mut leave = (f64::INFINITY, 0, 0.0);
        for k in 0..2 {
            if d[k].abs() <= EPS {
                if a[k] <= self.low[k] || a[k] >= self.high[k] {
                    return None;
                }
                continue;
            }
            let (low, high) = ((self.low[k] - a[k]) / d[k], (self.high[k] - a[k]) / d[k]);
            let (near, far) = if d[k] > 0.0 { ((low, k, -1.0), (high, k, 1.0)) } else { ((high, k, 1.0), (low, k, -1.0)) };
            if near.0 > enter.0 {
                enter = near;
            }
            if far.0 < leave.0 {
                leave = far;
            }
        }
        if enter.0 >= leave.0 || leave.0 <= 0.0 || enter.0 >= 1.0 {
            return None;
        }
        // An end on a side face counts as outside the block.
        let through = enter.0 >= -1e-9 && leave.0 <= 1.0 + 1e-9;
        let mut over: Option<(f64, Contact)> = None;
        for (along, k, sign) in [enter, leave] {
            if !(-1e-9..=1.0 + 1e-9).contains(&along) {
                continue;
            }
            let height = self.top - a[2] - along * d[2];
            let depth = height * d[k].abs() / d[k].hypot(d[2]);
            if depth <= SLOP || over.as_ref().is_some_and(|best| best.0 >= depth) {
                continue;
            }
            let mut at = add(a, scale(d, along));
            at[k] = if sign > 0.0 { self.high[k] } else { self.low[k] };
            at[2] = self.top;
            let mut edge = [0.0; 3];
            edge[1 - k] = 1.0;
            let mut out = [0.0, 0.0, 1.0];
            out[k] = sign;
            over = Some((depth, Contact::new(at, edge, out, [self.low[1 - k], self.high[1 - k]])));
        }
        let (depth, over) = over?;
        if !through {
            return Some(over);
        }
        let flat = d[0].hypot(d[1]);
        let mut round: [Option<(f64, Option<Contact>)>; 2] = [None, None];
        for (x, sx) in [(self.low[0], -1.0), (self.high[0], 1.0)] {
            for (y, sy) in [(self.low[1], -1.0), (self.high[1], 1.0)] {
                let (rx, ry) = (x - a[0], y - a[1]);
                let off = (d[0] * ry - d[1] * rx) / flat;
                let side = &mut round[usize::from(off > 0.0)];
                if side.as_ref().is_some_and(|best| best.0 >= off.abs()) {
                    continue;
                }
                let along = (d[0] * rx + d[1] * ry) / (flat * flat);
                let z = a[2] + along * d[2];
                let fits = along > 0.0 && along < 1.0 && z < self.top;
                *side = Some((off.abs(), fits.then(|| {
                    Contact::new([x, y, z], [0.0, 0.0, 1.0], [sx, sy, 0.0], [f64::NEG_INFINITY, self.top])
                })));
            }
        }
        let mut best = (depth, over);
        for (off, contact) in round.into_iter().flatten() {
            if let (true, Some(contact)) = (off < best.0, contact) {
                best = (off, contact);
            }
        }
        (best.0 > SLOP).then_some(best.1)
    }
}

/// Where a line bends over an edge.
#[derive(Clone, Copy, Debug)]
pub(super) struct Contact {
    at: V,
    /// The edge's direction, and its two ends measured along it.
    edge: V,
    ends: [f64; 2],
    /// Out of the block, between its two faces that meet here.
    out: V,
    /// The link's slip state between steps.
    slip: f64,
    /// Whether it is on the print. Then `out` is straight up or level, and the
    /// line slides sideways, along `edge`.
    printed: bool,
}
impl Contact {
    fn new(at: V, edge: V, out: V, ends: [f64; 2]) -> Self {
        Self { at, edge, ends, out, slip: STICK, printed: false }
    }
    pub(super) fn on_print(at: V, out: V) -> Self {
        Self { printed: true, ..Self::new(at, [0.0; 3], out, [f64::NEG_INFINITY, f64::INFINITY]) }
    }
    /// Holds the line on the print. False when it no longer presses on it, or has
    /// slid off.
    fn cling(&mut self, before: V, after: V, ground: &Ground) -> bool {
        let along = norm(sub(after, before));
        let out = sub(self.out, scale(along, dot(self.out, along)));
        let pull = add(norm(sub(before, self.at)), norm(sub(after, self.at)));
        if length(out) < 0.1 || dot(pull, out) >= 0.0 {
            return false;
        }
        let top = self.out[2] > 0.0;
        if !top {
            // Follow the line as it turns.
            self.out = norm([out[0], out[1], 0.0]);
        }
        // Up and down a wall, or sideways on a top.
        self.edge = if top { norm(cross(along, out)) } else { Z };
        let mut was = self.at;
        if top {
            // If it stays here, it stays on what was printed here since.
            was[2] = ground.print.rest(was[0], was[1], ground.radius).map_or(was[2], |rest| rest.max(was[2]));
        }
        let length = |at: V| length(sub(before, at)) + length(sub(after, at));
        if !self.hold(before, after, ground.friction) {
            return false;
        }
        // The print that holds it is right below a top, and right behind a side.
        let inward = if top { 0.0 } else { -0.5 * CELL };
        let [x, y] = [0, 1].map(|k| self.at[k] + inward * self.out[k]);
        let Some(rest) = ground.print.rest(x, y, ground.radius) else { return false };
        if !top {
            // A line that slides down a wall may meet print that widens below.
            let below = ground.print.rest(self.at[0], self.at[1], ground.radius);
            return self.at[2] < rest - GIVE && below.is_none_or(|own| self.at[2] >= own - GIVE);
        }
        if rest < self.at[2] - CLIMB {
            return false;
        }
        self.at[2] = rest;
        // A line slides only to get shorter, and not up a wall or a slope.
        if self.at[..2] != was[..2] && length(self.at) > length(was) {
            self.at = was;
        }
        true
    }
    /// Moves the line along the edge until friction holds it, given its
    /// neighbouring points. False when it comes off the edge.
    fn hold(&mut self, before: V, after: V, friction: f64) -> bool {
        let here = dot(self.at, self.edge);
        // Each neighbour as its distance from the edge and its place along it.
        let legs = [before, after].map(|p| {
            let rel = sub(p, self.at);
            let along = dot(rel, self.edge);
            let off = sub(rel, scale(self.edge, along));
            (off, length(off), here + along)
        });
        // Pull per unit tension along the edge, and against it.
        let pull = |s: f64| {
            let (mut along, mut across) = (0.0, [0.0; 3]);
            for &(off, distance, place) in &legs {
                let size = distance.hypot(place - s).max(EPS);
                along += (place - s) / size;
                across = add(across, scale(off, 1.0 / size));
            }
            (along, across)
        };
        let (along, across) = pull(here);
        // Pressed into the corner, the line pulls against both faces. Faces
        // of the bed are square to the axes, and `cling` looks after the print.
        if !self.printed && (0..3).any(|k| self.out[k] != 0.0 && across[k] * self.out[k] >= 0.0) {
            return false;
        }
        if along.abs() <= friction * length(across) {
            return true;
        }
        // Without friction the line would run straight if the two faces were
        // unfolded into one. Friction stops it on the way there.
        let (near, far) = (legs[0].1, legs[1].1);
        let straight = (legs[0].2 * far + legs[1].2 * near) / (near + far);
        let (mut slips, mut holds) = (here, straight);
        if friction > 0.0 {
            for _ in 0..40 {
                let middle = 0.5 * (slips + holds);
                let (along, across) = pull(middle);
                if along.abs() <= friction * length(across) { holds = middle } else { slips = middle }
            }
        }
        if holds <= self.ends[0] || holds >= self.ends[1] {
            return false;
        }
        self.at = add(self.at, scale(self.edge, holds - here));
        true
    }
}

/// A stretch of line between contacts, with what it carries between steps.
#[derive(Clone, Copy, Debug)]
struct Piece {
    record: [f64; SEGMENT],
    strain: f64,
    solved: bool,
}
impl Piece {
    fn rest(&mut self) -> &mut f64 {
        &mut self.record[seg::REST]
    }
    fn tension(&self) -> f64 {
        self.record[seg::TENSION].max(self.record[seg::TRANSFER])
    }
}

/// What lines can touch: the print bed, and what is printed on it.
pub(super) struct Ground<'a> {
    bed: Block,
    print: &'a Relief,
    friction: f64,
    /// How far above a surface the centre of a line on it lies.
    radius: f64,
}
impl Ground<'_> {
    /// How far inside the bed the ends of a line are, 0 outside.
    fn sunk(&self, ends: &[V; 2]) -> f64 {
        self.bed.depth(ends[0]).max(self.bed.depth(ends[1]))
    }
}

/// A straight stretch of line when it was last looked at, and the square of how
/// far both ends can move from there before it can touch anything.
#[derive(Clone, Copy, Debug)]
struct Leg {
    seen: [V; 2],
    reach: f64,
}
const UNSEEN: Leg = Leg { seen: [[f64::NAN; 3]; 2], reach: 0.0 };
impl Leg {
    #[inline]
    fn covers(&self, ends: &[V; 2]) -> bool {
        (0..2).all(|side| (0..3).map(|k| (ends[side][k] - self.seen[side][k]).powi(2)).sum::<f64>() < self.reach)
    }
    /// Something new has come up inside `block`.
    fn beware(&mut self, block: &Block) {
        if self.reach > 0.0 {
            let clear = block.clearance(self.seen[0], self.seen[1]).max(0.0);
            self.reach = self.reach.min(clear * clear);
        }
    }
}

/// A span that something can carry into the bed or the print.
#[derive(Clone, Debug)]
pub(super) struct Span {
    path: usize,
    segment: usize,
    /// Start of the segment's record in the host's path data.
    offset: usize,
    /// Whether it can meet the bed at all (see `Contacts::watch`).
    low: bool,
    /// The whole span, if it has no contacts.
    leg: Leg,
    contacts: Vec<Contact>,
    /// The stretches between them: one more than there are contacts, or none.
    legs: Vec<Leg>,
    /// The same, with what they carry. None if this is only to be drawn.
    pieces: Vec<Piece>,
    /// Length lent to the pieces beyond the host's (see `LOAN_TIME`).
    loan: f64,
    /// The block has changed since the contacts were found.
    stale: bool,
}
impl Span {
    fn new(path: usize, segment: usize, offset: usize, low: bool) -> Self {
        Self {
            path, segment, offset, low, leg: UNSEEN,
            contacts: Vec::new(), legs: Vec::new(), pieces: Vec::new(), loan: 0.0, stale: false,
        }
    }
    /// This span from another world, to go on in one with this bed. Contacts
    /// that are not on its edges are found anew.
    fn on(&self, bed: Option<Block>, low: bool) -> Self {
        let stale = !self.contacts.iter().all(|contact| bed.is_some_and(|bed| bed.owns(contact)));
        Self { stale, low, ..self.clone() }
    }
    /// Whether there is anything here that it can touch.
    fn watched(&self, print: &Relief) -> bool {
        self.low || !print.is_empty() || !self.contacts.is_empty()
    }
    fn point(&self, k: usize, ends: &[V; 2]) -> V {
        if k == 0 { ends[0] } else if k <= self.contacts.len() { self.contacts[k - 1].at } else { ends[1] }
    }
    fn len(&self, piece: usize, ends: &[V; 2]) -> f64 {
        length(sub(self.point(piece + 1, ends), self.point(piece, ends)))
    }
    fn total(&self, ends: &[V; 2]) -> f64 {
        (0..self.pieces.len()).map(|k| self.len(k, ends)).sum()
    }
    fn release(&mut self, k: usize, ends: &[V; 2]) {
        let sizes = [self.len(k, ends), self.len(k + 1, ends)];
        self.contacts.remove(k);
        self.legs.remove(k + 1);
        self.legs[k] = UNSEEN;
        if self.pieces.is_empty() {
            return;
        }
        let next = self.pieces.remove(k + 1);
        let piece = &mut self.pieces[k];
        piece.strain = (piece.strain * sizes[0] + next.strain * sizes[1]) / (sizes[0] + sizes[1]).max(EPS);
        piece.solved &= next.solved;
        let rest = *piece.rest() + next.record[seg::REST];
        if next.record[seg::TENSION] > piece.record[seg::TENSION] {
            piece.record = next.record;
        }
        *piece.rest() = rest;
    }
    /// Bends the line over what it cuts through between points `k` and `k + 1`.
    /// The pieces share the line's material by length.
    /// On the print, only a `round` one goes round the sides.
    fn bend(&mut self, k: usize, ends: &[V; 2], ground: &Ground, round: bool) {
        if self.contacts.len() >= MOST {
            return;
        }
        let (a, b) = (self.point(k, ends), self.point(k + 1, ends));
        let bed = self.low.then_some(ground.bed);
        let Some(contact) = bed.and_then(|bed| bed.crossing(a, b)).or_else(|| {
            let leg = &mut self.legs[k];
            if ground.print.is_empty() || leg.covers(&[a, b]) {
                return None;
            }
            let probe = ground.print.probe(a, b, [k == 0, k == self.contacts.len()], ground.radius, round);
            *leg = Leg { seen: [a, b], reach: probe.clear * probe.clear };
            probe.contact
        }) else { return };
        let sizes = [length(sub(contact.at, a)), length(sub(b, contact.at))];
        if sizes[0].min(sizes[1]) <= if contact.printed { CELL } else { SLOP } {
            return;
        }
        self.contacts.insert(k, contact);
        self.legs[k] = UNSEEN;
        self.legs.insert(k + 1, UNSEEN);
        if !self.pieces.is_empty() {
            let mut piece = self.pieces[k];
            let share = sizes[1] / (sizes[0] + sizes[1]);
            *self.pieces[k].rest() *= 1.0 - share;
            *piece.rest() *= share;
            self.pieces.insert(k + 1, piece);
        }
        self.bend(k + 1, ends, ground, round);
        self.bend(k, ends, ground, round);
    }
    /// Whether the straight line between the ends is clear of everything, or
    /// at most grazes it. Notes how far they can move before it can touch.
    fn clear(&mut self, ends: &[V; 2], ground: &Ground) -> bool {
        self.leg = UNSEEN;
        let sunk = ground.sunk(ends);
        let mut clear = match self.low {
            _ if sunk > 0.0 => sunk,
            true => ground.bed.clearance(ends[0], ends[1]),
            false => f64::INFINITY,
        };
        if clear <= -SLOP && ground.bed.crossing(ends[0], ends[1]).is_some() {
            return false;
        }
        if sunk <= 0.0 && !ground.print.is_empty() {
            let probe = ground.print.probe(ends[0], ends[1], [true; 2], ground.radius, true);
            if probe.contact.is_some() {
                return false;
            }
            clear = clear.min(probe.clear);
        }
        if clear > 0.0 {
            self.leg = Leg { seen: *ends, reach: clear * clear };
        }
        true
    }
    /// Moves, drops and adds contacts to suit where the ends are now.
    fn trace(&mut self, ends: &[V; 2], ground: &Ground) {
        self.legs.resize(self.contacts.len() + 1, UNSEEN);
        // An end inside the bed leaves nothing to bend round.
        let sunk = ground.sunk(ends) > 0.0;
        if sunk || std::mem::take(&mut self.stale) {
            while !self.contacts.is_empty() {
                self.release(0, ends);
            }
        }
        if sunk {
            return;
        }
        let mut k = 0;
        while k < self.contacts.len() {
            let (before, after) = (self.point(k, ends), self.point(k + 2, ends));
            let contact = &mut self.contacts[k];
            // One that has slid up to its neighbour on the print does nothing
            // more, and leaves the solver no length to work with.
            let holds = if contact.printed {
                contact.cling(before, after, ground) && [before, after].iter().all(|&p| length(sub(p, contact.at)) > 0.25 * CELL)
            } else {
                contact.hold(before, after, ground.friction)
            };
            if holds { k += 1 } else { self.release(k, ends) }
        }
        let full = self.contacts.len() == MOST;
        for k in (0..=self.contacts.len()).rev() {
            self.bend(k, ends, ground, true);
        }
        if self.contacts.len() == MOST && !full {
            // Lost in a maze of walls. There is always a way over them.
            while !self.contacts.is_empty() {
                self.release(0, ends);
            }
            self.bend(0, ends, ground, false);
        }
    }
    /// Brings the contacts up to date with where the span's ends are now.
    fn follow(&mut self, cable: &mut Cable, ground: &Ground, dt: f64) {
        let i = self.segment;
        let ends = [cable.point(i, 0), cable.point(i, 1)];
        let held = !self.contacts.is_empty();
        if !held {
            if self.clear(&ends, ground) {
                return;
            }
            let record = cable.data[self.offset..self.offset + SEGMENT].try_into().unwrap();
            let solved = cable.reaction_valid.get(i) == Some(&true);
            self.pieces.push(Piece { record, strain: cable.strain.get(i).copied().unwrap_or_else(|| cable.stretch(i)), solved });
            self.loan = 0.0;
        } else {
            // The host may have moved material since the last step.
            let known: f64 = self.pieces.iter().map(|piece| piece.record[seg::REST]).sum();
            let edited = cable.rest(i) + self.loan - known;
            *self.pieces[0].rest() += edited;
        }
        let before = self.total(&ends);
        self.trace(&ends, ground);
        if self.contacts.is_empty() {
            // The host's record holds the whole length again.
            if held {
                cable.fit();
                cable.strain[i] = self.pieces[0].strain;
                cable.reaction_valid[i] = self.pieces[0].solved;
            }
            self.pieces.clear();
            self.loan = 0.0;
            return;
        }
        // Edges found on the way make the line longer than its ends did.
        let total = self.total(&ends);
        let rest: f64 = self.pieces.iter().map(|piece| piece.record[seg::REST]).sum();
        let lent = (total * (rest / before).min(1.0) - rest).max(0.0);
        let detour = (total - length(sub(ends[1], ends[0]))).max(0.0);
        let loan = ((self.loan + lent) * (-dt / LOAN_TIME).exp()).min(detour);
        for k in 0..self.pieces.len() {
            *self.pieces[k].rest() += (loan - self.loan) * self.len(k, &ends) / total;
        }
        self.loan = loan;
    }
}

/// What a step looks at for each clear span that can touch something: `Span::leg`
/// once more, side by side, with where the span's ends are.
#[derive(Clone)]
struct Guard {
    span: usize,
    leg: Leg,
    path: usize,
    ends: usize,
}
impl Guard {
    fn new((k, span): (usize, &Span)) -> Self {
        Self { span: k, leg: span.leg, path: span.path, ends: span.offset + seg::POINT_A }
    }
    #[inline]
    fn holds(&self, cables: &[Cable]) -> bool {
        let ends = &cables[self.path].data[self.ends..self.ends + 6];
        self.leg.covers(&[[ends[0], ends[1], ends[2]], [ends[3], ends[4], ends[5]]])
    }
}

/// The blocks lines can touch, and the spans that can reach them.
#[derive(Clone, Default)]
pub(super) struct Contacts {
    bed: Option<Block>,
    friction: f64,
    spans: Vec<Span>,
    /// For the spans that can touch something. None when any may have changed since.
    guards: Option<Vec<Guard>>,
    /// Contacts from another world's state, until its bed is set too.
    imported: Vec<Span>,
    /// The spans' entities or records have changed since they were listed.
    outdated: bool,
    /// The host's side of the paths split in this step.
    host: Vec<Host>,
    spare: Vec<Vec<f64>>,
    /// What this step has changed, in case it fails: a span by its place, with
    /// the host's strain, and whether a solve gave it, if known.
    before: Vec<(usize, Span, Option<f64>, Option<bool>)>,
}
#[derive(Clone)]
struct Host {
    path: usize,
    data: Vec<f64>,
    state: State,
    /// The state of a path that has never been solved, as it was.
    fresh: Option<State>,
}
/// What the engine keeps per link (slip, wheels) and segment (strain, and
/// whether a solve gave it).
type State = (Vec<f64>, Vec<Option<Wheel>>, Vec<f64>, Vec<bool>);
fn swap_state(c: &mut Cable, state: State) -> State {
    let old = (std::mem::take(&mut c.slip), std::mem::take(&mut c.wheels), std::mem::take(&mut c.strain), std::mem::take(&mut c.reaction_valid));
    (c.slip, c.wheels, c.strain, c.reaction_valid) = state;
    old
}
impl Contacts {
    pub fn configure(&mut self, bed: Option<Block>, friction: f64, entities: &[Entity], cables: &[Cable], shared: &[Vec<(usize, usize)>]) {
        let was = std::mem::replace(&mut self.bed, bed);
        self.friction = friction;
        self.guards = None;
        if bed.is_none() {
            self.spans.clear();
        } else if was.is_none() {
            self.watch(entities, cables, shared);
        } else if was != bed {
            for span in &mut self.spans {
                span.leg = UNSEEN;
                span.stale = true;
            }
        }
    }
    /// Lists the free spans that move. Spans between fixed guides are routed
    /// clear of the bed, and those within one body are part of the machine.
    ///
    /// This is also where it is settled which of them can meet the bed, whose
    /// surface is at height 0. A straight line between ends above it cannot. A
    /// fixed end stays where it is, and a probe (`BED_RADIUS`) keeps a moving one
    /// up, if it reaches out to the line. Hosts give fixed parts a velocity too,
    /// but no mass.
    fn watch(&mut self, entities: &[Entity], cables: &[Cable], shared: &[Vec<(usize, usize)>]) {
        let moves = |id: usize| {
            let parent = entities[id][ent::PARENT];
            let body = &entities[if parent >= 0.0 { parent as usize } else { id }];
            has(body, VEL) && (body[ent::MASS] > 0.0 || has(body, GRAVITY) || v(body, ent::VELOCITY) != [0.0; 3])
        };
        let dips = |c: &Cable, i: usize, side: usize| {
            let (e, kind) = (&entities[c.entity(i, side)], c.kind(i + side));
            // How far from the middle of a wheel the line is, however that is
            // turned. On a spool, that depends on how much is wound there.
            let out = match kind {
                link_kind::PINHOLE | link_kind::ATTACHMENT => 0.0,
                _ if hybrid(kind) => f64::INFINITY,
                _ => e[ent::RADIUS] + c.data[path::HALF_WIDTH],
            };
            if moves(c.entity(i, side)) {
                e[ent::PARENT] < 0.0 || e[ent::BED_RADIUS] <= out
            } else if out > 0.0 {
                e[ent::POSITION + 2] < out
            } else {
                c.point(i, side)[2] < 0.0
            }
        };
        self.outdated = false;
        self.spans.clear();
        self.guards = None;
        let bed = self.bed;
        let imported = std::mem::take(&mut self.imported);
        for (p, c) in cables.iter().enumerate() {
            if c.data[path::TOUCHES] < 0.0 || shared.iter().flatten().any(|owner| owner.0 == p) {
                continue;
            }
            for i in 0..c.count() {
                let (a, b) = (c.entity(i, 0), c.entity(i, 1));
                if (moves(a) || moves(b)) && !internal(entities, a, b) {
                    let low = dips(c, i, 0) || dips(c, i, 1);
                    let known = imported.iter().find(|span| (span.path, span.segment) == (p, i));
                    self.spans.push(known.map_or_else(|| Span::new(p, i, c.jo(i), low), |span| span.on(bed, low)));
                }
            }
        }
    }
    /// Drops all contacts, and lists the spans anew before the next look for
    /// them: the host is about to split and merge spans itself.
    pub fn forget(&mut self) {
        self.imported.clear();
        self.spans.clear();
        self.guards = None;
        self.before.clear();
        self.outdated = true;
    }
    /// Finds this step's contacts. True when there are any.
    #[inline]
    pub fn find(&mut self, entities: &[Entity], cables: &mut [Cable], shared: &[Vec<(usize, usize)>], print: &Relief, dt: f64) -> bool {
        self.before.clear();
        let Some(bed) = self.bed else {
            self.imported.clear();
            return false;
        };
        if self.outdated {
            self.watch(entities, cables, shared);
        }
        let ground = Ground { bed, print, friction: self.friction, radius: bed.top };
        let guards = self.guards.get_or_insert_with(|| {
            self.spans.iter().enumerate().filter(|(_, span)| span.watched(print)).map(Guard::new).collect()
        });
        let mut any = false;
        for guard in guards {
            if guard.holds(cables) {
                continue;
            }
            let k = guard.span;
            let span = &mut self.spans[k];
            let cable = &mut cables[span.path];
            let held = !span.contacts.is_empty();
            let state = (cable.strain.get(span.segment).copied(), cable.reaction_valid.get(span.segment).copied());
            if held {
                self.before.push((k, span.clone(), state.0, state.1));
            }
            span.follow(cable, &ground, dt);
            guard.leg = span.leg;
            if !span.contacts.is_empty() {
                any = true;
                if !held {
                    self.before.push((k, Span::new(span.path, span.segment, span.offset, span.low), state.0, state.1));
                }
            }
        }
        any
    }
    /// Finds where lines bend over the bed and the print now, only to show it.
    /// The lines need not know.
    pub fn look(&mut self, entities: &[Entity], cables: &[Cable], shared: &[Vec<(usize, usize)>], print: &Relief) {
        let Some(bed) = self.bed else { return };
        if self.outdated {
            self.watch(entities, cables, shared);
        }
        let ground = Ground { bed, print, friction: self.friction, radius: bed.top };
        for span in self.spans.iter_mut().filter(|span| span.watched(print)) {
            let cable = &cables[span.path];
            let ends = [cable.point(span.segment, 0), cable.point(span.segment, 1)];
            if !span.leg.covers(&ends) && !(span.contacts.is_empty() && span.clear(&ends, &ground)) {
                span.trace(&ends, &ground);
            }
        }
    }
    /// How many spans can meet the bed.
    pub fn low(&self) -> usize {
        self.spans.iter().filter(|span| span.low).count()
    }
    /// Whether a line that can touch things may be inside `block`.
    pub fn inside(&self, cables: &[Cable], block: &Block) -> bool {
        let Some(bed) = self.bed else { return false };
        self.outdated || self.spans.iter().any(|span| {
            let (a, b) = (cables[span.path].point(span.segment, 0), cables[span.path].point(span.segment, 1));
            let beside = |k: usize| a[k].min(b[k]) > block.high[k] || a[k].max(b[k]) < block.low[k];
            !(beside(0) || beside(1) || a[2].min(b[2]) > block.top)
                && block.clearance(a, b) <= 0.0
                // Lines that end inside the bed touch nothing.
                && bed.depth(a).max(bed.depth(b)) <= 0.0
        })
    }
    /// These contacts as a start for `look`, to show where the lines bend now
    /// and round what the solver has not been told of yet. None without a bed.
    pub fn seen(&self) -> Option<Self> {
        let spans = |list: &[Span]| {
            let mut spans = list.to_vec();
            for span in &mut spans {
                span.leg = UNSEEN;
                span.legs.fill(UNSEEN);
                span.pieces.clear();
            }
            spans
        };
        self.bed.map(|_| Self {
            bed: self.bed, friction: self.friction, outdated: self.outdated,
            spans: spans(&self.spans), imported: spans(&self.imported), ..Self::default()
        })
    }
    /// The print has grown inside `block`.
    pub fn beware(&mut self, block: &Block) {
        let Some(bed) = self.bed else { return };
        let block = Block { top: block.top + bed.top, ..*block };
        self.guards = None;
        for span in &mut self.spans {
            span.leg.beware(&block);
            span.legs.iter_mut().for_each(|leg| leg.beware(&block));
        }
    }
    /// Takes back all that a failed step has done.
    pub fn undo(&mut self, cables: &mut [Cable]) {
        for host in self.host.drain(..) {
            let c = &mut cables[host.path];
            self.spare.push(std::mem::replace(&mut c.data, host.data));
            swap_state(c, host.fresh.unwrap_or(host.state));
        }
        self.guards = None;
        for (k, span, strain, solved) in self.before.drain(..) {
            let c = &mut cables[span.path];
            if let (Some(strain), Some(solved)) = (strain, solved) {
                (c.strain[span.segment], c.reaction_valid[span.segment]) = (strain, solved);
            }
            self.spans[k] = span;
        }
    }
    /// Splits the touching spans for a step. `surface` is the entity that
    /// stands for everything they touch.
    pub fn split(&mut self, cables: &mut [Cable], surface: usize) {
        let mut next = 0;
        while next < self.spans.len() {
            let p = self.spans[next].path;
            let last = next + self.spans[next..].iter().take_while(|span| span.path == p).count();
            let spans = &self.spans[next..last];
            next = last;
            let extra: usize = spans.iter().map(|span| span.contacts.len()).sum();
            if extra == 0 {
                continue;
            }
            let c = &mut cables[p];
            let n = c.count();
            let fresh = (!c.fitted()).then(|| (c.slip.clone(), c.wheels.clone(), c.strain.clone(), c.reaction_valid.clone()));
            c.fit();
            let mut data = self.spare.pop().unwrap_or_default();
            data.clear();
            data.extend_from_slice(&c.data[..HEADER]);
            data[path::COUNT] = (n + extra) as f64;
            let bends = |i: usize| spans.iter().find(|span| span.segment == i && !span.contacts.is_empty());
            let (mut slip, mut wheels) = (Vec::with_capacity(n + extra + 1), Vec::with_capacity(n + extra + 1));
            let (mut strain, mut solved) = (Vec::with_capacity(n + extra), Vec::with_capacity(n + extra));
            for li in 0..=n {
                let o = c.lo(li);
                data.extend_from_slice(&c.data[o..o + LINK]);
                slip.push(c.slip[li]);
                wheels.push(c.wheels[li]);
                for contact in (li < n).then(|| bends(li)).flatten().map_or(&[][..], |span| &span.contacts) {
                    let mut link = [0.0; LINK];
                    link[link::KIND] = f64::from(link_kind::CONTACT);
                    link[link::KNOT_ANGLE] = f64::NAN;
                    data.extend_from_slice(&link);
                    slip.push(contact.slip);
                    wheels.push(None);
                }
            }
            for i in 0..n {
                let o = c.jo(i);
                let host = &c.data[o..o + SEGMENT];
                let Some(span) = bends(i) else {
                    data.extend_from_slice(host);
                    strain.push(c.strain[i]);
                    solved.push(c.reaction_valid[i]);
                    continue;
                };
                for (k, piece) in span.pieces.iter().enumerate() {
                    let mut record = piece.record;
                    record[seg::ID] = host[seg::ID];
                    record[seg::ENTITY_A] = if k == 0 { host[seg::ENTITY_A] } else { surface as f64 };
                    record[seg::ENTITY_B] = if k == span.contacts.len() { host[seg::ENTITY_B] } else { surface as f64 };
                    put_v(&mut record, seg::POINT_A, if k == 0 { v(host, seg::POINT_A) } else { span.contacts[k - 1].at });
                    put_v(&mut record, seg::POINT_B, span.contacts.get(k).map_or(v(host, seg::POINT_B), |contact| contact.at));
                    data.extend_from_slice(&record);
                    strain.push(piece.strain);
                    solved.push(piece.solved);
                }
            }
            self.host.push(Host {
                path: p,
                data: std::mem::replace(&mut c.data, data),
                state: swap_state(c, (slip, wheels, strain, solved)),
                fresh,
            });
        }
    }
    /// Joins the split spans again, into the records the host has views of.
    pub fn join(&mut self, cables: &mut [Cable]) {
        for Host { path: p, data: mut host, state: (mut slip, mut wheels, mut strain, mut solved), .. } in self.host.drain(..) {
            let c = &mut cables[p];
            let n = host[path::COUNT] as usize;
            let bent = c.count();
            slip.clear();
            wheels.clear();
            strain.clear();
            solved.clear();
            host[..HEADER].copy_from_slice(&c.data[..HEADER]);
            host[path::COUNT] = n as f64;
            let first = self.spans.iter().position(|span| span.path == p).unwrap();
            let mut at = 0;
            for li in 0..=n {
                let o = c.lo(at);
                host[HEADER + li * LINK..HEADER + (li + 1) * LINK].copy_from_slice(&c.data[o..o + LINK]);
                slip.push(c.slip[at]);
                wheels.push(c.wheels[at]);
                if li == n {
                    break;
                }
                let o = HEADER + (n + 1) * LINK + li * SEGMENT;
                let span = self.spans[first..]
                    .iter_mut()
                    .take_while(|span| span.path == p)
                    .find(|span| span.segment == li && !span.contacts.is_empty());
                let Some(span) = span else {
                    let jo = c.jo(at);
                    host[o..o + SEGMENT].copy_from_slice(&c.data[jo..jo + SEGMENT]);
                    strain.push(c.strain[at]);
                    solved.push(c.reaction_valid[at]);
                    at += 1;
                    continue;
                };
                let entities = [host[o + seg::ENTITY_A], host[o + seg::ENTITY_B]];
                let count = span.pieces.len();
                for (k, piece) in span.pieces.iter_mut().enumerate() {
                    let jo = c.jo(at + k);
                    piece.record.copy_from_slice(&c.data[jo..jo + SEGMENT]);
                    piece.strain = c.strain[at + k];
                    piece.solved = c.reaction_valid[at + k];
                    if k > 0 {
                        span.contacts[k - 1].slip = c.slip[at + k];
                    }
                }
                // The host sees one span, at its tightest piece's tension.
                let pieces = &span.pieces;
                let tightest = pieces.iter().max_by(|a, b| a.record[seg::TENSION].total_cmp(&b.record[seg::TENSION])).unwrap();
                let mut record = tightest.record;
                record[seg::REST] = pieces.iter().map(|piece| piece.record[seg::REST]).sum::<f64>() - span.loan;
                [record[seg::ENTITY_A], record[seg::ENTITY_B]] = entities;
                record[seg::TRANSFER] = pieces.iter().fold(0.0, |most: f64, piece| most.max(piece.record[seg::TRANSFER]));
                put_v(&mut record, seg::POINT_A, v(&pieces[0].record, seg::POINT_A));
                put_v(&mut record, seg::POINT_B, v(&pieces[count - 1].record, seg::POINT_B));
                host[o..o + SEGMENT].copy_from_slice(&record);
                strain.push(tightest.strain);
                solved.push(pieces.iter().all(|piece| piece.solved));
                at += count;
            }
            debug_assert_eq!(at, bent);
            (c.slip, c.wheels, c.strain, c.reaction_valid) = (slip, wheels, strain, solved);
            self.spare.push(std::mem::replace(&mut c.data, host));
        }
    }
    /// The entity that stands for everything lines touch: fixed, at the
    /// origin, with no other part in the physics.
    pub fn surface(&self) -> Entity {
        let mut e = [0.0; ent::LEN];
        e[ent::PARENT] = -1.0;
        e[ent::HAS_POSITION] = 1.0;
        for quat in [ent::ORIENTATION, ent::PREV_ORIENTATION, ent::LOCAL_ORIENTATION, ent::SPIN_REFERENCE] {
            e[quat + 3] = 1.0;
        }
        e[ent::RADIUS] = f64::NAN;
        e[ent::FRICTION] = self.friction;
        e
    }
    /// The contacts on path `p`, with what each piece carries between steps.
    pub fn export(&self, p: usize, out: &mut Vec<f64>) {
        for span in self.spans.iter().chain(&self.imported).filter(|span| span.path == p && !span.contacts.is_empty()) {
            out.extend([span.segment as f64, span.contacts.len() as f64, span.loan]);
            for contact in &span.contacts {
                out.extend(contact.at.iter().chain(&contact.edge).chain(&contact.out).chain(&contact.ends).map(|&x| finite(x)));
                out.extend([contact.slip, f64::from(contact.printed)]);
            }
            for piece in &span.pieces {
                out.extend([
                    piece.record[seg::REST], piece.record[seg::LAMBDA], piece.record[seg::TENSION], piece.record[seg::TRANSFER],
                    piece.strain, f64::from(piece.solved),
                ]);
            }
        }
    }
    /// Reads `export`'s values back. None if they are not from this path. The
    /// first version did not tell which contacts are on the print: none were.
    pub fn import(&self, p: usize, cable: &Cable, mut data: &[f64], first_version: bool) -> Option<Vec<Span>> {
        let contact_len = if first_version { 12 } else { 13 };
        const PIECE: usize = 6;
        let mut spans = Vec::new();
        while !data.is_empty() {
            let (&[segment, count, loan], rest) = data.split_first_chunk::<3>()?;
            if !(0.0..cable.count() as f64).contains(&segment) || segment.fract() != 0.0
                || !(1.0..=MOST as f64).contains(&count) || count.fract() != 0.0 || loan < 0.0
            {
                return None;
            }
            let (segment, count) = (segment as usize, count as usize);
            let size = count * contact_len + (count + 1) * PIECE;
            if rest.len() < size {
                return None;
            }
            let (own, after) = rest.split_at(size);
            data = after;
            let mut span = Span::new(p, segment, cable.jo(segment), true);
            span.loan = loan;
            for c in own[..count * contact_len].chunks(contact_len) {
                if ![STICK, LEFT, RIGHT, FREE].contains(&c[11]) {
                    return None;
                }
                let mut contact = Contact::new(v(c, 0), v(c, 3), v(c, 6), [c[9], c[10]]);
                contact.slip = c[11];
                contact.printed = c.get(12).is_some_and(|&printed| printed != 0.0);
                span.contacts.push(contact);
            }
            for value in own[count * contact_len..].chunks(PIECE) {
                let mut record: [f64; SEGMENT] = cable.data[span.offset..span.offset + SEGMENT].try_into().unwrap();
                (record[seg::REST], record[seg::LAMBDA], record[seg::TENSION], record[seg::TRANSFER]) =
                    (value[0], value[1], value[2], value[3]);
                span.pieces.push(Piece { record, strain: value[4], solved: value[5] != 0.0 });
            }
            spans.push(span);
        }
        Some(spans)
    }
    /// Takes over the contacts that path `p` had.
    pub fn restore(&mut self, p: usize, spans: Vec<Span>) {
        if self.bed.is_none() {
            self.imported.retain(|span| span.path != p);
            self.imported.extend(spans);
            return;
        }
        self.guards = None;
        for span in self.spans.iter_mut().filter(|span| span.path == p) {
            *span = spans.iter().find(|s| s.segment == span.segment)
                .map_or_else(|| Span::new(p, span.segment, span.offset, span.low), |known| known.on(self.bed, span.low));
        }
    }
    pub fn observe(&self, out: &mut Vec<f64>) {
        for span in &self.spans {
            for (k, contact) in span.contacts.iter().enumerate() {
                let [x, y, z] = contact.at;
                let tension = |k: usize| span.pieces.get(k).map_or(f64::NAN, Piece::tension);
                out.extend([span.path as f64, span.segment as f64, x, y, z, tension(k), tension(k + 1)]);
            }
        }
    }
}
/// An upright edge has no lower end. Exported state has only finite values.
fn finite(x: f64) -> f64 {
    x.clamp(-f64::MAX, f64::MAX)
}
