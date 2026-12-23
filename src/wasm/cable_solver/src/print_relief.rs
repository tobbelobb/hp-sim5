//! What has been printed, as lines meet it: the highest material on each cell
//! of a grid, solid from there down to the bed. The host draws each bead on the
//! grid a line's radius wider than it is, so here a line is just its centre.
//!
//! Most lines are far from any print. Tiles of the grid know their highest
//! cell, so that only those a line can reach are looked at cell by cell.
use super::line_contact::{Block, Contact};
use super::*;

/// Size of a cell (m).
pub const CELL: f64 = 0.001;
/// Cells along one side of a tile.
const SIDE: i32 = 32;
const TILE: f64 = SIDE as f64 * CELL;
/// Cells farther out than this are left out: about 16 m.
const FAR: f64 = 16384.0;
/// A line may be this deep in the print before it is bent (m). It stands off
/// by its own radius, so that cannot be seen, and coarse cells make no extra
/// bends on round and sloping prints.
pub(super) const GIVE: f64 = 3e-4;
/// The same for walls, which the cells only follow roughly (m).
const SIDE_GIVE: f64 = 6e-4;
/// How far from a wall a line is laid (m).
const OFF: f64 = 1e-4;

#[derive(Clone)]
struct Tile {
    top: f64,
    cells: Box<[f32; (SIDE * SIDE) as usize]>,
}
#[derive(Clone, Default)]
pub(super) struct Relief {
    /// The tiles that `index` covers: the first one and how many there are.
    low: [i32; 2],
    size: [i32; 2],
    /// Place in `tiles` plus one, or 0 for a tile without material.
    index: Vec<u32>,
    tiles: Vec<Tile>,
    top: f64,
}
/// What `probe` finds out about a straight stretch of line.
pub(super) struct Probe {
    /// The line can move this far before it can be in the print.
    pub clear: f64,
    /// Where it must bend first to stay out.
    pub contact: Option<Contact>,
}
/// A stretch of line inside the print: `from` and `to` as shares of the line.
#[derive(Clone, Copy)]
struct Cut {
    cell: [i32; 2],
    from: f64,
    to: f64,
    top: f64,
}

/// Calls `f` for each square of a grid that the line from `a` along `d` crosses
/// between `from` and `to` (shares of `d`), with the shares where it enters and
/// leaves, until `f` returns false.
fn walk(a: [f64; 2], d: [f64; 2], size: f64, from: f64, to: f64, mut f: impl FnMut([i32; 2], f64, f64) -> bool) {
    let mut cell = [0; 2];
    let mut next = [f64::INFINITY; 2];
    for k in 0..2 {
        let at = (a[k] + d[k] * from) / size;
        // On a boundary, take the square that lies ahead.
        let ahead = if d[k] < 0.0 { (at - 1e-9).ceil() - 1.0 } else { (at + 1e-9).floor() };
        cell[k] = ahead as i32;
        if d[k].abs() > EPS {
            next[k] = ((ahead + f64::from(d[k] > 0.0)) * size - a[k]) / d[k];
        }
    }
    let mut at = from;
    loop {
        let k = usize::from(next[1] < next[0]);
        let leave = next[k].min(to).max(at);
        if !f(cell, at, leave) || next[k] >= to {
            return;
        }
        at = leave;
        cell[k] += if d[k] > 0.0 { 1 } else { -1 };
        next[k] = (f64::from(cell[k] + i32::from(d[k] > 0.0)) * size - a[k]) / d[k];
    }
}

impl Relief {
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }
    fn tile(&self, t: [i32; 2]) -> Option<&Tile> {
        let [x, y] = [t[0] - self.low[0], t[1] - self.low[1]];
        if x < 0 || y < 0 || x >= self.size[0] || y >= self.size[1] {
            return None;
        }
        let i = self.index[(y * self.size[0] + x) as usize];
        (i > 0).then(|| &self.tiles[i as usize - 1])
    }
    /// Height of the print on a cell, 0 without any.
    fn height(&self, cell: [i32; 2]) -> f64 {
        self.tile(cell.map(|c| c.div_euclid(SIDE)))
            .map_or(0.0, |tile| f64::from(tile.cells[(cell[1].rem_euclid(SIDE) * SIDE + cell[0].rem_euclid(SIDE)) as usize]))
    }
    /// The highest of the cells that meet at, or hold, a point.
    fn at(&self, x: f64, y: f64) -> f64 {
        let near = |p: f64| [((p - 1e-6) / CELL).floor() as i32, ((p + 1e-6) / CELL).floor() as i32];
        let (x, y) = (near(x), near(y));
        x.iter().flat_map(|&x| y.iter().map(move |&y| [x, y])).map(|cell| self.height(cell)).fold(0.0, f64::max)
    }
    /// Raises cells, given as (column, row, height) each. Returns the block
    /// that holds them all.
    pub fn raise(&mut self, cells: &[f64]) -> Option<Block> {
        let mut around: Option<Block> = None;
        for c in cells.chunks_exact(3) {
            let (cell, top) = ([c[0] as i32, c[1] as i32], c[2]);
            if !(c[0].abs() < FAR && c[1].abs() < FAR && top < f64::from(f32::MAX) && top > self.height(cell)) {
                continue;
            }
            let t = cell.map(|c| c.div_euclid(SIDE));
            self.cover(t);
            let i = ((t[1] - self.low[1]) * self.size[0] + t[0] - self.low[0]) as usize;
            if self.index[i] == 0 {
                self.tiles.push(Tile { top: 0.0, cells: Box::new([0.0; (SIDE * SIDE) as usize]) });
                self.index[i] = self.tiles.len() as u32;
            }
            let tile = &mut self.tiles[self.index[i] as usize - 1];
            tile.cells[(cell[1].rem_euclid(SIDE) * SIDE + cell[0].rem_euclid(SIDE)) as usize] = top as f32;
            tile.top = tile.top.max(top);
            self.top = self.top.max(top);
            let low = cell.map(|c| f64::from(c) * CELL);
            let block = around.get_or_insert(Block { low, high: low, top });
            for k in 0..2 {
                block.low[k] = block.low[k].min(low[k]);
                block.high[k] = block.high[k].max(low[k] + CELL);
            }
            block.top = block.top.max(top);
        }
        around
    }
    /// Makes room for a tile in the index.
    fn cover(&mut self, t: [i32; 2]) {
        let (mut low, mut high) = (t, t.map(|t| t + 1));
        if !self.index.is_empty() {
            for k in 0..2 {
                low[k] = low[k].min(self.low[k]);
                high[k] = high[k].max(self.low[k] + self.size[k]);
            }
        }
        let size = [high[0] - low[0], high[1] - low[1]];
        if (low, size) == (self.low, self.size) && !self.index.is_empty() {
            return;
        }
        let mut index = vec![0; (size[0] * size[1]) as usize];
        for (i, &tile) in self.index.iter().enumerate() {
            let i = i as i32;
            let [x, y] = [i % self.size[0] + self.low[0] - low[0], i / self.size[0] + self.low[1] - low[1]];
            index[(y * size[0] + x) as usize] = tile;
        }
        (self.low, self.size, self.index) = (low, size, index);
    }
    /// Looks at the straight line from `a` to `b`, whose centre lies `radius`
    /// above what it rests on. An end that is `free` and inside the print, as
    /// after an edit, has no way out and is let be. `round` tells whether the
    /// line may also go round the sides, and not just over the top.
    pub fn probe(&self, a: V, b: V, free: [bool; 2], radius: f64, round: bool) -> Probe {
        let above = radius - GIVE;
        let block = |low: [i32; 2], size: [i32; 2], top: f64| Block {
            low: low.map(|t| f64::from(t) * TILE),
            high: [0, 1].map(|k| f64::from(low[k] + size[k]) * TILE),
            top: top + above,
        };
        if self.is_empty() {
            return Probe { clear: f64::INFINITY, contact: None };
        }
        let gap = block(self.low, self.size, self.top).clearance(a, b);
        if gap >= TILE {
            return Probe { clear: gap, contact: None };
        }
        // Look at the tiles that the line crosses and at those next to them.
        // All others are farther off than this.
        let mut clear = 0.7 * TILE;
        let d = sub(b, a);
        let (flat, along) = ([a[0], a[1]], [d[0], d[1]]);
        let k = usize::from(d[1].abs() > d[0].abs());
        let o = 1 - k;
        let tile = |x: f64| (x / TILE).floor().clamp(-1e6, 1e6) as i32;
        let (first, last) = (tile(a[k].min(b[k])) - 1, tile(a[k].max(b[k])) + 1);
        // The part of the line that can be in the print
        let (mut from, mut to) = (f64::INFINITY, f64::NEG_INFINITY);
        for t in first.max(self.low[k])..=last.min(self.low[k] + self.size[k] - 1) {
            let share = |x: f64| if d[k].abs() > EPS { ((x - a[k]) / d[k]).clamp(0.0, 1.0) } else { 0.0 };
            let ends = if d[k].abs() > EPS { [share(f64::from(t) * TILE), share(f64::from(t + 1) * TILE)] } else { [0.0, 1.0] };
            let across = ends.map(|s| a[o] + s * d[o]);
            let (first, last) = (tile(across[0].min(across[1])) - 1, tile(across[0].max(across[1])) + 1);
            for u in first.max(self.low[o])..=last.min(self.low[o] + self.size[o] - 1) {
                let at = if k == 0 { [t, u] } else { [u, t] };
                let Some(tile) = self.tile(at) else { continue };
                let gap = block(at, [1, 1], tile.top).clearance(a, b);
                clear = clear.min(gap);
                if gap <= 0.0 {
                    from = from.min(ends[0].min(ends[1]));
                    to = to.max(ends[0].max(ends[1]));
                }
            }
        }
        if from >= to {
            return Probe { clear: clear.max(GIVE), contact: None };
        }
        // Then at the cells, in one run after the other.
        let height = |s: f64| a[2] + s * d[2];
        let (mut run, mut worst): (Vec<Cut>, Option<(f64, Contact)>) = (Vec::new(), None);
        let mut finish = |run: &mut Vec<Cut>| {
            let stuck = free[0] && run.first().is_some_and(|cut| cut.from <= 1e-9) || free[1] && run.last().is_some_and(|cut| cut.to >= 1.0 - 1e-9);
            let way = if stuck { None } else { self.way_out(run, a, d, radius, round) };
            if let Some((depth, contact)) = way {
                if worst.as_ref().is_none_or(|worst| depth > worst.0) {
                    worst = Some((depth, contact));
                }
            }
            run.clear();
        };
        walk(flat, along, TILE, from, to, |t, from, to| {
            let lowest = height(from).min(height(to));
            let Some(tile) = self.tile(t).filter(|tile| tile.top + above > lowest) else {
                finish(&mut run);
                return true;
            };
            walk(flat, along, CELL, from, to, |cell, from, to| {
                let [x, y] = cell.map(|c| c.rem_euclid(SIDE));
                // Rounding can put a sliver on the far side of the tile's edge.
                let top = if cell.map(|c| c.div_euclid(SIDE)) == t { f64::from(tile.cells[(y * SIDE + x) as usize]) } else { self.height(cell) };
                if top > 0.0 && top + above > height(from).min(height(to)) {
                    run.push(Cut { cell, from, to, top });
                } else {
                    finish(&mut run);
                }
                true
            });
            true
        });
        finish(&mut run);
        Probe { clear: GIVE, contact: worst.map(|(_, contact)| contact) }
    }
    /// The shortest move out of the print for a run of cells the line cuts
    /// through: over the top, or round either side. None if it is hardly in it.
    fn way_out(&self, run: &[Cut], a: V, d: V, radius: f64, round: bool) -> Option<(f64, Contact)> {
        let flat = d[0].hypot(d[1]);
        let incline = flat / length(d);
        let (mut up, mut over) = (0.0, None);
        for cut in run {
            for s in [cut.from, cut.to] {
                let depth = (cut.top + radius - a[2] - s * d[2]) * incline;
                if depth > up {
                    (up, over) = (depth, Some((s, cut.top)));
                }
            }
        }
        let (s, top) = over?;
        let mut contact = Contact::on_print([a[0] + s * d[0], a[1] + s * d[1], top + radius], Z);
        let mut least = up;
        if least <= GIVE {
            return None;
        }
        for sign in if round { &[-1.0, 1.0][..] } else { &[] } {
            let out = [sign * d[1] / flat, -sign * d[0] / flat];
            // Move the line out until it is clear. The last cell to let go is
            // the one that sticks out most on this side.
            let (mut most, mut corner) = (0.0, None);
            let mut cuts = run.to_vec();
            let mut around = [run[0].from, run[run.len() - 1].to];
            while !cuts.is_empty() && most < least {
                let start = if most > 0.0 { most + OFF } else { 0.0 };
                for cut in &cuts {
                    let s = 0.5 * (cut.from + cut.to);
                    let p = [a[0] + s * d[0], a[1] + s * d[1]];
                    // From the line's own cell on, at least
                    let mut wall = cut.cell;
                    walk(p, out, CELL, start, least + 2.0 * CELL, |cell, _, _| {
                        let solid = self.height(cell) + radius - GIVE > a[2] + s * d[2];
                        if solid {
                            wall = cell;
                        }
                        solid
                    });
                    let edge = [0, 1].map(|k| f64::from(wall[k] + i32::from(out[k] > 0.0)) * CELL);
                    let far = (edge[0] - p[0]) * out[0] + (edge[1] - p[1]) * out[1];
                    if corner.is_none() || far > most {
                        (most, corner) = (far, Some((edge, s)));
                    }
                    if most >= least {
                        break;
                    }
                }
                most = most.max(start);
                let off = most + OFF;
                self.beside([a[0] + off * out[0], a[1] + off * out[1], a[2] - radius + GIVE], d, &mut around, &mut cuts);
                // What reaches past an end of the line shuts it in on this side.
                if cuts.iter().any(|cut| cut.from <= 1e-9 || cut.to >= 1.0 - 1e-9) {
                    most = f64::INFINITY;
                }
            }
            let Some((edge, s)) = corner.filter(|_| most < least) else { continue };
            let s = s + ((edge[0] - a[0] - s * d[0]) * d[0] + (edge[1] - a[1] - s * d[1]) * d[1]) / (flat * flat);
            let at = [edge[0] + OFF * out[0], edge[1] + OFF * out[1], a[2] + s * d[2]];
            if most <= SIDE_GIVE {
                return None;
            }
            least = most;
            contact = Contact::on_print(at, [out[0], out[1], 0.0]);
        }
        Some((least, contact))
    }
    /// The cells that a line cuts through in and next to the part `around` of
    /// it, which grows with them.
    fn beside(&self, a: V, d: V, around: &mut [f64; 2], cuts: &mut Vec<Cut>) {
        let next = 2.0 * CELL / d[0].hypot(d[1]);
        let (mut low, mut high) = (around[0], around[1]);
        let from = (low - next).max(0.0);
        cuts.clear();
        for sign in [1.0, -1.0] {
            // Onwards from there, then back
            let (start, stop) = if sign > 0.0 { (from, 1.0) } else { (-from, 0.0) };
            walk([a[0], a[1]], [sign * d[0], sign * d[1]], CELL, start, stop, |cell, from, to| {
                let (from, to) = if sign > 0.0 { (from, to) } else { (-to, -from) };
                let top = self.height(cell);
                if top > 0.0 && top > a[2] + (from * d[2]).min(to * d[2]) {
                    cuts.push(Cut { cell, from, to, top });
                    (low, high) = (low.min(from), high.max(to));
                    return true;
                }
                sign > 0.0 && from < high + next
            });
        }
        *around = [low, high];
    }
    /// The height of a line that lies on the print at a point, if there is any.
    pub fn rest(&self, x: f64, y: f64, radius: f64) -> Option<f64> {
        let top = self.at(x, y);
        (top > 0.0).then_some(top + radius)
    }
}
