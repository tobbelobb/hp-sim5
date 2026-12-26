//! Bed and print contact configuration and observations for a running world.

use super::*;

impl PhysicsWorld {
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
}
