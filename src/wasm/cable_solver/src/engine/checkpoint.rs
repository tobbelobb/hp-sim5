//! Persistent cable snapshots, including slip, coil history and line contacts.

use super::*;
use super::sheave::Wheel;
use super::spool::{MAX_SPOOL_COILS, SpoolEnd};

/// Version tag for serialized per-cable spool state. Version 2 adds the
/// state the cable carries between steps: link slip states, segment strains,
/// hysteretic strain and worn wheels' rim travel and speed. Version 3
/// records whether a completed solve supplied the checkpoint's reactions.
const SPOOL_STATE_VERSION: f64 = 3.0;
/// The same, followed by where the line bends over things it touches.
const TOUCHING_STATE_VERSION: f64 = 5.0;
/// The same, before lines could touch the print.
const TOUCHING_BED_STATE_VERSION: f64 = 4.0;

impl PhysicsWorld {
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
}
