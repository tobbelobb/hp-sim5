//! Packed replay files written by scripts/record_engine_replay.mjs.
use hp_sim5_cable_solver::{engine::PhysicsWorld, layout::entity as ent, Entity};

struct Rd<'a>(&'a [u8], usize);
impl Rd<'_> {
    fn u32(&mut self) -> u32 {
        let v = u32::from_le_bytes(self.0[self.1..self.1 + 4].try_into().unwrap());
        self.1 += 4;
        v
    }
    fn f64(&mut self) -> f64 {
        let v = f64::from_le_bytes(self.0[self.1..self.1 + 8].try_into().unwrap());
        self.1 += 8;
        v
    }
    fn f64s(&mut self, n: usize) -> Vec<f64> {
        (0..n).map(|_| self.f64()).collect()
    }
}
pub struct Recording {
    // Floats per entity: 160 in version 1 files, written before the motor
    // windings slots.
    width: usize,
    regions: Vec<Vec<f64>>,
    params: Vec<[f64; 4]>,
    spool: Vec<Vec<f64>>,
    pub steps: Vec<(f64, Vec<(u32, u32, f64)>)>,
}
pub fn load(bytes: &[u8]) -> Recording {
    let mut r = Rd(bytes, 0);
    let width = match r.u32() {
        0x31525048 => 160,
        0x32525048 => r.u32() as usize,
        _ => panic!("bad magic"),
    };
    assert!(width <= ent::LEN, "entity width {width}");
    let n = r.u32() as usize;
    let lens: Vec<usize> = (0..n).map(|_| r.u32() as usize).collect();
    let np = r.u32() as usize;
    let params = (0..np)
        .map(|_| [r.f64(), r.f64(), r.f64(), r.f64()])
        .collect();
    let regions = lens.iter().map(|&l| r.f64s(l)).collect();
    let spool = (0..np)
        .map(|_| {
            let l = r.u32() as usize;
            r.f64s(l)
        })
        .collect();
    let ns = r.u32() as usize;
    let steps = (0..ns)
        .map(|_| {
            let dt = r.f64();
            let nd = r.u32() as usize;
            let d = (0..nd)
                .map(|_| (r.u32(), r.u32(), r.f64()))
                .collect::<Vec<_>>();
            // diffs are 16 bytes each: region u32, index u32, value f64
            (dt, d)
        })
        .collect();
    Recording {
        width,
        regions,
        params,
        spool,
        steps,
    }
}
pub fn build(rec: &Recording) -> PhysicsWorld {
    // Slots a file predates are NaN: absent optional attributes.
    let entities: Vec<Entity> = rec.regions[0]
        .chunks_exact(rec.width)
        .map(|old| {
            let mut e = [f64::NAN; ent::LEN];
            e[..rec.width].copy_from_slice(old);
            e
        })
        .collect();
    let paths: Vec<Vec<f64>> = rec.regions[2..].to_vec();
    let mut w = PhysicsWorld::new(entities, paths);
    // Options a file predates are NaN too.
    let n = rec.regions[1].len().min(w.options.len());
    w.options.fill(f64::NAN);
    w.options[..n].copy_from_slice(&rec.regions[1][..n]);
    for (p, s) in rec.spool.iter().enumerate() {
        if !s.is_empty() {
            assert!(w.import_spool_state(p, s, true), "spool import");
        }
    }
    for (p, q) in rec.params.iter().enumerate() {
        w.set_cable_spool_params_raw(p, q[0], q[1], q[2]);
        w.set_cable_series_compliance(p, q[3]);
    }
    w
}
pub fn apply(w: &mut PhysicsWorld, rec: &Recording, diffs: &[(u32, u32, f64)]) {
    for &(region, i, v) in diffs {
        let i = i as usize;
        match region {
            0 => w.entities[i / rec.width][i % rec.width] = v,
            1 => w.options[i] = v,
            _ => unreachable!(),
        }
    }
}
impl Recording {
    #[allow(dead_code)]
    pub fn reverse_paths(&mut self) {
        self.regions[2..].reverse();
        self.params.reverse();
        self.spool.reverse();
    }
}
