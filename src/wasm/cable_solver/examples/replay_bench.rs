//! Replays a recorded host trajectory (scripts/record_engine_replay.mjs) through the
//! native Rust engine with no Node in the loop: wall-clock benchmark plus an
//! optional observable trace for fidelity comparison between solver variants.
//!
//! cargo run --release --example replay_bench -- FILE.hpr [--repeats N] [--warmup STEPS]
//!     [--trace OUT.bin --every K] [--steps N] [--bed HALF]
//!
//! `--bed` lets the lines touch a square bed, HALF metres from its centre to
//! its sides.
use hp_sim5_cable_solver::{
    engine::{Block, PhysicsWorld, HEADER, LINK, SEGMENT},
    layout::{entity as ent, path as hdr, segment as seg},
};
use std::io::Write;
use std::time::Instant;

#[path = "support/recording.rs"]
mod recording;
use recording::{apply, build, load};

fn observe(w: &mut PhysicsWorld, out: &mut Vec<f64>) {
    for e in &w.entities {
        out.extend_from_slice(&e[ent::POSITION..ent::ORIENTATION + 4]);
        out.extend_from_slice(&e[ent::VELOCITY..ent::ANGULAR_VELOCITY + 3]);
        out.extend([e[ent::CABLE_LOAD_DAMPING], e[ent::CABLE_LOAD_TORQUE], e[ent::CABLE_LOAD_STIFFNESS], e[ent::ENCODER_ANGLE], e[ent::DRIVE_TORQUE]]);
    }
    for p in 0..w.path_count() {
        let d = w.path_data(p);
        let n = d[hdr::COUNT] as usize;
        let jo = HEADER + (n + 1) * LINK;
        for i in 0..n {
            let o = jo + i * SEGMENT;
            out.extend_from_slice(&d[o + seg::LAMBDA..o + seg::LEN]);
            out.push(d[o + seg::REST]);
        }
    }
}
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let file = &args[1];
    let opt = |k: &str| args.iter().position(|a| a == k).map(|i| args[i + 1].clone());
    let repeats: usize = opt("--repeats").map_or(3, |s| s.parse().unwrap());
    let warmup: usize = opt("--warmup").map_or(0, |s| s.parse().unwrap());
    let rec = load(&std::fs::read(file).unwrap());
    let n: usize = opt("--steps").map_or(rec.steps.len(), |s| s.parse().unwrap()).min(rec.steps.len());
    let every: usize = opt("--every").map_or(50, |s| s.parse().unwrap());
    let bed: Option<f64> = opt("--bed").map(|s| s.parse().unwrap());
    let build = |rec| {
        let mut w = build(rec);
        w.set_line_contact(bed.map(|half| Block { low: [-half; 2], high: [half; 2], top: 0.00078 }), 0.45);
        w
    };
    let mut times = Vec::new();
    for rep in 0..repeats {
        let mut w = build(&rec);
        let mut trace = Vec::new();
        let tracing = rep == 0 && opt("--trace").is_some();
        // Untimed warmup (instruction cache/branch predictor) on a throwaway world.
        if warmup > 0 {
            let mut x = build(&rec);
            for (dt, d) in rec.steps.iter().take(warmup.min(n)) {
                apply(&mut x, &rec, d);
                x.step(*dt).unwrap();
            }
        }
        let mut total = std::time::Duration::ZERO;
        let chunk = 200usize;
        let mut i = 0;
        while i < n {
            let stop = (i + chunk).min(n);
            // Host writes are applied outside the timer: only the Rust step is measured.
            // Batch timing keeps clock overhead out of ~30 µs steps.
            if tracing {
                for k in i..stop {
                    apply(&mut w, &rec, &rec.steps[k].1);
                    let t = Instant::now();
                    w.step(rec.steps[k].0).unwrap();
                    total += t.elapsed();
                    if k % every == 0 {
                        observe(&mut w, &mut trace);
                    }
                }
            } else {
                for k in i..stop {
                    apply(&mut w, &rec, &rec.steps[k].1);
                    let t = Instant::now();
                    w.step(rec.steps[k].0).unwrap();
                    total += t.elapsed();
                }
            }
            i = stop;
        }
        times.push(total.as_secs_f64());
        if tracing {
            let meta = {
                let ents: Vec<String> = w.entities.iter().map(|e| format!("[{},{},{},{}]", e[ent::INV_MASS], e[ent::COMPONENTS], e[ent::PARENT], e[ent::HAS_POSITION])).collect();
                let paths: Vec<String> = (0..w.path_count())
                    .map(|p| { let d = w.path_data(p); format!("{{\"joints\":{},\"ea\":{}}}", d[0], d[2]) })
                    .collect();
                format!("{{\"every\":{every},\"steps\":{n},\"dt\":{},\"entity_stride\":18,\"joint_stride\":7,\"entities\":[{}],\"paths\":[{}]}}",
                    rec.steps[0].0, ents.join(","), paths.join(","))
            };
            std::fs::write(format!("{}.json", opt("--trace").unwrap()), meta).unwrap();
            let mut f = std::fs::File::create(opt("--trace").unwrap()).unwrap();
            for v in &trace {
                f.write_all(&v.to_le_bytes()).unwrap();
            }
            eprintln!("trace: {} values, {} entities", trace.len(), w.entities.len());
        }
        if rep == 0 {
            if let Some(p) = opt("--final") {
                let mut f = std::fs::File::create(p).unwrap();
                for e in &w.entities {
                    for v in e {
                        f.write_all(&v.to_le_bytes()).unwrap();
                    }
                }
            }
        }
    }
    if bed.is_some() {
        let mut w = build(&rec);
        let mut touching = 0;
        for (dt, d) in &rec.steps[..n] {
            apply(&mut w, &rec, d);
            w.step(*dt).unwrap();
            touching += usize::from(!w.line_contacts().is_empty());
        }
        eprintln!("lines touch the bed in {touching} of {n} steps");
    }
    times.sort_by(f64::total_cmp);
    let med = times[times.len() / 2];
    println!(
        "{file}: steps={n} median_step_time={:.3}s ({:.2} us/step) min={:.3}s runs={:?}",
        med,
        med / n as f64 * 1e6,
        times[0],
        times.iter().map(|t| format!("{t:.3}")).collect::<Vec<_>>()
    );
}
