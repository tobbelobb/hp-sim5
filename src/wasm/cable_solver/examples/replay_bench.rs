//! Replays a recorded host trajectory (scripts/record_engine_replay.mjs) through the
//! native Rust engine with no Node in the loop: wall-clock benchmark plus an
//! optional observable trace for fidelity comparison between solver variants.
//!
//! cargo run --release --example replay_bench -- FILE.hpr [--repeats N] [--warmup STEPS]
//!     [--trace OUT.bin --every K] [--steps N]      (HP_VARIANT=prod|it:N|rev:N|cp:TOL[:PASSES[:MARGIN[:LIMIT]]])
//! cargo run --release --example replay_bench -- FILE.hpr --shadow VARIANT,VARIANT,... [--every K] [--skip S] [--steps N]
//!     steps forks of one pre-step state with each variant; the first variant is the reference
//! cargo run --release --example replay_bench -- FILE.hpr --settle FRAMES:K --variants V,V,...
use hp_sim5_cable_solver::engine::PhysicsWorld;
use hp_sim5_cable_solver::{CoupledConfig, Entity};
use std::io::Write;
use std::time::Instant;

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
struct Recording {
    regions: Vec<Vec<f64>>,
    params: Vec<[f64; 4]>,
    spool: Vec<Vec<f64>>,
    steps: Vec<(f64, Vec<(u32, u32, f64)>)>,
}
fn load(path: &str) -> Recording {
    let bytes = std::fs::read(path).unwrap();
    let mut r = Rd(&bytes, 0);
    assert_eq!(r.u32(), 0x31525048, "bad magic");
    let n = r.u32() as usize;
    let lens: Vec<usize> = (0..n).map(|_| r.u32() as usize).collect();
    let np = r.u32() as usize;
    let params = (0..np).map(|_| [r.f64(), r.f64(), r.f64(), r.f64()]).collect();
    let regions = lens.iter().map(|&l| r.f64s(l)).collect();
    let spool = (0..np).map(|_| { let l = r.u32() as usize; r.f64s(l) }).collect();
    let ns = r.u32() as usize;
    let steps = (0..ns)
        .map(|_| {
            let dt = r.f64();
            let nd = r.u32() as usize;
            let d = (0..nd).map(|_| (r.u32(), r.u32(), r.f64())).collect::<Vec<_>>();
            // diffs are 16 bytes each: region u32, index u32, value f64
            (dt, d)
        })
        .collect();
    Recording { regions, params, spool, steps }
}
fn build(rec: &Recording, iterations: Option<f64>) -> PhysicsWorld {
    build_with(rec, iterations, std::env::var("HP_VARIANT").ok())
}
fn build_with(rec: &Recording, iterations: Option<f64>, variant: Option<String>) -> PhysicsWorld {
    let entities: Vec<Entity> = rec.regions[0].as_chunks::<160>().0.to_vec();
    let paths: Vec<Vec<f64>> = rec.regions[2..].to_vec();
    let mut w = PhysicsWorld::new(entities, paths);
    if let Some(v) = variant {
        parse_variant(&mut w, &v);
    }
    w.options.copy_from_slice(&rec.regions[1]);
    if let Some(n) = iterations {
        for p in 0..w.path_count() {
            w.path_data(p)[5] = n;
        }
    }
    for (p, s) in rec.spool.iter().enumerate() {
        if !s.is_empty() {
            assert!(w.import_spool_state(p, s, false), "spool import");
        }
    }
    for (p, q) in rec.params.iter().enumerate() {
        w.set_cable_spool_params_raw(p, q[0], q[1], q[2]);
        w.set_cable_series_compliance(p, q[3]);
    }
    w
}
fn apply(w: &mut PhysicsWorld, diffs: &[(u32, u32, f64)]) {
    for &(region, i, v) in diffs {
        let i = i as usize;
        match region {
            0 => w.entities[i / 160][i % 160] = v,
            1 => w.options[i] = v,
            _ => unreachable!(),
        }
    }
}
fn observe(w: &mut PhysicsWorld, out: &mut Vec<f64>) {
    for e in &w.entities {
        out.extend_from_slice(&e[0..7]);
        out.extend_from_slice(&e[69..75]);
        out.extend([e[58], e[59], e[60], e[66], e[134]]);
    }
    for p in 0..w.path_count() {
        let d = w.path_data(p);
        let n = d[0] as usize;
        let jo = 9 + (n + 1) * 5;
        for i in 0..n {
            out.extend_from_slice(&d[jo + i * 16 + 10..jo + i * 16 + 16]);
            out.push(d[jo + i * 16 + 3]);
        }
    }
}
/// Shadow evaluation: from identical pre-step states (the production trajectory),
/// step every variant once and compare observables against the first variant
/// (the "truth"), so errors are local to the solver, not accumulated chaos.
#[derive(Default, Clone)]
struct Acc {
    n: usize,
    sq: f64,
    max: f64,
}
impl Acc {
    fn add(&mut self, x: f64) {
        self.n += 1;
        self.sq += x * x;
        self.max = self.max.max(x.abs());
    }
    fn rms(&self) -> f64 {
        (self.sq / self.n.max(1) as f64).sqrt()
    }
}
/// Variants: `prod`; `it:N` (N sweeps); `rev:N` (N sweeps, reversed order first);
/// `cp:TOL[:PASSES[:MARGIN[:LINEARIZATION_LIMIT]]]` (coupled solve at TOL metres, declined steps run the production sweeps).
fn parse_variant(w: &mut PhysicsWorld, v: &str) {
    if let Some(n) = v.strip_prefix("it:") {
        w.settings.iterations = Some(n.parse().unwrap());
    } else if let Some(n) = v.strip_prefix("rev:") {
        w.settings.iterations = Some(n.parse().unwrap());
        w.settings.reverse_sweeps = true;
    } else if let Some(r) = v.strip_prefix("cp:") {
        let mut it = r.split(':');
        let mut cfg = CoupledConfig::new(it.next().unwrap().parse().unwrap());
        if let Some(p) = it.next() {
            cfg.max_passes = p.parse().unwrap();
        }
        if let Some(m) = it.next() {
            cfg.torque_margin = m.parse().unwrap();
        }
        if let Some(l) = it.next() {
            cfg.linearization_limit = l.parse().unwrap();
        }
        // `...:lenient` accepts slack-held rows too (analysis only).
        if it.next() == Some("lenient") {
            cfg.decline_slack_held = false;
        }
        w.settings.coupled = Some(cfg);
    } else if v != "prod" {
        panic!("unknown variant {v}");
    }
}
fn shadow(rec: &Recording, variants: &[String], every: usize, n: usize, skip: usize) {
    let mut main = build(rec, None);
    let ne = main.entities.len();
    let eff = (0..ne)
        .find(|&i| {
            let e = &main.entities[i];
            e[43] > 0.0 && (e[75] as u32) & 32 != 0 && (e[75] as u32) & 4 != 0
        })
        .expect("effector");
    let spools: Vec<usize> =
        (0..ne).filter(|&i| (main.entities[i][75] as u32) & 24 == 24).collect();
    let nv = variants.len();
    let names = ["pos_um", "rot_urad", "vel_um_s", "tension_mN", "force_vec_mN", "spool_torque_mNm", "drive_torque_mNm", "encoder_udeg"];
    let mut acc = vec![vec![Acc::default(); names.len()]; nv];
    // The same metrics restricted to steps where truth and variant agree on which cables are taut.
    let mut acc_agree = vec![vec![Acc::default(); names.len()]; nv];
    let mut agree_steps = vec![0usize; nv];
    let mut time = vec![0.0f64; nv];
    let mut samples = 0usize;
    let csv_path = std::env::var_os("HP_SHADOW_CSV");
    // Coupled-solve outcomes per variant, and the same error metrics on accepted steps only.
    let mut declines = vec![[0usize; hp_sim5_cable_solver::FALLBACKS.len()]; nv];
    let mut accepted_steps = vec![0usize; nv];
    let mut acc_accepted = vec![vec![Acc::default(); names.len()]; nv];
    let mut slip_mismatch = vec![0usize; nv];
    for k in 0..n {
        apply(&mut main, &rec.steps[k].1);
        if k % every == 0 && k >= skip {
            samples += 1;
            let mut obs = Vec::new();
            let mut accepted: Vec<bool> = Vec::new();
            let mut slip: Vec<f64> = Vec::new();
            let mut reasons: Vec<i32> = Vec::new();
            let mut pulls: Vec<(f64, f64)> = Vec::new();
            let mut nonlin: Vec<f64> = Vec::new();
            for (vi, v) in variants.iter().enumerate() {
                let mut w = main.fork();
                parse_variant(&mut w, v);
                w.settings.audit = std::env::var_os("HP_SHADOW_DUMP").is_some() || csv_path.is_some();
                let t = Instant::now();
                w.step(rec.steps[k].0).unwrap();
                time[vi] += t.elapsed().as_secs_f64();
                if std::env::var("HP_SHADOW_DUMP").ok().and_then(|x| x.parse::<usize>().ok()) == Some(k) {
                    for (ri, a) in w.row_audit().iter().enumerate().filter(|(_, a)| !a.dormant) {
                        println!("   {v} audit row {ri}: lambda {:.6e} C {:.6e} r {:.3e} violation {:.3e}", a.lambda, a.error, a.residual, a.violation());
                    }
                    let r = w.solve_report();
                    println!("   {v} solve report: attempts {} accepted {} declined {:?}", r.attempts, r.accepted, r.declined);
                    for (id, e) in w.entities.iter().enumerate().filter(|(_, e)| (e[75] as u32) & 24 == 24) {
                        println!("   {v} spool {id}: angle {:.9} torque {:.6} drive {:.6} slip {:.3e} limit {:.3}", e[66], e[59], e[134], e[148], e[61]);
                    }
                }
                {
                    // Dormant rows that damping alone would pull taut, and active rows that are slack.
                    let pull = w.row_audit().iter().filter(|a| a.dormant).map(|a| (-a.residual).max(0.0)).fold(0.0, f64::max);
                    let held = w.row_audit().iter().filter(|a| !a.dormant && a.lambda < 0.0 && a.error < -1e-9).map(|a| -a.error).fold(0.0, f64::max);
                    pulls.push((pull, held));
                    nonlin.push(match w.solve_report().last { Some(hp_sim5_cable_solver::Outcome::Accepted { nonlinearity, .. }) => nonlinearity, _ => -1.0 });
                }
                accepted.push(matches!(w.solve_report().last, Some(hp_sim5_cable_solver::Outcome::Accepted { .. })));
                slip.push(w.entities.iter().map(|e| e[148]).sum());
                match w.solve_report().last {
                    Some(hp_sim5_cable_solver::Outcome::Declined(r)) => {
                        declines[vi][r.index()] += 1;
                        reasons.push(r.index() as i32);
                    }
                    _ => reasons.push(-1),
                }
                let mut o = Vec::new();
                observe(&mut w, &mut o);
                obs.push(o);
            }
            // layout from observe(): 18 per entity, then 7 per joint
            let jn = (obs[0].len() - ne * 18) / 7;
            if std::env::var("HP_SHADOW_DUMP").ok().and_then(|v| v.parse::<usize>().ok()) == Some(k) {
                for (vi, o) in obs.iter().enumerate() {
                    let t: Vec<String> = (0..jn).map(|j| format!("{:.4}", o[ne * 18 + j * 7 + 1])).collect();
                    println!("  dump step {k} {}: eff pos {:?} tensions {:?} slip {:.4e} coupled accepted {}", variants[vi], &o[eff * 18..eff * 18 + 3], t, slip[vi], accepted[vi]);
                }
            }
            for vi in 1..nv {
                let (t, c) = (&obs[0], &obs[vi]);
                let d3 = |o: usize| ((c[o] - t[o]).powi(2) + (c[o + 1] - t[o + 1]).powi(2) + (c[o + 2] - t[o + 2]).powi(2)).sqrt();
                let same_set = (0..jn).all(|j| {
                    let o = ne * 18 + j * 7 + 1;
                    (t[o] > 1e-9) == (c[o] > 1e-9)
                });
                if same_set {
                    agree_steps[vi] += 1;
                }
                if accepted[vi] {
                    accepted_steps[vi] += 1;
                }
                // A spool slip (motor torque-limit yield) in only one of the two solutions.
                if (slip[vi] - slip[0]).abs() > 1e-12 {
                    slip_mismatch[vi] += 1;
                    if std::env::var_os("HP_SHADOW_WORST").is_some() {
                        println!("  step {k}: {} slip {:.3e} vs truth {:.3e}, coupled accepted: {}", variants[vi], slip[vi], slip[0], accepted[vi]);
                    }
                }
                if let Some(th) = std::env::var("HP_SHADOW_TENSION_MN").ok().and_then(|v| v.parse::<f64>().ok()) {
                    let worst = (0..jn).map(|j| ((c[ne * 18 + j * 7 + 1] - t[ne * 18 + j * 7 + 1]) * 1e3).abs()).fold(0.0, f64::max);
                    if worst > th {
                        println!("  step {k}: {} max tension err {worst:.1} mN, same_set={same_set}, coupled accepted={}, slip {:.3e} vs {:.3e}", variants[vi], accepted[vi], slip[vi], slip[0]);
                    }
                }
                let mut vals: Vec<(usize, f64)> = vec![(0, d3(eff * 18) * 1e6)];
                let dq: f64 = (0..4).map(|i| c[eff * 18 + 3 + i] * t[eff * 18 + 3 + i]).sum::<f64>().abs().min(1.0);
                vals.push((1, 2.0 * dq.acos() * 1e6));
                vals.push((2, d3(eff * 18 + 7) * 1e6));
                for j in 0..jn {
                    let o = ne * 18 + j * 7;
                    vals.push((3, (c[o + 1] - t[o + 1]) * 1e3));
                    vals.push((4, d3(o + 3) * 1e3));
                }
                for &sp in &spools {
                    vals.push((5, (c[sp * 18 + 14] - t[sp * 18 + 14]) * 1e3));
                    vals.push((6, (c[sp * 18 + 17] - t[sp * 18 + 17]) * 1e3));
                    vals.push((7, (c[sp * 18 + 16] - t[sp * 18 + 16]).to_degrees() * 1e6));
                }
                if let Some(th) = std::env::var("HP_SHADOW_ENC_UDEG").ok().and_then(|v| v.parse::<f64>().ok()) {
                    let worst = vals.iter().filter(|(c, _)| *c == 7).map(|(_, x)| x.abs()).fold(0.0, f64::max);
                    if worst > th {
                        println!("  step {k}: {} encoder error {worst:.0} udeg, coupled accepted={}, slip {:.3e} vs {:.3e}", variants[vi], accepted[vi], slip[vi], slip[0]);
                    }
                }
                if let Some(path) = &csv_path {
                    let tmax = (0..jn).map(|j| ((c[ne * 18 + j * 7 + 1] - t[ne * 18 + j * 7 + 1]) * 1e3).abs()).fold(0.0, f64::max);
                    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(path).unwrap();
                    writeln!(f, "{k},{},{},{},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e},{:.6e}", variants[vi], accepted[vi] as u8, reasons[vi], vals[0].1, tmax, pulls[vi].0, pulls[vi].1, pulls[0].0.max(pulls[0].1), nonlin[vi]).unwrap();
                }
                for &(cat, x) in &vals {
                    acc[vi][cat].add(x);
                    if accepted[vi] {
                        acc_accepted[vi][cat].add(x);
                    }
                    if same_set {
                        acc_agree[vi][cat].add(x);
                    }
                }
            }
        }
        main.step(rec.steps[k].0).unwrap();
    }
    println!("shadow: {samples} sampled steps (every {every}, skip {skip}); truth = {}", variants[0]);
    println!("errors are rms/max vs truth; 'same' = only steps where variant and truth agree on which cables are taut");
    println!("{:<14} {:>8} {:>6} | {:^19} | {:^19} | {:^19} | {:^19} | {:^19}", "variant", "us/step", "same%", "pos um (all)", "pos um (same)", "tension mN (all)", "tension mN (same)", "enc udeg (same)");
    let mut json = String::from("[");
    for vi in 0..nv {
        let t = time[vi] / samples as f64 * 1e6;
        if vi == 0 {
            println!("{:<14} {:>8.2}  (truth)", variants[vi], t);
            continue;
        }
        let f = |a: &Acc| format!("{:>8.3}/{:<9.3}", a.rms(), a.max);
        println!(
            "{:<14} {:>8.2} {:>6.1} | {} | {} | {} | {} | {}",
            variants[vi], t, agree_steps[vi] as f64 / samples as f64 * 100.0,
            f(&acc[vi][0]), f(&acc_agree[vi][0]), f(&acc[vi][3]), f(&acc_agree[vi][3]), f(&acc_agree[vi][7])
        );
        let cats = |set: &Vec<Acc>| names.iter().zip(set).map(|(n, a)| format!("\"{n}\":[{:.6e},{:.6e}]", a.rms(), a.max)).collect::<Vec<_>>().join(",");
        json += &format!("{}{{\"variant\":\"{}\",\"us_per_step\":{:.3},\"same_taut_set_fraction\":{:.4},\"all\":{{{}}},\"same_set\":{{{}}}}}", if vi > 1 { "," } else { "" }, variants[vi], t, agree_steps[vi] as f64 / samples as f64, cats(&acc[vi]), cats(&acc_agree[vi]));
    }
    json += "]";
    if let Some(path) = std::env::var_os("HP_SHADOW_JSON") {
        std::fs::write(path, json).unwrap();
    }
    for vi in 1..nv {
        if !variants[vi].starts_with("cp:") {
            println!("{:<14} slip mismatches vs truth: {}", variants[vi], slip_mismatch[vi]);
            continue;
        }
        let f = |a: &Acc| format!("{:>8.3}/{:<9.3}", a.rms(), a.max);
        println!(
            "{:<14} coupled solve accepted {:.1}% ({} of {} steps); accepted-only pos um {} tension mN {} enc udeg {}; slip mismatches vs truth {}",
            variants[vi], accepted_steps[vi] as f64 / samples as f64 * 100.0, accepted_steps[vi], samples,
            f(&acc_accepted[vi][0]), f(&acc_accepted[vi][3]), f(&acc_accepted[vi][7]), slip_mismatch[vi]
        );
        let why: Vec<String> = hp_sim5_cable_solver::FALLBACKS.iter().zip(declines[vi]).filter(|(_, c)| *c > 0).map(|(r, c)| format!("{}: {c}", r.name())).collect();
        println!("{:<14} declined: {}", "", if why.is_empty() { "none".into() } else { why.join(", ") });
    }
}
/// Passive-settle energy test: replay `f` recorded steps, then freeze the host
/// (no further writes, last commands persist) and watch mechanical energy
/// (translational KE + gravity PE of dynamic bodies + cable strain energy).
fn settle(rec: &Recording, variant: &str, f: usize, k: usize) {
    let mut w = build_with(rec, None, Some(variant.to_string()));
    for (dt, d) in rec.steps.iter().take(f) {
        apply(&mut w, d);
        w.step(*dt).unwrap();
    }
    let dt = rec.steps[f.min(rec.steps.len() - 1)].0;
    let energy = |w: &mut PhysicsWorld| -> (f64, f64, f64) {
        let g = [w.options[0], w.options[1], w.options[2]];
        let (mut ke, mut pe, mut el) = (0.0, 0.0, 0.0);
        for e in &w.entities {
            if e[43] > 0.0 {
                let m = 1.0 / e[43];
                ke += 0.5 * m * (e[69] * e[69] + e[70] * e[70] + e[71] * e[71]);
                pe -= m * (g[0] * e[0] + g[1] * e[1] + g[2] * e[2]);
            }
        }
        for p in 0..w.path_count() {
            let d = w.path_data(p);
            let n = d[0] as usize;
            let jo = 9 + (n + 1) * 5;
            for i in 0..n {
                let t = d[jo + i * 16 + 11];
                el += 0.5 * t * t * d[jo + i * 16 + 3] / d[2];
            }
        }
        (ke, pe, el)
    };
    let (mut prev, mut worst_up, mut e0) = (f64::NAN, 0.0f64, 0.0);
    let mut line = String::new();
    for i in 0..k {
        w.step(dt).unwrap();
        if i % 25 == 0 {
            let (ke, pe, el) = energy(&mut w);
            let tot = ke + pe + el;
            if i == 0 { e0 = tot; }
            if prev.is_finite() && tot - prev > worst_up { worst_up = tot - prev; }
            prev = tot;
            if i % 500 == 0 { line += &format!(" [{i}:E={:.6e} ke={:.2e}]", tot - e0, ke); }
        }
    }
    let (ke, pe, el) = energy(&mut w);
    let pos: Vec<String> = w.entities.iter().filter(|e| e[43] > 0.0).map(|e| format!("{:.9},{:.9},{:.9}", e[0], e[1], e[2])).collect();
    println!("settle {variant:>16}: worst_up={worst_up:.3e} J  final E-E0={:.6e} ke={ke:.3e} pe={pe:.6} el={el:.6}  pos={}\n   {line}", ke + pe + el - e0, pos.join(" | "));
}
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let file = &args[1];
    let opt = |k: &str| args.iter().position(|a| a == k).map(|i| args[i + 1].clone());
    if let Some(list) = opt("--shadow") {
        let rec = load(file);
        let variants: Vec<String> = list.split(',').map(String::from).collect();
        let n = opt("--steps").map_or(rec.steps.len(), |s| s.parse().unwrap()).min(rec.steps.len());
        shadow(&rec, &variants, opt("--every").map_or(50, |s| s.parse().unwrap()), n, opt("--skip").map_or(0, |s| s.parse().unwrap()));
        return;
    }
    if let Some(spec) = opt("--settle") {
        let rec = load(file);
        let (f, k) = spec.split_once(':').unwrap();
        for v in opt("--variants").unwrap().split(',') {
            settle(&rec, v, f.parse().unwrap(), k.parse().unwrap());
        }
        return;
    }
    let repeats: usize = opt("--repeats").map_or(3, |s| s.parse().unwrap());
    let warmup: usize = opt("--warmup").map_or(0, |s| s.parse().unwrap());
    let rec = load(file);
    let iterations: Option<f64> = opt("--iterations").map(|s| s.parse().unwrap());
    let n: usize = opt("--steps").map_or(rec.steps.len(), |s| s.parse().unwrap()).min(rec.steps.len());
    let every: usize = opt("--every").map_or(50, |s| s.parse().unwrap());
    let mut times = Vec::new();
    for rep in 0..repeats {
        let mut w = build(&rec, iterations);
        let mut trace = Vec::new();
        let tracing = rep == 0 && opt("--trace").is_some();
        // Untimed warmup (instruction cache/branch predictor) on a throwaway world.
        if warmup > 0 {
            let mut x = build(&rec, iterations);
            for (dt, d) in rec.steps.iter().take(warmup.min(n)) {
                apply(&mut x, d);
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
                    apply(&mut w, &rec.steps[k].1);
                    let t = Instant::now();
                    w.step(rec.steps[k].0).unwrap();
                    total += t.elapsed();
                    if k % every == 0 {
                        observe(&mut w, &mut trace);
                    }
                }
            } else {
                for k in i..stop {
                    apply(&mut w, &rec.steps[k].1);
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
                let ents: Vec<String> = w.entities.iter().map(|e| format!("[{},{},{},{}]", e[43], e[75], e[50], e[51])).collect();
                let paths: Vec<String> = (0..w.path_count())
                    .map(|p| { let d = w.path_data(p); format!("{{\"joints\":{},\"ea\":{},\"iterations\":{}}}", d[0], d[2], d[5]) })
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
            let r = w.solve_report();
            if r.attempts > 0 {
                let why: Vec<String> = hp_sim5_cable_solver::FALLBACKS.iter().zip(r.declined).filter(|(_, c)| *c > 0).map(|(f, c)| format!("{}: {c}", f.name())).collect();
                println!("coupled solve accepted {:.1}% ({} of {} attempts); declined: {}", r.accepted as f64 / r.attempts as f64 * 100.0, r.accepted, r.attempts, why.join(", "));
            }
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
