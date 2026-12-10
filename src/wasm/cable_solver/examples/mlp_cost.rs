//! Cost floor of a NeDO-sized learned update on this CPU (single thread, no
//! weights trained: arithmetic cost only). A ~110K-parameter MLP is evaluated once
//! per "iteration"; compare with the measured cost of a Gauss-Seidel sweep or a
//! coupled Newton pass of the same cable system (see replay_bench).
//!
//!     cargo run --release --example mlp_cost
use std::hint::black_box;
use std::time::Instant;

fn forward32(layers: &[(usize, usize, Vec<f32>, Vec<f32>)], x: &[f32], buf: &mut Vec<f32>, out: &mut Vec<f32>) {
    buf.clear();
    buf.extend_from_slice(x);
    for (li, (i, o, w, b)) in layers.iter().enumerate() {
        out.clear();
        for r in 0..*o {
            let row = &w[r * i..(r + 1) * i];
            let mut s = b[r];
            for k in 0..*i {
                s += row[k] * buf[k];
            }
            out.push(if li + 1 < layers.len() { s.max(0.0) } else { s });
        }
        std::mem::swap(buf, out);
    }
}

fn main() {
    // 32 inputs (per-node features) -> 3 hidden layers -> 3 outputs, ~110K parameters.
    let sizes = [32usize, 192, 192, 192, 12];
    let mut layers = Vec::new();
    let mut params = 0;
    let mut seed = 12345u64;
    let mut rnd = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 40) as f32 / (1u64 << 24) as f32) - 0.5
    };
    for w in sizes.windows(2) {
        let (i, o) = (w[0], w[1]);
        params += i * o + o;
        layers.push((i, o, (0..i * o).map(|_| rnd() * 0.1).collect::<Vec<f32>>(), (0..o).map(|_| rnd() * 0.01).collect::<Vec<f32>>()));
    }
    let x: Vec<f32> = (0..sizes[0]).map(|_| rnd()).collect();
    let (mut buf, mut out) = (Vec::new(), Vec::new());
    for rows in [1usize, 9, 12, 20] {
        // One evaluation per cable row (shared weights), as a per-node learned update would do.
        let reps = 20000 / rows.max(1);
        let t = Instant::now();
        let mut acc = 0.0f32;
        for _ in 0..reps {
            for _ in 0..rows {
                forward32(&layers, black_box(&x), &mut buf, &mut out);
                acc += buf[0];
            }
        }
        let us = t.elapsed().as_secs_f64() * 1e6 / reps as f64;
        println!("params {params}: {rows:>2} rows per sweep -> {us:.1} us per learned sweep (acc {acc:.3})");
    }
}
