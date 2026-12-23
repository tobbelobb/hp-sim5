//! Lines that pull on what is printed, in the solver.
mod common;
use common::*;
use hp_sim5_cable_solver::engine::{Block, CELL, OBSERVED};

const RADIUS: f64 = 0.00078;
const BED: Block = Block { low: [-0.5, -0.5], high: [0.5, 0.5], top: RADIUS };
const MU: f64 = 0.45;
const EA: f64 = 20000.0;
const DT: f64 = 0.001;
type P = [f64; 3];

fn distance(a: P, b: P) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}
/// The cells of a shape, given its height at a point.
fn cells(height: impl Fn(f64, f64) -> f64) -> Vec<f64> {
    let mut cells = Vec::new();
    for i in -400..400 {
        for j in -400..400 {
            let top = height((f64::from(i) + 0.5) * CELL, (f64::from(j) + 0.5) * CELL);
            if top > 0.0 {
                cells.extend([f64::from(i), f64::from(j), top]);
            }
        }
    }
    cells
}
/// A 1 kg weight on a line `rest` long from a fixed point, in this gravity.
fn hung(anchor: P, at: P, rest: f64, gravity: P) -> PhysicsWorld {
    let line = path(&[(ATTACHMENT, false, 0.0); 2], &[Seg { a: 0, b: 1, rest, pa: anchor, pb: at }], EA, 0.0);
    let mut w = world(vec![fixed(0, anchor, 0.0), mass(1, at, 1.0)], vec![line]);
    w.options[opt::GRAVITY..opt::GRAVITY + 3].copy_from_slice(&gravity);
    w
}
fn position(w: &PhysicsWorld) -> P {
    w.entities[1][ent::POSITION..ent::POSITION + 3].try_into().unwrap()
}
fn velocity(w: &PhysicsWorld) -> P {
    w.entities[1][ent::VELOCITY..ent::VELOCITY + 3].try_into().unwrap()
}
fn energy(w: &PhysicsWorld, gravity: P) -> f64 {
    let (p, v) = (position(w), velocity(w));
    (0..3).map(|k| 0.5 * v[k] * v[k] - gravity[k] * p[k]).sum()
}
fn damp(w: &mut PhysicsWorld) {
    for k in 0..3 {
        w.entities[1][ent::VELOCITY + k] *= 0.98;
    }
}
/// The line's points: its ends, and where it bends.
fn shape(w: &PhysicsWorld, anchor: P) -> Vec<P> {
    let mut points = vec![anchor];
    points.extend(w.line_contacts().chunks(OBSERVED).map(|c| [c[2], c[3], c[4]]));
    points.push(position(w));
    points
}

#[test]
fn a_printed_block_holds_a_weight_as_a_bed_of_that_size_does() {
    let down = [0.8 * G, 0.0, -0.6 * G];
    // The bed's top is at height 0, and that of the block 0.2 m up.
    let settle = |bed: Block, print: &[f64], up: f64| {
        let mut w = hung([-0.2, 0.0, 0.05 + up], [0.18, 0.0, -0.1 + up], 0.45, down);
        w.raise_print(print);
        w.set_line_contact(Some(bed), MU);
        for _ in 0..8000 {
            damp(&mut w);
            w.step(DT).unwrap();
        }
        let ([x, y, z], mut contacts) = (position(&w), w.line_contacts());
        contacts.chunks_mut(OBSERVED).for_each(|c| c[4] -= up);
        ([x, y, z - up], contacts)
    };
    let (on_bed, bed) = settle(Block { low: [-0.1, -0.1], high: [0.1, 0.1], top: RADIUS }, &[], 0.0);
    let (on_print, print) = settle(BED, &cells(|x, y| if x.abs().max(y.abs()) < 0.1 { 0.2 } else { 0.0 }), 0.2);
    assert!(distance(on_bed, on_print) < 5e-4, "{on_bed:?} {on_print:?}");
    assert!(!bed.is_empty());
    assert_eq!(bed.len(), print.len(), "{bed:?} {print:?}");
    for (bed, print) in bed.chunks(OBSERVED).zip(print.chunks(OBSERVED)) {
        for k in 2..OBSERVED {
            assert!((bed[k] - print[k]).abs() < if k < 5 { 5e-4 } else { 0.02 * G }, "{bed:?} {print:?}");
        }
    }
}

#[test]
fn a_line_between_ends_above_the_bed_touches_only_the_print() {
    // Level across the whole bed, just above its surface and just below. Both are
    // lower than a line that lies on it.
    for (height, contacts) in [(0.5 * RADIUS, 0), (-0.5 * RADIUS, 2)] {
        let mut w = hung([-0.7, 0.0, height], [0.7, 0.0, height], 1.4, [0.0; 3]);
        w.set_line_contact(Some(BED), MU);
        w.step(DT).unwrap();
        assert_eq!(w.line_contacts().len(), contacts * OBSERVED, "{height}");
        w.raise_print(&cells(|x, y| if x.abs().max(y.abs()) < 0.02 { 0.02 } else { 0.0 }));
        w.step(DT).unwrap();
        let highest = w.line_contacts().chunks(OBSERVED).map(|c| c[4]).fold(0.0, f64::max);
        assert!((highest - 0.02 - RADIUS).abs() < 1e-6, "{height}: {highest}");
    }
}

#[test]
fn a_swing_wraps_round_a_tower_without_making_energy_or_line() {
    // Level gravity, so that the line meets the tower's side.
    let down = [0.0, -G, 0.0];
    let (anchor, at) = ([0.0, 0.3, 0.1], [-0.4, 0.1, 0.1]);
    let mut w = hung(anchor, at, distance(anchor, at), down);
    w.raise_print(&cells(|x, y| if (x - 0.03).hypot(y - 0.1) < 0.02 { 0.2 } else { 0.0 }));
    w.set_line_contact(Some(BED), MU);
    let (start, length) = (energy(&w, down), material(&mut w, 0));
    let (mut wraps, mut touched, mut most) = (0, false, 0);
    for _ in 0..12000 {
        w.step(DT).unwrap();
        let line = shape(&w, anchor);
        wraps += usize::from(line.len() > 2 && !touched);
        (touched, most) = (line.len() > 2, most.max(line.len() - 2));
        assert!(energy(&w, down) < start + 2e-3, "{} J from {start}", energy(&w, down));
        assert!((material(&mut w, 0) - length).abs() < 1e-9);
        assert!(line.windows(2).map(|p| distance(p[0], p[1])).sum::<f64>() < length * 1.01);
    }
    assert!(wraps >= 3 && most >= 2, "{wraps} {most}");
}

#[test]
fn a_print_that_grows_into_a_line_tightens_it_softly() {
    // A weight pulls a line taut over a block that rises a layer at a time.
    let down = [G, 0.0, 0.0];
    let (anchor, at) = ([-0.3, 0.0, 0.1], [0.3, 0.0, 0.1]);
    let mut w = hung(anchor, at, distance(anchor, at), down);
    w.set_line_contact(Some(BED), MU);
    let mut most: f64 = 0.0;
    for step in 0..7000 {
        // Once it hangs still
        if step % 100 == 0 && (1000..4000).contains(&step) {
            let top = 0.095 + 0.0004 * f64::from(step / 100 - 10);
            w.raise_print(&cells(|x, y| if x.abs().max(y.abs()) < 0.02 { top } else { 0.0 }));
        }
        damp(&mut w);
        w.step(DT).unwrap();
        most = most.max(if step < 1000 { 0.0 } else { tension(&mut w, 0, 0) });
    }
    let line = shape(&w, anchor);
    assert!(line.len() > 2 && line[1..line.len() - 1].iter().all(|p| (p[2] - 0.1066 - RADIUS).abs() < 1e-6), "{line:?}");
    assert!(most < 1.3 * G, "{most}");
}

#[test]
fn a_layer_under_a_line_that_is_pulled_aside_does_not_jerk_it() {
    // A ridge that slopes grows while the weight pulls the line along it.
    let anchor = [-0.3, 0.0, 0.1];
    for (side, slope) in [(0.4, 0.2), (0.6, 0.3)] {
        let mut w = hung(anchor, [0.3, 0.0, 0.1], 0.6, [G, side * G, 0.0]);
        w.set_line_contact(Some(BED), MU);
        let (mut most, mut before, mut jerks) = (0.0_f64, f64::INFINITY, 0);
        for step in 0..5000 {
            if step % 100 == 0 && step >= 1000 {
                let top = 0.095 + 0.0004 * f64::from(step / 100 - 10);
                w.raise_print(&cells(|x, y| if x.abs() < 0.02 && y.abs() < 0.35 { top + slope * y.max(0.0) } else { 0.0 }));
            }
            damp(&mut w);
            w.step(DT).unwrap();
            let now = tension(&mut w, 0, 0);
            jerks += usize::from(step > 1000 && now > 1.5 * before.max(5.0));
            (most, before) = (if step > 1000 { most.max(now) } else { 0.0 }, now);
        }
        assert!(!w.line_contacts().is_empty() && jerks == 0 && most < 2.0 * G, "{side} {slope}: {most} N, {jerks} jerks");
    }
}

#[test]
fn contacts_on_the_print_survive_a_new_world_with_the_same_state() {
    let down = [0.0, -G, 0.0];
    let (anchor, at) = ([0.0, 0.3, 0.1], [-0.4, 0.1, 0.1]);
    let print = cells(|x, y| if (x - 0.03).hypot(y - 0.1) < 0.02 { 0.2 } else { 0.0 });
    let mut w = hung(anchor, at, distance(anchor, at), down);
    w.raise_print(&print);
    w.set_line_contact(Some(BED), MU);
    while w.line_contacts().len() < 2 * OBSERVED {
        w.step(DT).unwrap();
    }
    let state = w.export_spool_state(0);
    for early in [false, true] {
        let mut copy = PhysicsWorld::new(w.entities.clone(), vec![w.path_data(0).to_vec()]);
        copy.options = w.options;
        if early {
            copy.raise_print(&print);
            copy.set_line_contact(Some(BED), MU);
        }
        assert!(copy.import_spool_state(0, &state, true));
        if !early {
            copy.set_line_contact(Some(BED), MU);
            copy.raise_print(&print);
        }
        assert_eq!(copy.export_spool_state(0), state);
        let mut original = w.fork();
        for _ in 0..400 {
            original.step(DT).unwrap();
            copy.step(DT).unwrap();
            assert_eq!(position(&original), position(&copy));
        }
    }
    // Without the print, the line lets go.
    w.clear_print();
    w.step(DT).unwrap();
    assert!(w.line_contacts().is_empty());
}

#[test]
fn weights_swing_over_any_print_without_a_failed_step_or_a_gain() {
    let mut seed = 5_u64;
    let mut random = move |low: f64, high: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        low + (high - low) * (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let (mut touched, mut steps, mut most, mut gained) = (0, 0, 0, 0.0_f64);
    for _ in 0..25 {
        let shapes: Vec<_> = (0..6)
            .map(|_| (random(-0.15, 0.15), random(-0.15, 0.15), random(0.005, 0.06), random(0.005, 0.12), random(-0.1, 0.1), random(0.0, 1.0)))
            .collect();
        let print = cells(|x, y| {
            shapes.iter().fold(0.0, |top, &(cx, cy, r, h, slope, kind)| {
                let (x, y) = (x - cx, y - cy);
                let inside = if kind < 0.5 { x.hypot(y) < r } else { x.abs() < r && y.abs() < 0.5 * r };
                if inside { top.max(h + slope * x) } else { top }
            })
        });
        for _ in 0..4 {
            let down = [random(-G, G), random(-G, G), random(-0.3 * G, 0.1 * G)];
            let anchor = [-0.35, random(-0.3, 0.3), random(0.02, 0.15)];
            let at = [random(0.2, 0.4), random(-0.3, 0.3), random(0.02, 0.15)];
            let mut w = hung(anchor, at, distance(anchor, at) * random(0.98, 1.02), down);
            w.raise_print(&print);
            w.set_line_contact(Some(BED), MU);
            let length = material(&mut w, 0);
            let mut least = f64::INFINITY;
            let tops: std::collections::HashMap<_, _> = print.chunks(3).map(|c| ([c[0] as i32, c[1] as i32], c[2])).collect();
            for step in 0..2500 {
                w.step(DT).unwrap();
                // The weight itself touches nothing. Stop when it is in the
                // print or the bed, where no line can follow it.
                let p = position(&w);
                let inside = tops.get(&[0, 1].map(|k| (p[k] / CELL).floor() as i32)).is_some_and(|&top| top + RADIUS > p[2]);
                if inside || (p[2] < RADIUS && p[0].abs().max(p[1].abs()) < 0.5) {
                    break;
                }
                let line = shape(&w, anchor);
                assert!(line.iter().flatten().all(|x| x.is_finite()));
                assert!((material(&mut w, 0) - length).abs() < 1e-9, "{} {:?} {line:?}", material(&mut w, 0) - length, w.line_contacts());
                touched += usize::from(line.len() > 2);
                most = most.max(line.len() - 2);
                steps += 1;
                // What a line that starts out cutting through is lent is spent by now.
                if step > 1000 {
                    let seen = w.line_contacts();
                    let mut pull: Vec<f64> = seen.chunks(OBSERVED).map(|c| c[5]).collect();
                    pull.push(seen.last().copied().unwrap_or_else(|| tension(&mut w, 0, 0)));
                    let stretch: f64 = (0..pull.len()).map(|k| pull[k].powi(2) * distance(line[k], line[k + 1]) / (2.0 * EA)).sum();
                    let now = energy(&w, down) + stretch;
                    least = least.min(now);
                    gained = gained.max(now - least);
                }
            }
        }
    }
    println!("{touched} of {steps} steps touch, at most {most} bends, {gained} J gained");
    assert!(touched > steps / 10);
    assert!(gained < 0.1, "{gained}");
}
