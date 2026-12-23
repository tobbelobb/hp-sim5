//! Lines that bend over the edge of the bed, against analytic results and
//! against the same line threaded through fixed eyelets.
mod common;
use common::*;
use hp_sim5_cable_solver::engine::{Block, StepError, OBSERVED};

const BED: Block = Block { low: [-1.0, -0.5], high: [1.0, 0.5], top: 0.0 };
const MU: f64 = 0.3;
const EA: f64 = 20000.0;
const DT: f64 = 0.001;

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f64>().sqrt()
}
/// Gravity leans out from the bed's x side, so that weights swing clear of it.
const DOWN: [f64; 3] = [0.8 * G, 0.0, -0.6 * G];
fn down(entities: Vec<Entity>, paths: Vec<Vec<f64>>) -> PhysicsWorld {
    let mut w = world(entities, paths);
    w.options[opt::GRAVITY..opt::GRAVITY + 3].copy_from_slice(&DOWN);
    w
}
/// A 1 kg weight on a line `rest` long from a fixed point.
fn hung(anchor: [f64; 3], at: [f64; 3], rest: f64) -> PhysicsWorld {
    let line = path(&[(ATTACHMENT, false, 0.0); 2], &[Seg { a: 0, b: 1, rest, pa: anchor, pb: at }], EA, 0.0);
    down(vec![fixed(0, anchor, 0.0), mass(1, at, 1.0)], vec![line])
}
/// The same, with the line threaded through eyelets.
fn threaded(anchor: [f64; 3], eyelets: &[[f64; 3]], at: [f64; 3], rests: &[f64]) -> PhysicsWorld {
    let mut entities = vec![fixed(0, anchor, 0.0), mass(1, at, 1.0)];
    entities.extend(eyelets.iter().enumerate().map(|(i, &p)| fixed(i + 2, p, MU)));
    let mut links = vec![(PINHOLE, false, 0.0); eyelets.len() + 2];
    links[0].0 = ATTACHMENT;
    links[eyelets.len() + 1].0 = ATTACHMENT;
    let points: Vec<_> = [anchor].iter().chain(eyelets).chain([&at]).copied().collect();
    let segs: Vec<_> = (0..=eyelets.len())
        .map(|i| Seg {
            a: if i == 0 { 0 } else { i + 1 },
            b: if i == eyelets.len() { 1 } else { i + 2 },
            rest: rests[i],
            pa: points[i],
            pb: points[i + 1],
        })
        .collect();
    down(entities, vec![path(&links, &segs, EA, 0.0)])
}
fn same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.to_bits() == b.to_bits())
}
fn position(w: &PhysicsWorld, id: usize) -> [f64; 3] {
    w.entities[id][ent::POSITION..ent::POSITION + 3].try_into().unwrap()
}
/// Slow a weight down, to let it come to rest.
fn damp(w: &mut PhysicsWorld, id: usize) {
    for k in 0..3 {
        w.entities[id][ent::VELOCITY + k] *= 0.98;
    }
}
fn energy(w: &PhysicsWorld, id: usize) -> f64 {
    let speed2: f64 = (0..3).map(|k| w.entities[id][ent::VELOCITY + k].powi(2)).sum();
    0.5 * speed2 - (0..3).map(|k| DOWN[k] * w.entities[id][ent::POSITION + k]).sum::<f64>()
}

#[test]
fn a_weight_hangs_from_the_edge_and_friction_shares_its_load() {
    let anchor = [0.0, 0.0, 0.2];
    let corner = [1.0, 0.0, 0.0];
    let over = distance(anchor, corner);
    let mut w = hung(anchor, [1.2, 0.0, -0.3], over + 0.4);
    w.set_line_contact(Some(BED), MU);
    for _ in 0..6000 {
        damp(&mut w, 1);
        w.step(DT).unwrap();
    }
    // Straight down from the edge, by the length that is left.
    let at = position(&w, 1);
    assert!(distance(at, [1.0 + 0.8 * 0.4, 0.0, -0.6 * 0.4]) < 1e-3, "{at:?}");
    let contacts = w.line_contacts();
    assert_eq!(contacts.len(), OBSERVED);
    assert_eq!(&contacts[..2], &[0.0, 0.0]);
    assert!(distance(contacts[2..5].try_into().unwrap(), corner) < 1e-9);
    // The host sees one segment, at the tension of its tighter side.
    assert_eq!(seg_count(&mut w, 0), 1);
    let turn = 0.6f64.atan2(0.8) - 0.2f64.atan2(1.0);
    let tight = tension(&mut w, 0, 0);
    assert!(tight > G * (1.0 - 1e-3) && tight < G * (MU * turn).exp() * 1.01, "{tight}");
}

#[test]
fn an_edge_pulls_exactly_as_an_eyelet_there_does() {
    let (anchor, corner, at) = ([0.0, 0.0, 0.2], [1.0, 0.0, 0.0], [1.3, 0.0, -0.4]);
    let (near, far) = (distance(anchor, corner), distance(corner, at));
    let mut edge = hung(anchor, at, near + far);
    edge.set_line_contact(Some(BED), MU);
    let mut eyelet = threaded(anchor, &[corner], at, &[near, far]);
    let mut lifted = 0;
    for _ in 0..3000 {
        edge.step(DT).unwrap();
        eyelet.step(DT).unwrap();
        lifted += usize::from(edge.line_contacts().is_empty());
        assert!(distance(position(&edge, 1), position(&eyelet, 1)) < 1e-9);
        let (one, two) = (tension(&mut edge, 0, 0), tension(&mut eyelet, 0, 0).max(tension(&mut eyelet, 0, 1)));
        assert!((one - two).abs() < 1e-6 * (1.0 + two), "{one} {two}");
    }
    assert_eq!(lifted, 0);
}

#[test]
fn a_line_clear_of_the_bed_moves_exactly_as_without_it() {
    let start = || {
        let mut w = hung([1.5, 0.0, 1.5], [1.9, 0.4, 0.8], 0.8);
        w.entities[1][ent::VELOCITY + 1] = 0.7;
        w
    };
    let (mut free, mut near) = (start(), start());
    near.set_line_contact(Some(BED), MU);
    for _ in 0..3000 {
        free.step(DT).unwrap();
        near.step(DT).unwrap();
        assert!(near.line_contacts().is_empty());
        assert!(same(&free.entities[1], &near.entities[1]));
        assert!(same(free.path_data(0), near.path_data(0)));
    }
}

#[test]
fn a_swing_wraps_and_unwraps_without_making_energy_or_line() {
    // A pendulum whose line meets the edge halfway, on every swing.
    let anchor = [0.8, 0.0, 0.3];
    let at = [1.9, 0.05, 0.2];
    let mut w = hung(anchor, at, distance(anchor, at));
    w.set_line_contact(Some(BED), MU);
    let address = w.path_data(0).as_ptr();
    let start = energy(&w, 1);
    let length = material(&mut w, 0);
    let (mut wraps, mut touched) = (0, false);
    for _ in 0..20000 {
        w.step(DT).unwrap();
        let touches = !w.line_contacts().is_empty();
        wraps += usize::from(touches && !touched);
        touched = touches;
        assert!(energy(&w, 1) < start + 1e-3, "{} J from {start}", energy(&w, 1));
        assert!((material(&mut w, 0) - length).abs() < 1e-9);
        assert_eq!(w.path_data(0).as_ptr(), address);
        assert_eq!(w.entities.len(), 2);
        let p = position(&w, 1);
        // The line may stretch, but not pass through the bed to be shorter.
        let around = if touches { distance(anchor, [1.0, p[1], 0.0]) + distance([1.0, p[1], 0.0], p) } else { distance(anchor, p) };
        assert!(around < length * 1.01, "{around}");
    }
    assert!(wraps >= 3, "{wraps}");
}

#[test]
fn a_line_slides_along_the_edge_until_friction_holds_it() {
    let run = |mu: f64| {
        let anchor = [0.5, 0.0, 0.2];
        let at = [1.2, 0.4, -0.3];
        let mut w = hung(anchor, at, 1.2);
        w.set_line_contact(Some(BED), mu);
        for _ in 0..20000 {
            damp(&mut w, 1);
            w.step(DT).unwrap();
        }
        let contacts = w.line_contacts();
        (contacts[3], position(&w, 1))
    };
    // Without friction the line settles where it is shortest.
    let (free, weight) = run(0.0);
    assert!(free.abs() < 2e-3 && weight[1].abs() < 2e-3, "{free} {weight:?}");
    // With it the line stops on the way, at the edge of its friction cone.
    let (held, weight) = run(MU);
    let near = (0.5f64.powi(2) + 0.2f64.powi(2) + held * held).sqrt();
    let press = (0.8 - 0.5 / near).hypot(0.2 / near - 0.6);
    assert!((held / near - MU * press).abs() < 0.02 * MU * press, "{held}");
    assert!((weight[1] - held).abs() < 0.02, "{weight:?}");
}

#[test]
fn a_line_that_starts_inside_the_bed_tightens_without_a_jerk() {
    // From a fixed point to an immovable weight, 8 cm into the bed.
    let (anchor, at) = ([2.0, 0.0, -0.3], [0.2, 0.0, 0.1]);
    let edge = distance(anchor, [1.0, 0.0, 0.0]) + distance([1.0, 0.0, 0.0], at);
    let line = path(
        &[(ATTACHMENT, false, 0.0); 2],
        &[Seg { a: 0, b: 1, rest: distance(anchor, at) * (1.0 - 1e-3), pa: anchor, pb: at }],
        EA,
        0.0,
    );
    let mut w = down(vec![fixed(0, anchor, 0.0), mass(1, at, 1e9)], vec![line]);
    w.options[opt::GRAVITY..opt::GRAVITY + 3].fill(0.0);
    w.step(DT).unwrap();
    let before = tension(&mut w, 0, 0);
    w.set_line_contact(Some(BED), MU);
    let mut last = before;
    for _ in 0..3000 {
        w.step(DT).unwrap();
        let now = tension(&mut w, 0, 0);
        assert!(now > last - 1e-6 && now - last < 0.01 * EA * (edge / distance(anchor, at) - 1.0), "{last} {now}");
        last = now;
    }
    // Then it is as tight as if it had been lowered onto the edge.
    let rest = rest(&mut w, 0, 0);
    assert!((last - EA * (edge - rest) / edge).abs() < 0.01 * last, "{last}");
    assert!(last > 2.0 * before);
    // Switched off, it is straight again.
    w.set_line_contact(None, MU);
    w.step(DT).unwrap();
    let after = tension(&mut w, 0, 0);
    assert!((after - before).abs() < 1e-3 * before, "{before} {after}");
    assert!(w.line_contacts().is_empty());
}

#[test]
fn contacts_survive_a_new_world_with_the_same_state() {
    let (anchor, at) = ([0.0, 0.0, 0.2], [1.3, 0.1, -0.4]);
    let mut w = hung(anchor, at, 1.6);
    w.set_line_contact(Some(BED), MU);
    for _ in 0..700 {
        w.step(DT).unwrap();
    }
    assert!(!w.line_contacts().is_empty());
    let state = w.export_spool_state(0);
    let mut copy = PhysicsWorld::new(w.entities.clone(), vec![w.path_data(0).to_vec()]);
    copy.options = w.options;
    assert!(copy.import_spool_state(0, &state, true));
    copy.set_line_contact(Some(BED), MU);
    assert_eq!(copy.export_spool_state(0), state);
    for _ in 0..700 {
        w.step(DT).unwrap();
        copy.step(DT).unwrap();
        assert_eq!(position(&w, 1), position(&copy, 1));
    }
    // Damaged or foreign state is refused.
    assert!(!copy.import_spool_state(0, &state[..state.len() - 1], true));
    // State from before lines could touch the print lacks the last value of
    // each contact, which tells whether it is on the print.
    let count = w.line_contacts().len() / OBSERVED;
    let contacts = state.len() - 6 * (count + 1) - 13 * count;
    assert_eq!((state[0], state[contacts - 2]), (5.0, count as f64));
    let mut old = state.clone();
    old[0] = 4.0;
    for k in (0..count).rev() {
        assert_eq!(old.remove(contacts + 13 * k + 12), 0.0);
    }
    assert!(copy.import_spool_state(0, &old, true));
    assert_eq!(copy.export_spool_state(0), state);
    // Without the bed the contacts are forgotten, and the state is the old kind.
    let mut plain = PhysicsWorld::new(w.entities.clone(), vec![w.path_data(0).to_vec()]);
    plain.options = w.options;
    assert!(plain.import_spool_state(0, &state, true));
    assert_eq!(plain.export_spool_state(0), state);
    plain.step(DT).unwrap();
    plain.set_line_contact(Some(BED), MU);
    assert!(plain.line_contacts().is_empty());
    assert_eq!(plain.export_spool_state(0)[0], 3.0);
}

#[test]
fn some_lines_pass_through() {
    // Between fixed guides, within one body, or marked as no line at all.
    let (a, b) = ([-2.0, 0.0, -0.1], [2.0, 0.0, -0.1]);
    let line = || path(&[(ATTACHMENT, false, 0.0); 2], &[Seg { a: 0, b: 1, rest: 3.9, pa: a, pb: b }], EA, 0.0);
    let mut marked = line();
    marked[hdr::TOUCHES] = -1.0;
    for (entities, line, touches) in [
        (vec![fixed(0, a, 0.0), fixed(1, b, 0.0)], line(), false),
        (vec![fixed(0, a, 0.0), mass(1, b, 1e9)], marked, false),
        (vec![fixed(0, a, 0.0), mass(1, b, 1e9)], line(), true),
    ] {
        let mut w = down(entities, vec![line]);
        w.set_line_contact(Some(BED), MU);
        w.step(DT).unwrap();
        assert_eq!(!w.line_contacts().is_empty(), touches);
    }
}

#[test]
fn a_failed_step_takes_nothing_from_a_touching_line() {
    // Just found, with length on loan, and after coming to rest.
    for steps in [0, 1, 40, 500] {
        let mut w = hung([0.0, 0.0, 0.2], [1.2, 0.0, -0.3], 1.4);
        w.set_line_contact(Some(BED), MU);
        for _ in 0..steps {
            w.step(DT).unwrap();
        }
        let mut untouched = w.fork();
        let good = w.entities[1][ent::VELOCITY];
        w.entities[1][ent::VELOCITY] = f64::MAX;
        assert_eq!(w.step(DT), Err(StepError::NonFinite));
        w.entities[1][ent::VELOCITY] = good;
        assert!(w.entities.iter().zip(&untouched.entities).all(|(a, b)| same(a, b)));
        for _ in 0..3 {
            assert!(same(w.path_data(0), untouched.path_data(0)));
            assert!(same(&w.export_spool_state(0), &untouched.export_spool_state(0)));
            w.step(DT).unwrap();
            untouched.step(DT).unwrap();
        }
        // Nor does one that fails after the bed is gone.
        w.set_line_contact(None, MU);
        w.step(DT).unwrap();
        w.entities[1][ent::VELOCITY] = f64::NAN;
        assert_eq!(w.step(DT), Err(StepError::NonFinite));
    }
}

#[test]
fn contacts_from_another_bed_are_found_anew() {
    let (anchor, at) = ([0.0, 0.0, 0.2], [1.3, 0.1, -0.4]);
    let mut w = hung(anchor, at, 1.6);
    w.set_line_contact(Some(BED), MU);
    for _ in 0..700 {
        w.step(DT).unwrap();
    }
    let state = w.export_spool_state(0);
    let small = Block { low: [-0.2; 2], high: [0.2; 2], top: 0.0 };
    for bed_first in [false, true] {
        let mut copy = PhysicsWorld::new(w.entities.clone(), vec![w.path_data(0).to_vec()]);
        copy.options = w.options;
        if bed_first {
            copy.set_line_contact(Some(small), MU);
        }
        assert!(copy.import_spool_state(0, &state, true));
        copy.set_line_contact(Some(small), MU);
        copy.step(DT).unwrap();
        for contact in copy.line_contacts().chunks(OBSERVED) {
            assert!(contact[2] <= 0.2, "{contact:?}");
        }
    }
}

#[test]
fn contacts_follow_when_the_host_merges_spans() {
    // A line over a roller that it has left again: the engine takes it out.
    let (a, wheel, b) = ([0.0, 0.0, 0.4], [0.5, -0.02, 0.2], [1.4, 0.0, -0.4]);
    let points = [a, [0.5, -0.02, 0.2], b];
    let segs = [
        Seg { a: 0, b: 1, rest: distance(points[0], points[1]), pa: points[0], pb: points[1] },
        Seg { a: 1, b: 2, rest: distance(points[1], points[2]), pa: points[1], pb: points[2] },
    ];
    let line = path(&[(ATTACHMENT, false, 0.0), (ROLLING, true, 0.0), (ATTACHMENT, false, 0.0)], &segs, EA, 0.0);
    let mut w = down(vec![fixed(0, a, 0.0), pulley(1, wheel, 0.01, 0.0, 0.0), mass(2, b, 1.0)], vec![line]);
    w.set_line_contact(Some(BED), MU);
    w.step(DT).unwrap();
    assert!(w.line_contacts().chunks(OBSERVED).all(|contact| contact[1] == 1.0));
    assert!(!w.line_contacts().is_empty());
    for (on, spans) in [(1.0, 1), (0.0, 1)] {
        w.options[opt::MERGE_JOINTS] = on;
        for _ in 0..20 {
            w.step(DT).unwrap();
        }
        assert_eq!(w.path_data(0)[hdr::COUNT] as usize, spans);
        assert_eq!(w.line_contacts().is_empty(), on == 1.0);
    }
    assert!(w.line_contacts().chunks(OBSERVED).all(|contact| contact[1] == 0.0));
}

#[test]
fn each_side_of_a_bend_has_its_own_tension() {
    let mut w = hung([0.0, 0.0, 0.2], [1.2, 0.0, -0.3], 1.4);
    w.set_line_contact(Some(BED), MU);
    for _ in 0..4000 {
        w.step(DT).unwrap();
        damp(&mut w, 1);
    }
    let contacts = w.line_contacts();
    let &[_, _, _, _, _, up, down] = &contacts[..] else { panic!("{contacts:?}") };
    // The weight hangs from the lower side. Friction may hold some of it.
    assert!((down - G).abs() < 0.01 * G, "{down}");
    assert!(up <= down * (1.0 + 1e-6) && up >= down * (-MU * PI).exp(), "{up} {down}");
    assert_eq!(tension(&mut w, 0, 0), up.max(down));
}

/// Where a line between two points that stay in place is bent.
fn bends(a: [f64; 3], b: [f64; 3]) -> Vec<[f64; 3]> {
    let line = path(&[(ATTACHMENT, false, 0.0); 2], &[Seg { a: 0, b: 1, rest: 100.0, pa: a, pb: b }], EA, 0.0);
    let mut w = world(vec![fixed(0, a, 0.0), mass(1, b, 1.0)], vec![line]);
    w.options[opt::GRAVITY..opt::GRAVITY + 3].fill(0.0);
    w.set_line_contact(Some(BED), MU);
    w.step(DT).unwrap();
    w.line_contacts().chunks(OBSERVED).map(|c| [c[2], c[3], c[4]]).collect()
}
/// How far a point is from the bed, and how far inside it.
fn off_bed(p: [f64; 3]) -> (f64, f64) {
    let out = [0, 1].map(|k| (BED.low[k] - p[k]).max(p[k] - BED.high[k]));
    let up = p[2] - BED.top;
    let far = out[0].max(0.0).hypot(out[1].max(0.0)).hypot(up.max(0.0));
    (far, (-out[0].max(out[1]).max(up)).max(0.0))
}

#[test]
fn clearance_never_overestimates_the_distance_and_agrees_on_contact() {
    let mut seed = 7_u64;
    let mut random = |span: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 33) as f64 / (1_u64 << 31) as f64 * 2.0 - 1.0) * span
    };
    let (mut clear, mut cut) = (0, 0);
    for _ in 0..4000 {
        let a = [random(2.0), random(2.0), random(1.0)];
        let b = [random(2.0), random(2.0), random(1.0)];
        if off_bed(a).1 > 0.0 || off_bed(b).1 > 0.0 {
            continue;
        }
        let between = |i: i32| [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * f64::from(i) / 2000.0);
        let far = (0..=2000).map(|i| off_bed(between(i)).0).fold(f64::INFINITY, f64::min);
        let bound = BED.clearance(a, b);
        assert!(bound <= far + 1e-9, "{bound} > {far}");
        if far > 2e-3 {
            assert!(bound > 0.0, "{a:?} {b:?} is {far} away");
            assert!(bends(a, b).is_empty());
            clear += 1;
        } else if bound < -1e-3 {
            // It bends round the bed, on its edges.
            let bends = bends(a, b);
            assert!(!bends.is_empty(), "{a:?} {b:?}");
            for at in bends {
                let (far, deep) = off_bed(at);
                assert!(far < 1e-9 && deep < 1e-9, "{at:?}");
            }
            cut += 1;
        }
    }
    assert!(clear > 500 && cut > 500, "{clear} {cut}");
}

#[test]
fn a_line_takes_the_shorter_way_round() {
    // Just below the top, across the whole bed: over it.
    let over = bends([-2.0, 0.0, -0.01], [2.0, 0.1, -0.02]);
    assert_eq!(over.iter().map(|at| (at[0], at[2])).collect::<Vec<_>>(), [(-1.0, 0.0), (1.0, 0.0)]);
    // Deep down past a corner: round it.
    let round = bends([0.8, 0.8, -0.6], [1.4, -0.2, -0.5]);
    assert_eq!(round.iter().map(|at| (at[0], at[1])).collect::<Vec<_>>(), [(1.0, 0.5)]);
    assert!(round[0][2] < -0.5);
    // From below to a point above the bed there is no way round.
    let up = bends([0.95, 0.9, -0.6], [0.95, 0.4, 0.1]);
    assert_eq!(up.iter().map(|at| (at[1], at[2])).collect::<Vec<_>>(), [(0.5, 0.0)]);
}

#[test]
fn a_line_that_grazes_the_bed_is_left_alone() {
    // Half a hundredth of a millimetre inside its side
    let (a, b) = ([-1.0, 0.499995, -0.1], [1.2, 0.499995, -0.1]);
    let step = |bed: Option<Block>| {
        let line = path(&[(ATTACHMENT, false, 0.0); 2], &[Seg { a: 0, b: 1, rest: distance(a, b), pa: a, pb: b }], EA, 0.0);
        let mut w = down(vec![fixed(0, a, 0.0), mass(1, b, 1.0)], vec![line]);
        w.set_line_contact(bed, MU);
        w.step(DT).unwrap();
        assert!(w.line_contacts().is_empty());
        w.entities[1]
    };
    assert!(same(&step(Some(BED)), &step(None)));
}
