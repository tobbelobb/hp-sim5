//! B1 sheave friction (planning/b1-sheave-friction-spec.md): a passive wheel
//! with `bearing:frictionTorque` tau holds a tension difference of at most
//! Delta = tau / r_eff, r_eff the wheel radius plus half the line thickness
//! when layering is on. Strand k, past n_k such wheels from the driven end,
//! carries T0 - s*n_k*Delta while the line moves (s = +1 reeling in).
mod common;
use common::*;

const EA: f64 = 1e5;
const R: f64 = 0.05;
const HALF: f64 = 5e-4; // half line thickness
const TAU: f64 = 0.01; // Nm
const DT: f64 = 0.001;

fn delta() -> f64 {
    TAU / (R + HALF)
}

/// Driven end (0) -> three half-wrapped wheels (1, 2, 3; over, under, over) ->
/// fixed end (4). Every span is a vertical metre. `lossy` gives the wheels a
/// worn bearing; otherwise the middle wheel is a frictionless pinhole and wheels 1 and
/// 3 have ideal bearings. Each wheel's moment of inertia is that of a `rim` kg rim.
/// The line starts at rest, every span at `pretension` N.
fn chain(lossy: bool, rim: f64, pretension: f64) -> PhysicsWorld {
    chain_at_radius(lossy, rim, pretension, R, HALF, TAU, true)
}

fn chain_at_radius(lossy: bool, rim: f64, pretension: f64, radius: f64,
                   half_width: f64, torque: f64, layering: bool) -> PhysicsWorld {
    let r = radius + if layering { half_width } else { 0.0 };
    let bearing = lossy.then_some(torque);
    let middle = if lossy {
        wheel(2, [2.0 * r, -1.0, 0.0], radius, 0.5, rim * radius * radius, bearing)
    } else {
        fixed(2, [2.0 * r, -1.0, 0.0], 0.0)
    };
    let es = vec![
        fixed(0, [-r, -1.0, 0.0], 0.0),
        wheel(1, [0.0, 0.0, 0.0], radius, 0.5, rim * radius * radius, bearing),
        middle,
        wheel(3, [4.0 * r, 0.0, 0.0], radius, 0.5, rim * radius * radius, bearing),
        fixed(4, [5.0 * r, -1.0, 0.0], 0.0),
    ];
    let (bottom_in, bottom_out) = if lossy { (r, 3.0 * r) } else { (2.0 * r, 2.0 * r) };
    let span = |a, b, pa: [f64; 3], pb: [f64; 3]| {
        let rest = ((pa[0] - pb[0]).powi(2) + (pa[1] - pb[1]).powi(2)).sqrt() * (1.0 - pretension / EA);
        Seg { a, b, rest, pa, pb }
    };
    let segs = [
        span(0, 1, [-r, -1.0, 0.0], [-r, 0.0, 0.0]),
        span(1, 2, [r, 0.0, 0.0], [bottom_in, -1.0, 0.0]),
        span(2, 3, [bottom_out, -1.0, 0.0], [3.0 * r, 0.0, 0.0]),
        span(3, 4, [5.0 * r, 0.0, 0.0], [5.0 * r, -1.0, 0.0]),
    ];
    let middle_link = if lossy { (ROLLING, false, PI * r) } else { (PINHOLE, true, 0.0) };
    let links = [
        (ATTACHMENT, true, 0.0),
        (ROLLING, true, PI * r),
        middle_link,
        (ROLLING, true, PI * r),
        (ATTACHMENT, true, 0.0),
    ];
    let mut d = path(&links, &segs, EA, 0.0);
    d[hdr::HALF_WIDTH] = half_width;
    let mut w = world(es, vec![d]);
    w.options[opt::GRAVITY + 1] = 0.0; // no gravity: only the driven end loads the line
    w.options[opt::LAYERING] = if layering { 1.0 } else { 0.0 };
    w
}

fn tensions(w: &mut PhysicsWorld) -> Vec<f64> {
    (0..4).map(|i| tension(w, 0, i)).collect()
}

/// Move the driven end to `y` over `steps`, then hold it for 200 steps.
fn drive(w: &mut PhysicsWorld, y: f64, steps: usize) -> Vec<f64> {
    let y0 = w.entities[0][ent::POSITION + 1];
    for k in 1..=steps {
        w.entities[0][ent::POSITION + 1] = y0 + (y - y0) * k as f64 / steps as f64;
        w.step(DT).unwrap();
    }
    for _ in 0..200 {
        w.step(DT).unwrap();
    }
    tensions(w)
}

/// Tension drops across the wheels, driven end first.
fn drops(t: &[f64]) -> Vec<f64> {
    t.windows(2).map(|p| p[0] - p[1]).collect()
}

#[test]
fn worn_wheels_step_tension_by_torque_over_radius() {
    let delta = delta();
    let mut w = chain(true, 1e-4, 0.0);
    let y0 = w.entities[0][ent::POSITION + 1];
    // Reel in: 1.2 mm over the 4 m line, about 30 N.
    let t_in = drive(&mut w, y0 - 1.2e-3, 2000);
    // Pay out half of it.
    let t_out = drive(&mut w, y0 - 0.6e-3, 2000);
    let (d_in, d_out) = (drops(&t_in), drops(&t_out));
    eprintln!("Delta {delta:.5} N; reel in T {t_in:.4?} drops {d_in:.5?}; pay out T {t_out:.4?} drops {d_out:.5?}");
    for (d_in, d_out) in d_in.iter().zip(&d_out) {
        assert!((d_in - delta).abs() < 2e-3 * delta, "reel-in drop {d_in} vs {delta}");
        assert!((d_out + delta).abs() < 2e-3 * delta, "payout drop {d_out} vs {}", -delta);
    }
}

#[test]
fn worn_wheels_hold_inside_the_band() {
    let delta = delta();
    let mut w = chain(true, 1e-4, 0.0);
    let y0 = w.entities[0][ent::POSITION + 1];
    let held = drive(&mut w, y0 - 1.2e-3, 2000);
    // Back off the driven end by a tension drop of Delta in its own span: wheel 1
    // goes from the reel-in edge of its band to its middle, the rest stay put.
    let y = w.entities[0][ent::POSITION + 1];
    let backed = drive(&mut w, y + delta / EA, 200);
    eprintln!("held {:.5?}; backed off {:.5?}", drops(&held), drops(&backed));
    assert!((held[0] - backed[0] - delta).abs() < 0.02 * delta, "driven span {} -> {}", held[0], backed[0]);
    assert!(drops(&backed)[0].abs() < 0.02 * delta, "wheel 1 drop {}", drops(&backed)[0]);
    for i in 1..4 {
        assert!((held[i] - backed[i]).abs() < 0.02 * delta, "span {i} moved {} -> {}", held[i], backed[i]);
    }
}

#[test]
fn ideal_wheels_and_pinholes_pass_tension_unchanged() {
    let mut w = chain(false, 1e-4, 0.0);
    let y0 = w.entities[0][ent::POSITION + 1];
    let t_in = drive(&mut w, y0 - 1.2e-3, 2000);
    let t_out = drive(&mut w, y0 - 0.6e-3, 2000);
    eprintln!("zero-loss reel in {t_in:.6?}; pay out {t_out:.6?}");
    for t in [t_in, t_out] {
        for d in drops(&t) {
            assert!(d.abs() < 1e-6 * t[0], "drop {d} at {}", t[0]);
        }
    }
}

/// A jump in tension while the wheels stick: each wheel's band is the
/// bearing's Delta at this step's tensions, not the ratio 1 + Delta/T that
/// Delta made at the last step's lower tension, already on the jump step.
#[test]
fn sticking_worn_wheels_slip_at_delta_when_the_tension_jumps() {
    let delta = delta();
    let mut w = chain(true, 1e-4, 5.0);
    for _ in 0..10 {
        w.step(DT).unwrap();
    }
    let before = tensions(&mut w);
    // 0.1 mm in one step, about 10 N more were the wheels to hold.
    w.entities[0][ent::POSITION + 1] -= 0.1e-3;
    let mut after = Vec::new();
    for _ in 0..3 {
        w.step(DT).unwrap();
        after.push(tensions(&mut w));
    }
    let later: Vec<_> = after.iter().map(|t| drops(t)).collect();
    eprintln!("Delta {delta:.5} N; before {before:.4?}; after the jump {after:.4?}, drops {later:.5?}");
    for d in drops(&before) {
        assert!(d.abs() < 1e-3 * delta, "drop {d} at rest");
    }
    assert!(after[2][3] > 1.4 * before[3], "the far span only went {} -> {} N", before[3], after[2][3]);
    for d in later.concat() {
        assert!((d - delta).abs() < 1e-2 * delta, "drop {d} vs {delta} after the jump");
    }
}

/// A jump in tension while the wheels already slip: the ratios 1 + Delta/T
/// from the last step's tensions would double each drop when T doubles. The
/// step repeats its solve with the slip directions kept until every drop is
/// Delta at the solved tensions.
#[test]
fn slipping_worn_wheels_keep_delta_when_the_tension_jumps() {
    let delta = delta();
    let mut w = chain(true, 1e-4, 0.0);
    let y0 = w.entities[0][ent::POSITION + 1];
    drive(&mut w, y0 - 0.4e-3, 400);
    // Keep reeling in, so the wheels slip.
    for _ in 0..20 {
        w.entities[0][ent::POSITION + 1] -= 1e-6;
        w.step(DT).unwrap();
    }
    let before = tensions(&mut w);
    // 0.4 mm in one step doubles the tension.
    w.entities[0][ent::POSITION + 1] -= 0.4e-3;
    w.step(DT).unwrap();
    let jump = tensions(&mut w);
    eprintln!("Delta {delta:.5} N; before {before:.4?} drops {:.5?}; jump {jump:.4?} drops {:.5?}", drops(&before), drops(&jump));
    assert!(jump[3] > 1.8 * before[3], "the far span only went {} -> {} N", before[3], jump[3]);
    for d in drops(&before).into_iter().chain(drops(&jump)) {
        assert!((d - delta).abs() < 1e-2 * delta, "drop {d} vs {delta}");
    }
}


/// Rims of `rim` kg accelerating at `a` add rim * a * (R / r)^2 to each drop.
fn accelerated_drops(rim: f64, a: f64) -> (Vec<f64>, Vec<f64>) {
    let mut w = chain(true, rim, 0.0);
    let y0 = w.entities[0][ent::POSITION + 1];
    drive(&mut w, y0 - 0.4e-3, 200);
    // Both ends travel together, the line runs from end 4 toward end 0.
    let (y0, y4) = (w.entities[0][ent::POSITION + 1], w.entities[4][ent::POSITION + 1]);
    let mut moved = 0.0;
    for k in 1..=200 {
        moved = 0.5 * a * (k as f64 * DT).powi(2);
        w.entities[0][ent::POSITION + 1] = y0 - moved;
        w.entities[4][ent::POSITION + 1] = y4 + moved;
        w.step(DT).unwrap();
    }
    let accelerating = drops(&tensions(&mut w));
    // Then on at the speed reached.
    let speed = a * 200.0 * DT;
    for k in 1..=100 {
        let at = moved + speed * k as f64 * DT;
        w.entities[0][ent::POSITION + 1] = y0 - at;
        w.entities[4][ent::POSITION + 1] = y4 + at;
        w.step(DT).unwrap();
    }
    (accelerating, drops(&tensions(&mut w)))
}

#[test]
fn worn_wheel_inertia_adds_to_the_drop_while_accelerating() {
    let delta = delta();
    let a = 1.0;
    let r = R + HALF;
    for rim in [1e-4, 0.05] {
        let inertial = rim * R * R * a / (r * r);
        let (accelerating, steady) = accelerated_drops(rim, a);
        eprintln!("rim {rim} kg: Delta {delta:.5} + {inertial:.5} N; accelerating {accelerating:.5?}, steady {steady:.5?}");
        for d in accelerating {
            assert!((d - delta - inertial).abs() < 0.01 * delta, "rim {rim}: drop {d} vs {}", delta + inertial);
        }
        for d in steady {
            assert!((d - delta).abs() < 0.01 * delta, "rim {rim}: steady drop {d} vs {delta}");
        }
    }
}


#[test]
fn slipping_worn_wheels_resume_from_a_checkpoint() {
    // Reeling in, so the wheels slip and their rims carry speed.
    let creep = |w: &mut PhysicsWorld, steps: usize| {
        for _ in 0..steps {
            w.entities[0][ent::POSITION + 1] -= 1e-6;
            w.step(DT).unwrap();
        }
    };
    let mut w = chain(true, 1e-4, 0.0);
    let y0 = w.entities[0][ent::POSITION + 1];
    drive(&mut w, y0 - 0.4e-3, 400);
    creep(&mut w, 20);
    // A fresh world restored from the checkpoint: entity, option and path
    // records, and each cable's state.
    let mut restored = chain(true, 1e-4, 0.0);
    restored.entities.clone_from(&w.entities);
    restored.options = w.options;
    let data = w.path_data(0).to_vec();
    restored.path_data(0).copy_from_slice(&data);
    assert!(restored.import_spool_state(0, &w.export_spool_state(0), true));
    // A corrupt count anywhere is rejected, never a panic.
    let state = w.export_spool_state(0);
    let mut scratch = chain(true, 1e-4, 0.0);
    for i in 0..state.len() {
        let mut bad = state.clone();
        bad[i] = 1e100;
        let _ = scratch.import_spool_state(0, &bad, true);
    }
    creep(&mut w, 50);
    creep(&mut restored, 50);
    assert_eq!(tensions(&mut restored), tensions(&mut w));
    assert_eq!(restored.export_spool_state(0), w.export_spool_state(0));
    for (a, b) in restored.entities.iter().zip(&w.entities) {
        assert_eq!(a[ent::POSITION..ent::ORIENTATION + 4], b[ent::POSITION..ent::ORIENTATION + 4]);
    }
}

#[test]
fn shared_hp5r_slip_vectors_at_both_effective_radii() {
    // Impose travel on the native three-wheel rig and compare actual tensions.
    // Extension sets its absolute load; saturated differences are load-independent.
    let rows = include_str!("../../../../tests/fixtures/kinematics/sheave_transmission.csv");
    for name in ["hp5r lower reel", "hp5r lower reversal", "hp5r top layered reel"] {
        let fields: Vec<_> = rows.lines().map(|line| line.split(',').collect::<Vec<_>>())
            .find(|fields| fields[0] == name).unwrap();
        let torque = fields[1].parse::<f64>().unwrap();
        let radius = fields[2].parse::<f64>().unwrap() / 1000.;
        let half_width = fields[3].parse::<f64>().unwrap() / 1000.;
        let mut rig = chain_at_radius(true, 1e-4, 0., radius, half_width, torque, half_width > 0.);
        let y0 = rig.entities[0][ent::POSITION + 1];
        let mut measured = drive(&mut rig, y0 - 1.2e-3, 2000);
        if name == "hp5r lower reversal" {
            measured = drive(&mut rig, y0 - 0.6e-3, 2000);
        }
        let proximal = fields[8].parse::<f64>().unwrap();
        let first = fields[9].split_whitespace().next().unwrap().parse::<f64>().unwrap();
        let expected = proximal - first;
        for drop in drops(&measured) {
            assert!((drop - expected).abs() < 0.002 * expected.abs(), "{name}: {drop} vs {expected}");
        }
    }
}

/// Build a half-wrapped wheel train with the same route length as each fixture.
#[test]
fn shared_contact_vectors_reproduce_all_native_strand_tensions() {
    let csv = include_str!("../../../../tests/fixtures/kinematics/sheave_transmission.csv");
    for row in csv.lines().skip(1) {
        let f: Vec<_> = row.split(',').collect();
        let number = |s: &str| s.parse::<f64>().unwrap();
        let list = |s: &str| s.split_whitespace().map(number).collect::<Vec<_>>();
        let tau = number(f[1]);
        let radius = number(f[2]) / 1000.;
        let half = number(f[3]) / 1000.;
        let r = radius + half;
        let grips = list(f[6]);
        let n = grips.len();
        let mut target = vec![number(f[8])];
        target.extend(list(f[9]));
        let held = f[0] == "held opposite drops";
        // Start unloaded for take-up. Start uniformly loaded for payout.
        // The interior hold is a specified residual state, set by its span rest lengths.
        let preload = if number(f[5].split_whitespace().next().unwrap()) < 0. {
            2. * target.iter().copied().fold(0., f64::max) + 1.
        } else { 0. };
        let mut entities = vec![fixed(0, [-r, -1., 0.], 0.)];
        let mut links = vec![(ATTACHMENT, true, 0.)];
        let mut spans = Vec::new();
        for (i, grip) in grips.iter().enumerate() {
            let at_top = i % 2 == 0;
            let y = if at_top { 0. } else { -1. };
            entities.push(wheel(i + 1, [2. * i as f64 * r, y, 0.], radius,
                                grip.ln() / PI, 1e-4 * radius * radius, Some(tau)));
            links.push((ROLLING, at_top, PI * r));
        }
        let far_y = if n % 2 == 0 { 0. } else { -1. };
        entities.push(fixed(n + 1, [(2. * n as f64 - 1.) * r, far_y, 0.], 0.));
        links.push((ATTACHMENT, true, 0.));
        for (i, load) in target.iter().enumerate() {
            let x = (2. * i as f64 - 1.) * r;
            let y = if i % 2 == 0 { -1. } else { 0. };
            let initial_load = if held { *load } else { preload };
            spans.push(Seg { a: i, b: i + 1, pa: [x, y, 0.], pb: [x, -1.-y, 0.],
                             rest: 1. / (1. + initial_load / EA) });
        }
        let mut data = path(&links, &spans, EA, 0.);
        data[hdr::HALF_WIDTH] = half;
        let mut w = world(entities, vec![data]);
        w.options[opt::GRAVITY + 1] = 0.;
        w.options[opt::LAYERING] = if half > 0. { 1. } else { 0. };
        // Choose the end displacement by material conservation. This imposes
        // one scalar length; every contact and every strand force is solved.
        let distal_material: f64 = target[1..].iter().map(|t| 1. / (1. + t / EA)).sum();
        let rest_total: f64 = spans.iter().map(|s| s.rest).sum();
        let end_length = (rest_total - distal_material) * (1. + target[0] / EA);
        for k in 1..=600 {
            w.entities[0][ent::POSITION + 1] = -1. - (end_length - 1.) * f64::min(k as f64 / 400., 1.);
            w.step(DT).unwrap();
        }
        let mut carrying = vec![number(f[4])];
        carrying.extend(list(f[7]));
        let mut pull = 0.;
        for (i, expected) in target.iter().enumerate() {
            let actual = tension(&mut w, 0, i);
            pull += carrying[i] * actual;
            assert!((actual - expected).abs() < 0.002, "{} span {i}: {actual} vs {expected}", f[0]);
        }
        assert!((pull - number(f[10])).abs() < 0.002 * carrying.iter().sum::<f64>());
    }
}

/// Compare independently reached branches with one common proximal load, then
/// back off into the holding band. The far endpoint never moves. No target is
/// assigned to any segment force in the solver.
#[test]
fn matched_proximal_loads_keep_distinct_held_branches() {
    // At 2 N the middle wheel is traction limited. At 15 N it is bearing limited.
    let middle_grip = 1.08_f64;
    let build = |torque: f64, preload: f64| {
        let mut rig = chain_at_radius(true, 1e-4, preload, R, HALF, torque, true);
        rig.entities[2][ent::FRICTION] = middle_grip.ln() / PI;
        rig
    };
    for torque in [0.0, TAU] {
        let band = torque / (R + HALF);
        for load in [2.0, 15.0] {
            for sign in [1.0, -1.0] {
                let initial = if sign > 0.0 { 0.0 } else { 2.0 * load + 3.0 };
                let mut rig = build(torque, initial);
                let initial_material = material(&mut rig, 0);
                let initial_y = rig.entities[0][ent::POSITION + 1];
                // The desired hold starts with a sliding branch slightly past
                // the test load. Moving back changes only the proximal length
                // until the first contact reaches its opposite slip edge.
                let retreat = sign * band * 0.5;
                let start_load = load + retreat;
                let mut expected = vec![start_load];
                for grip in [(0.5 * PI).exp(), middle_grip, (0.5 * PI).exp()] {
                    let upstream = *expected.last().unwrap();
                    expected.push((upstream - sign * band).clamp(upstream / grip, upstream * grip));
                }
                // Compatibility at rest, using epsilon = (L - L0) / L.
                let remote_rest: f64 = expected[1..].iter().map(|t| 1.0 - t / EA).sum();
                let first_length = (4.0 * (1.0 - initial / EA) - remote_rest)
                    / (1.0 - start_load / EA);
                let before = drive(&mut rig, initial_y - (first_length - 1.0), 1800);
                let remote_before: Vec<_> = (1..4).map(|i| rest(&mut rig, 0, i)).collect();
                let delta_length = first_length * retreat / (EA - load);
                let held = drive(&mut rig, initial_y - (first_length - 1.0) + delta_length, 200);
                eprintln!(
                    "torque={torque} load={load} approach={sign:+}: sliding-edge drops {:?}; held drops {:?}",
                    drops(&before), drops(&held)
                );
                for (i, (&actual, &target)) in before.iter().zip(&expected).enumerate() {
                    assert!((actual - target).abs() < 5e-4, "span {i}: {actual} vs {target}");
                }
                expected[0] = load;
                for (i, (&actual, &target)) in held.iter().zip(&expected).enumerate() {
                    assert!((actual - target).abs() < 5e-4, "held span {i}: {actual} vs {target}");
                }
                for (i, &prior) in remote_before.iter().enumerate() {
                    assert!((rest(&mut rig, 0, i + 1) - prior).abs() < 1e-10);
                }
                assert!((material(&mut rig, 0) - initial_material).abs() < 1e-10);

                if torque > 0.0 {
                    // A fresh world resumes the interior hold across another
                    // small load perturbation, preserving the distinct branches.
                    let mut resumed = build(torque, initial);
                    resumed.entities.clone_from(&rig.entities);
                    resumed.options = rig.options;
                    resumed.path_data(0).copy_from_slice(rig.path_data(0));
                    assert!(resumed.import_spool_state(0, &rig.export_spool_state(0), true));
                    let held_length = first_length - delta_length;
                    let next_load = load - retreat / 2.0;
                    let next_y = rig.entities[0][ent::POSITION + 1] + held_length * (load - next_load) / (EA - next_load);
                    let uninterrupted = drive(&mut rig, next_y, 200);
                    assert_eq!(uninterrupted, drive(&mut resumed, next_y, 200));
                    assert_eq!(resumed.export_spool_state(0), rig.export_spool_state(0));
                    assert!((uninterrupted[0] - next_load).abs() < 5e-4);
                    assert_eq!(uninterrupted[1..], held[1..]);
                }
            }
        }
    }
}
