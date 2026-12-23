//! Where lines bend over and round what is printed.
mod common;
use common::*;
use hp_sim5_cable_solver::engine::{Block, CELL, OBSERVED};

const RADIUS: f64 = 0.00078;
const BED: Block = Block { low: [-0.5, -0.5], high: [0.5, 0.5], top: RADIUS };
type P = [f64; 3];

fn minus(a: P, b: P) -> P {
    [0, 1, 2].map(|k| a[k] - b[k])
}
fn size(a: P) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn mix(a: P, b: P, t: f64) -> P {
    [0, 1, 2].map(|k| a[k] + t * (b[k] - a[k]))
}

/// A line between two points that the test moves, over a print.
struct Line {
    w: PhysicsWorld,
    ends: [P; 2],
    /// Heights of the 1 mm cells within 0.4 m of the middle.
    print: Vec<f64>,
}
impl Line {
    fn height(&self, x: f64, y: f64) -> f64 {
        let [i, j] = [x, y].map(|v| (v / CELL).floor() + 400.0);
        if (0.0..800.0).contains(&i) && (0.0..800.0).contains(&j) { self.print[i as usize * 800 + j as usize] } else { 0.0 }
    }
    fn new(a: P, b: P) -> Self {
        let rest = size(minus(a, b));
        let line = path(&[(ATTACHMENT, false, 0.0); 2], &[Seg { a: 0, b: 1, rest, pa: a, pb: b }], 20000.0, 0.0);
        let mut w = world(vec![fixed(0, a, 0.0), mass(1, b, 1.0)], vec![line]);
        w.show_line_contact(Some(BED), 0.45);
        Self { w, ends: [a, b], print: vec![0.0; 800 * 800] }
    }
    fn raise(&mut self, inside: impl Fn(f64, f64) -> f64) {
        let mut cells = Vec::new();
        for (n, height) in self.print.iter_mut().enumerate() {
            let [i, j] = [n / 800, n % 800].map(|k| k as f64 - 400.0);
            let top = inside((i + 0.5) * CELL, (j + 0.5) * CELL);
            if top > *height {
                *height = top;
                cells.extend([i, j, top]);
            }
        }
        self.w.raise_shown_print(&cells);
    }
    /// The line as it is shown, with its ends moved there in small steps.
    fn go(&mut self, a: P, b: P) -> Vec<P> {
        let from = self.ends;
        let steps = (size(minus(a, from[0])).max(size(minus(b, from[1]))) / 0.002).ceil().max(1.0) as usize;
        let mut line = Vec::new();
        for i in 1..=steps {
            let t = i as f64 / steps as f64;
            line = self.put(mix(from[0], a, t), mix(from[1], b, t));
        }
        line
    }
    fn put(&mut self, a: P, b: P) -> Vec<P> {
        self.ends = [a, b];
        let segment = HEADER + 2 * LINK;
        for (at, p) in [(seg::POINT_A, a), (seg::POINT_B, b)] {
            self.w.path_data(0)[segment + at..segment + at + 3].copy_from_slice(&p);
        }
        let bends = self.w.line_bends();
        let mut line = vec![a];
        line.extend(bends.chunks(OBSERVED).map(|c| [c[2], c[3], c[4]]));
        line.push(b);
        line
    }
    /// How deep a line goes into the print, by the shortest way out: up, or
    /// level in one of 16 directions.
    fn depth(&self, line: &[P]) -> f64 {
        let height = |x, y| self.height(x, y);
        let mut deepest: f64 = 0.0;
        for leg in line.windows(2) {
            let n = (size(minus(leg[1], leg[0])) / (0.25 * CELL)).ceil() as usize;
            for i in 0..=n {
                let p = mix(leg[0], leg[1], i as f64 / n.max(1) as f64);
                let top = height(p[0], p[1]);
                if top == 0.0 {
                    continue;
                }
                let mut depth = top + RADIUS - p[2];
                for d in 0..16 {
                    let (sin, cos) = (f64::from(d) * PI / 8.0).sin_cos();
                    let mut s = 0.0;
                    while s < depth && height(p[0] + s * cos, p[1] + s * sin) + RADIUS > p[2] {
                        s += 0.1 * CELL;
                    }
                    depth = depth.min(s);
                }
                deepest = deepest.max(depth);
            }
        }
        deepest
    }
}

#[test]
fn a_line_bends_over_the_far_edge_of_a_wide_print() {
    let mut line = Line::new([-0.1, 0.0, 0.06], [0.9, 0.0, -0.1]);
    line.raise(|x, y| if x.abs() < 0.3 && y.abs() < 0.2 { 0.03 } else { 0.0 });
    let shown = line.put(line.ends[0], line.ends[1]);
    // Down to the print's edge, on to the bed's edge, and down to the winch.
    assert_eq!(shown.len(), 4, "{shown:?}");
    assert!(size(minus(shown[1], [0.3, 0.0, 0.03 + RADIUS])) < 1e-6, "{shown:?}");
    assert!(size(minus(shown[2], [0.5, 0.0, RADIUS])) < 1e-6, "{shown:?}");
    // The solver knows nothing of it.
    assert!(line.w.line_contacts().is_empty());
    // It sticks to the edge until it is pulled sideways hard enough, and lets go
    // when it is lifted.
    let near = line.go([-0.1, 0.01, 0.06], [0.9, 0.0, -0.1]);
    assert_eq!(near[1], shown[1]);
    let far = line.go([-0.1, 0.19, 0.06], [0.9, 0.1, -0.1]);
    assert!(far[1][1] > 0.02 && (far[1][0] - 0.3).abs() < 1e-6 && (far[1][2] - 0.03 - RADIUS).abs() < 1e-6, "{far:?}");
    assert!(line.depth(&far[..3]) < CELL);
    let up = line.go([-0.1, 0.0, 0.3], [0.9, 0.0, 0.1]);
    assert_eq!(up.len(), 2);
}

#[test]
fn a_line_goes_round_a_tower_on_the_side_it_came_from() {
    let mut line = Line::new([-0.3, -0.1, 0.05], [0.3, -0.1, 0.05]);
    line.raise(|x, y| if x.hypot(y) < 0.03 { 0.2 } else { 0.0 });
    assert_eq!(line.put(line.ends[0], line.ends[1]).len(), 2);
    let round = line.go([-0.3, 0.1, 0.05], [0.3, 0.1, 0.05]);
    assert!(round.len() >= 4 && round.len() < 9, "{round:?}");
    for p in &round[1..round.len() - 1] {
        assert!((p[0].hypot(p[1]) - 0.03).abs() < 1.5 * CELL && p[1] < 0.0 && (p[2] - 0.05).abs() < 1e-6, "{p:?}");
    }
    assert!(line.depth(&round) < CELL);
    // The other way round it can only get by going back.
    let back = line.go([-0.3, -0.1, 0.05], [0.3, -0.1, 0.05]);
    assert_eq!(back.len(), 2);
    line.go([-0.3, -0.1, 0.3], [0.3, -0.1, 0.3]);
    line.go([-0.3, 0.1, 0.3], [0.3, 0.1, 0.3]);
    line.go([-0.3, 0.1, 0.05], [0.3, 0.1, 0.05]);
    let other = line.go([-0.3, -0.1, 0.05], [0.3, -0.1, 0.05]);
    assert!(other[1][1] > 0.0);
    // Pulled up hard enough it slides over the top and is free.
    assert_eq!(line.go([-0.3, -0.1, 0.45], [0.3, -0.1, 0.45]).len(), 2);
}

#[test]
fn a_print_that_grows_lifts_the_line_above_it() {
    let mut line = Line::new([-0.4, 0.0, 0.01], [0.4, 0.0, 0.01]);
    for layer in 1..60 {
        let top = f64::from(layer) * 0.0003;
        line.raise(|x, y| if x.abs() < 0.1 && y.abs() < 0.1 { top } else { 0.0 });
        let shown = line.put(line.ends[0], line.ends[1]);
        let lift = top + RADIUS - 0.01;
        if lift > 0.0015 {
            assert!(shown.len() >= 4, "{layer} {shown:?}");
            assert!(shown[1..shown.len() - 1].iter().all(|p| (p[2] - top - RADIUS).abs() < 0.0004), "{shown:?}");
        } else if lift < 0.0 {
            assert_eq!(shown.len(), 2);
        }
        assert!(line.depth(&shown) < CELL);
    }
}

#[test]
fn lines_stay_out_of_any_print() {
    let mut seed = 7_u64;
    let mut random = move |low: f64, high: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        low + (high - low) * (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let (mut touched, mut most, mut deep) = (0, 0, 0);
    let (mut total, mut back) = (0, 0);
    for _ in 0..40 {
        let shapes: Vec<_> = (0..6)
            .map(|_| (random(-0.15, 0.15), random(-0.15, 0.15), random(0.005, 0.06), random(0.005, 0.08), random(-0.1, 0.1), random(0.0, 1.0)))
            .collect();
        // Only outside the bed can they be below its top.
        let end = |random: &mut dyn FnMut(f64, f64) -> f64, side: f64| {
            let x = random(0.22, 0.6);
            [side * x, random(-0.3, 0.3), random(if x < 0.5 { 0.002 } else { -0.02 }, 0.12)]
        };
        // Start above it all.
        let mut line = Line::new([-0.3, 0.0, 0.3], [0.3, 0.0, 0.3]);
        line.raise(|x, y| {
            shapes.iter().fold(0.0, |top, &(cx, cy, r, h, slope, kind)| {
                let (x, y) = (x - cx, y - cy);
                // Rings, some of them open on one side, rounds and boxes
                let inside = if kind < 0.3 {
                    (x.hypot(y) - r).abs() < 0.004 && (kind < 0.15 || x < 0.5 * r)
                } else if kind < 0.6 {
                    x.hypot(y) < r
                } else {
                    x.abs() < r && y.abs() < 0.5 * r
                };
                if inside { top.max(h + slope * x) } else { top }
            })
        });
        for _ in 0..25 {
            let goal = [end(&mut random, -1.0), end(&mut random, 1.0)];
            let shown = line.go(goal[0], goal[1]);
            let depth = line.depth(&shown);
            touched += usize::from(shown.len() > 2);
            most = most.max(shown.len());
            deep += usize::from(depth > 2.0 * CELL);
            // Friction seldom holds a tight line so that it doubles back.
            back += usize::from(shown.windows(3).any(|p| {
                let (before, after) = (minus(p[1], p[0]), minus(p[2], p[1]));
                (0..3).map(|k| before[k] * after[k]).sum::<f64>() < -0.5 * size(before) * size(after)
            }));
            total += 1;
        }
    }
    println!("{touched} of {total} touch, at most {} bends, {deep} deep, {back} double back", most - 2);
    assert!(touched > total / 3);
    assert!(deep == 0 && back == 0, "{deep} {back}");
}

#[test]
fn stray_cells_are_left_out() {
    let mut line = Line::new([-0.3, 0.0, 0.05], [0.3, 0.0, 0.05]);
    line.raise(|x, y| if x.abs() < 0.01 && y.abs() < 0.1 { 0.06 } else { 0.0 });
    for cell in [[2097120.0, 2097120.0, 0.1], [-1e30, 0.0, 0.1], [0.0, f64::NAN, 0.1], [0.0, 0.0, f64::NAN], [0.0, 0.0, f64::INFINITY]] {
        line.w.raise_shown_print(&cell);
    }
    let shown = line.go([-0.3, 0.0, 0.05], [0.3, 0.0, 0.05]);
    let highest = shown.iter().map(|p| p[2]).fold(0.0, f64::max);
    assert!((highest - 0.06 - RADIUS).abs() < 1e-6, "{highest}");
}

#[test]
fn a_line_from_inside_a_ring_goes_over_its_wall() {
    for radius in [0.02, 0.05, 0.1] {
        for turn in 0..24 {
            let (sin, cos) = (f64::from(turn) * PI / 12.0 + 0.01).sin_cos();
            let (a, b) = ([0.0, 0.0, 0.05], [0.35 * cos, 0.35 * sin, 0.05]);
            let mut line = Line::new([0.0, 0.0, 0.3], [0.35 * cos, 0.35 * sin, 0.3]);
            line.raise(|x, y| if (x.hypot(y) - radius).abs() < 0.005 { 0.25 } else { 0.0 });
            // Laid there at once, so that the line has not come from above.
            let shown = line.put(a, b);
            assert!(line.depth(&shown) < 1e-3, "{radius} {turn}: {shown:?}");
            let highest = shown.iter().map(|p| p[2]).fold(0.0, f64::max);
            assert!((highest - 0.25 - RADIUS).abs() < 1e-6 && shown.len() < 10, "{radius} {turn}: {shown:?}");
        }
    }
}

#[test]
fn a_bend_does_not_slide_into_a_print_that_widens_below() {
    let mut seed = 3_u64;
    let mut random = move |low: f64, high: f64| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        low + (high - low) * (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let (mut touched, mut sunk) = (0, 0);
    for _ in 0..12 {
        let mut line = Line::new([-0.3, 0.0, 0.3], [0.3, 0.0, 0.3]);
        let domes: Vec<_> = (0..4).map(|_| (random(-0.12, 0.12), random(-0.12, 0.12), random(0.03, 0.1))).collect();
        line.raise(|x, y| domes.iter().fold(0.0, |top, &(cx, cy, r)| top.max((r * r - (x - cx).powi(2) - (y - cy).powi(2)).max(0.0).sqrt())));
        for _ in 0..60 {
            let from = line.ends;
            let goal = [-1.0, 1.0].map(|side| [side * random(0.22, 0.5), random(-0.3, 0.3), random(0.002, 0.12)]);
            // As fast as a line moves between two pictures.
            let steps = (size(minus(goal[0], from[0])).max(size(minus(goal[1], from[1]))) / 0.006).ceil();
            for i in 1..=steps as usize {
                let t = i as f64 / steps;
                let shown = line.put(mix(from[0], goal[0], t), mix(from[1], goal[1], t));
                touched += usize::from(shown.len() > 2);
                let bends = &shown[1..shown.len() - 1];
                sunk += usize::from(bends.iter().any(|p| line.height(p[0], p[1]) + RADIUS > p[2] + 1.5 * CELL));
            }
        }
    }
    assert!(touched > 10000 && sunk == 0, "{sunk} of {touched}");
}

#[test]
fn a_line_that_cannot_dip_below_the_bed_touches_only_the_print() {
    // Level across the whole bed, lower than a line that lies on it.
    let low = 0.5 * RADIUS;
    const HALF: f64 = 0.0005;
    const WHEEL: f64 = 0.02;
    let across = |anchor: f64, kind: f64, held: f64| {
        let (a, b) = ([-0.7, 0.0, low], [0.7, 0.0, low]);
        let mut line = path(&[(kind, false, 0.0), (ATTACHMENT, false, 0.0)], &[Seg { a: 0, b: 1, rest: 1.4, pa: a, pb: b }], 20000.0, 0.0);
        line[hdr::HALF_WIDTH] = HALF;
        let mut guide = pulley(0, [a[0], a[1], anchor], WHEEL, 0.0, 0.0);
        // Hosts give fixed parts a velocity and a mass that stands for none.
        guide[ent::COMPONENTS] += f64::from(comp::VEL | comp::MASS);
        guide[ent::MASS] = -1.0;
        guide[ent::HAS_POSITION] = 1.0;
        let mut end = fixed(1, b, 0.0);
        end[ent::PARENT] = 2.0;
        end[ent::BED_RADIUS] = held;
        let mut w = world(vec![guide, end, mass(2, [0.7, 0.0, 0.1], 1.0)], vec![line]);
        if kind == ATTACHMENT {
            w.path_data(0)[HEADER + 2 * LINK + seg::POINT_A + 2] = anchor;
        }
        w.show_line_contact(Some(BED), 0.45);
        w.set_line_contact(Some(BED), 0.45);
        w
    };
    let count = |mut w: PhysicsWorld| {
        let lines = w.bed_lines();
        w.set_line_contact(None, 0.45);
        assert_eq!(lines, usize::from(!w.line_bends().is_empty()));
        lines
    };
    // Straight between ends above the surface, it is above it all the way.
    assert_eq!(count(across(low, ATTACHMENT, 0.004)), 0);
    assert_eq!(count(across(WHEEL + 1.1 * HALF, ROLLING, 0.004)), 0);
    // It can dip if its anchor is lower, or if nothing holds up the other end.
    assert_eq!(count(across(-low, ATTACHMENT, 0.004)), 1);
    assert_eq!(count(across(low, ATTACHMENT, 0.0)), 1);
    // The line on a wheel is outside its rim, and further out on a spool as that fills.
    assert_eq!(count(across(WHEEL + 0.9 * HALF, ROLLING, 0.004)), 1);
    assert_eq!(count(across(0.1, f64::from(link_kind::HYBRID), 0.004)), 1);
    // So a moving wheel is held up when its probe reaches out to the line.
    let carried = |probe: f64| {
        let (a, b) = ([-0.7, 0.0, 0.05], [0.7, 0.0, 0.05]);
        let mut line = path(&[(ATTACHMENT, false, 0.0), (ROLLING, false, 0.0)], &[Seg { a: 0, b: 1, rest: 1.4, pa: a, pb: b }], 20000.0, 0.0);
        line[hdr::HALF_WIDTH] = HALF;
        let mut wheel = pulley(1, b, WHEEL, 0.0, 0.0);
        wheel[ent::PARENT] = 2.0;
        wheel[ent::BED_RADIUS] = probe;
        let mut w = world(vec![fixed(0, a, 0.0), wheel, mass(2, [0.7, 0.0, 0.1], 1.0)], vec![line]);
        w.set_line_contact(Some(BED), 0.45);
        w.bed_lines()
    };
    assert_eq!((carried(WHEEL), carried(WHEEL + 1.1 * HALF)), (1, 0));
    // What is printed is in its way all the same.
    let mut w = across(low, ATTACHMENT, 0.004);
    w.set_line_contact(None, 0.45);
    assert!(w.line_bends().is_empty());
    let post: Vec<f64> = (-5..5).flat_map(|i| (-60..60).flat_map(move |j| [f64::from(i), f64::from(j), 0.01])).collect();
    w.raise_shown_print(&post);
    let bends: Vec<_> = w.line_bends().chunks(OBSERVED).map(|c| c[4]).collect();
    assert!(!bends.is_empty() && bends.iter().all(|z| (z - 0.01 - RADIUS).abs() < 1e-9), "{bends:?}");
    w.clear_shown_print();
    assert!(w.line_bends().is_empty());
}
