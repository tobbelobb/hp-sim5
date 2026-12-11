//! EX7 position-mode bound (M4/M6): how far motor friction and cogging push a
//! position-mode rotor off the angle it was commanded to.
//!
//! The bench is one motor spool (HP3/HP4/HP5 catalog motor: inertia 5e-5
//! kg·m², 50 pole pairs, damping 0.011 N·m·s) paying a 1 m line to a hanging
//! mass, so the cable load is a set torque at any speed. Every case runs twice,
//! with and without the passive losses (Coulomb, Stribeck, cogging, windage),
//! and the difference of the rotor angles is the disturbance's error. The
//! analytic bound is the disturbance torque over the drive's local stiffness,
//! limited by the drive's remaining authority (`bound`).
//!
//! `cargo test --release --test position_mode_bound -- --ignored --nocapture`
//! runs the full sweep and prints one JSON record per case.
mod common;
use common::*;

const R: f64 = 0.03;
const HYBRID: f64 = 3.0;
const DT: f64 = 0.002;
const INERTIA: f64 = 5e-5;
const DAMPING: f64 = 0.011;
const POLES: f64 = 50.0;
/// Axial stiffness EA of the HP4 line (`M666 S20000`), N.
const EA: f64 = 2e4;
/// Gravity ramps in over `LOAD` steps, so the load never steps onto the
/// rotor; the rotor then settles until `SETTLE`.
const LOAD: usize = 500;
const SETTLE: usize = 1500;
const MOVE: usize = 1000;
const HOLD: usize = 1500;
/// The move's spool acceleration, rad/s²: 1 m/s² of line on the 30 mm spool,
/// as firmware acceleration limits keep motion free of speed steps.
const ACCEL: f64 = 1.0 / R;
/// How far the moving error may exceed the static bound (see the sweep).
const DYNAMIC: f64 = 2.0;

/// Passive rotor losses in N·m (windage in N·m·s²).
#[derive(Clone, Copy, Debug)]
struct Losses {
    coulomb: f64,
    stiction: f64,
    stribeck: f64,
    cogging: f64,
    windage: f64,
}
impl Losses {
    const NONE: Losses = Losses { coulomb: 0.0, stiction: 0.0, stribeck: 1.0, cogging: 0.0, windage: 0.0 };
    /// The simulator's fallbacks for a 1 N·m motor, with the stress-test
    /// scales of `imperfect_machine.py` (`--friction-scale`, `--stiction-speed`,
    /// `--cogging-scale`). The losses stay put when the holding torque changes:
    /// a stronger servo does not have a rougher bearing.
    fn scaled(friction: f64, cogging: f64, stribeck: f64) -> Losses {
        Losses { coulomb: 0.002 * friction, stiction: 0.003 * friction, stribeck, cogging: 0.01 * cogging, windage: DAMPING * 1e-3 }
    }
    /// The largest loss torque at spool speed `w` (rad/s): breakaway at rest.
    fn peak(&self, w: f64) -> f64 {
        self.coulomb + self.stiction + self.cogging + self.windage * w * w
    }
}

#[derive(Clone, Copy, Debug)]
struct Case {
    closed: bool,
    /// Holding torque τ_h, N·m. Closed-loop stiffness is τ_h·p.
    holding: f64,
    /// Cable load on the spool, N·m (the hanging weight times R).
    load: f64,
    /// Spool speed while moving, rad/s; positive lifts the load.
    speed: f64,
}

fn bench(case: Case, losses: Losses) -> PhysicsWorld {
    let mut s = wheel(0, [0.0; 3], R, 0.0, INERTIA, None);
    s[ent::COMPONENTS] += f64::from(comp::MOTOR);
    s[ent::HOLDING_TORQUE] = case.holding;
    s[ent::POLE_PAIRS] = POLES;
    s[ent::MOTOR_DAMPING] = DAMPING;
    s[ent::MAX_SPEED] = 600.0;
    s[ent::CLOSED_LOOP] = f64::from(case.closed);
    let l = losses;
    s[ent::WINDAGE..=ent::COGGING_PERIODS].copy_from_slice(&[l.windage, l.coulomb, l.stiction, l.stribeck, l.cogging, POLES]);
    let m = mass(1, [R, -1.0, 0.0], load_mass(case));
    let segs = [Seg { a: 0, b: 1, rest: 1.0, pa: [R, 0.0, 0.0], pb: [R, -1.0, 0.0] }];
    let links = [(HYBRID, false, 2.0), (ATTACHMENT, false, 0.0)];
    world(vec![s, m], vec![path(&links, &segs, EA, 10.0)])
}

fn load_mass(case: Case) -> f64 {
    case.load / (R * G)
}

/// Commanded spool speed `i` steps into the move: an acceleration-limited
/// trapezoid that stops at the end of the move.
fn profile(case: Case, i: usize) -> f64 {
    let t = (i as f64 + 0.5) * DT;
    let end = MOVE as f64 * DT;
    case.speed.abs().min(ACCEL * t).min(ACCEL * (end - t)).max(0.0) * case.speed.signum()
}

struct Trace {
    /// Rotor (encoder) angle each step, rad.
    angle: Vec<f64>,
    /// Commanded angle each step, rad.
    target: Vec<f64>,
    /// Largest |drive torque| over the run, N·m.
    peak_drive: f64,
    /// Load height change over the move, m (positive: lifted).
    lift: f64,
}

/// Settle on the load, move at the case's speed, then hold.
fn run(case: Case, losses: Losses) -> Trace {
    let mut w = bench(case, losses);
    let (mut angle, mut target) = (Vec::new(), Vec::new());
    let mut peak_drive: f64 = 0.0;
    let mut start = 0.0;
    w.options[opt::GRAVITY + 1] = 0.0;
    for i in 0..SETTLE + MOVE + HOLD {
        if i < LOAD {
            let x = (i + 1) as f64 / LOAD as f64;
            w.options[opt::GRAVITY + 1] = -G * x * x * (3.0 - 2.0 * x);
        }
        if i == SETTLE {
            start = y(&w, 1);
        }
        if (SETTLE..SETTLE + MOVE).contains(&i) {
            w.entities[0][ent::COMMANDED_ANGLE] += profile(case, i - SETTLE) * DT;
        }
        w.step(DT).unwrap();
        let e = w.entities[0];
        angle.push(e[ent::ENCODER_ANGLE]);
        target.push(e[ent::COMMANDED_ANGLE]);
        peak_drive = peak_drive.max(e[ent::DRIVE_TORQUE].abs());
    }
    Trace { angle, target, peak_drive, lift: y(&w, 1) - start }
}

/// The disturbance's error predicted from torque balance, rad. `None` where
/// the drive lacks the authority to hold the load and the losses together.
///
/// Closed loop: a PID of stiffness k_p = τ_h·p, critically damped on the
/// rotor, so its dynamic stiffness is at least k_p at any frequency. Its
/// integrator removes the load. The losses move the rotor at most
/// τ_d/k_p until the drive saturates at |τ_load| + τ_d > τ_h.
///
/// Open loop: the detent −τ_h·sin(p·Δθ) holds the load plus the back-EMF
/// damper at the angle asin(τ_net/τ_h)/p. The losses move that equilibrium by
/// the difference of the arcsines; past τ_h the rotor skips a detent. The
/// simulator averages the detent over the step's electrical sweep, which lowers
/// its peak by the sinc of half that sweep (0.99 at 5 rad/s, 2 ms).
fn bound(case: Case, losses: Losses, moving: bool) -> Option<f64> {
    let w = if moving { case.speed.abs() } else { 0.0 };
    let tau_d = losses.peak(w);
    // Accelerating the rotor and the load takes torque from the drive too.
    let inertial = if moving { (INERTIA + load_mass(case) * R * R) * ACCEL } else { 0.0 };
    if case.closed {
        (case.load.abs() + inertial + tau_d <= case.holding).then(|| tau_d / (case.holding * POLES))
    } else {
        let half = 0.5 * POLES * w * DT;
        let holding = case.holding * if half > 0.0 { half.sin() / half } else { 1.0 };
        // The back-EMF damper adds to the load when lifting. Lowering, it
        // relieves the load only at speed, not while the move brakes to a stop.
        let net = case.load.abs() + inertial + if case.speed > 0.0 { DAMPING * w } else { 0.0 };
        (net + tau_d <= holding).then(|| (((net + tau_d) / holding).asin() - (net / holding).asin()) / POLES)
    }
}

struct Outcome {
    /// Largest |disturbance error| while moving and holding, rad.
    moving: f64,
    /// Largest |disturbance error| over the final second of the hold, rad.
    held: f64,
    /// Final rotor error to the command with the losses, rad.
    final_error: f64,
    /// The same without the losses, rad.
    base_final_error: f64,
    peak_drive: f64,
    lift: f64,
}

fn measure(case: Case, losses: Losses) -> Outcome {
    let with = run(case, losses);
    let without = run(case, Losses::NONE);
    let d: Vec<f64> = with.angle.iter().zip(&without.angle).map(|(a, b)| (a - b).abs()).collect();
    let max = |r: std::ops::Range<usize>| d[r].iter().cloned().fold(0.0, f64::max);
    let n = d.len();
    Outcome {
        moving: max(SETTLE..n),
        held: max(n - 500..n),
        final_error: with.angle[n - 1] - with.target[n - 1],
        base_final_error: without.angle[n - 1] - without.target[n - 1],
        peak_drive: with.peak_drive,
        lift: with.lift,
    }
}

fn mm(angle: f64) -> f64 {
    1e3 * R * angle
}

#[test]
fn positive_speed_lifts_the_load() {
    let case = Case { closed: true, holding: 1.0, load: 0.3, speed: 2.0 };
    let t = run(case, Losses::NONE);
    let travel: f64 = (0..MOVE).map(|i| profile(case, i) * DT).sum();
    assert!((t.lift - R * travel).abs() < 1e-3, "{} != {}", t.lift, R * travel);
}

/// Inside the drive's authority, the losses move a held rotor no further than
/// the torque-balance bound, open and closed loop, after lifting and after
/// lowering, at the catalog losses and at the approved stress scales (×4
/// friction with a 0.25 rad/s Stribeck speed, ×2 cogging). While moving,
/// cogging at p·ω shakes the rotor, line and load, and the error reaches up to
/// `DYNAMIC` times the static bound (1.93 in the sweep).
#[test]
fn losses_stay_within_the_torque_balance_bound() {
    for closed in [false, true] {
        for (friction, cogging, stribeck) in [(1.0, 1.0, 1.0), (4.0, 2.0, 0.25)] {
            let losses = Losses::scaled(friction, cogging, stribeck);
            for load in [0.1, 0.6] {
                for speed in [-5.0, 0.5, 5.0] {
                    let case = Case { closed, holding: 1.0, load, speed };
                    let o = measure(case, losses);
                    let b = bound(case, losses, true).expect("inside authority");
                    assert!(o.moving <= DYNAMIC * b, "{case:?} ×{friction}/×{cogging}: {} > {} mm", mm(o.moving), mm(b));
                    let held = bound(case, losses, false).expect("inside authority");
                    assert!(o.held <= held, "{case:?} ×{friction}/×{cogging}: held {} > {} mm", mm(o.held), mm(held));
                }
            }
        }
    }
}

/// Past its authority the open-loop rotor skips detents (whole electrical
/// cycles, 2π/p rad = 3.77 mm of line on a 30 mm spool), while the servo
/// yields and returns to its command, within its friction bound. It cannot
/// return where the load and the breakaway friction together exceed its
/// holding torque: it stays where it yielded for as long as the load lasts.
#[test]
fn saturation_skips_open_loop_detents_and_strands_a_servo_only_past_breakaway() {
    let losses = Losses::scaled(4.0, 2.0, 0.25);
    let open = Case { closed: false, holding: 1.0, load: 0.95, speed: 5.0 };
    assert!(bound(open, losses, true).is_none());
    let o = measure(open, losses);
    let cycle = 2.0 * PI / POLES;
    assert!(o.held > 0.9 * cycle, "open loop held {} mm", mm(o.held));
    let closed = Case { closed: true, ..open };
    let o = measure(closed, losses);
    let held = losses.peak(0.0) / (closed.holding * POLES);
    assert!(o.final_error.abs() <= held, "closed loop ends {} mm off, bound {} mm", mm(o.final_error), mm(held));
    // 0.95 N·m of load plus 0.10 N·m of breakaway and cogging (×10 losses)
    // against 1 N·m: the servo cannot lift the load back.
    let stuck = Losses::scaled(10.0, 5.0, 0.25);
    let o = measure(closed, stuck);
    assert!(o.final_error.abs() > 10.0 * cycle, "stranded servo ends {} mm off", mm(o.final_error));
}

/// The full sweep for the EX7 envelope; one JSON record per case.
#[test]
#[ignore]
fn sweep() {
    let sets = [("catalog", 1.0, 1.0, 1.0), ("stress", 4.0, 2.0, 0.25), ("10x", 10.0, 5.0, 0.25)];
    for closed in [false, true] {
        for holding in [0.5, 1.0, 2.0] {
            for &(name, friction, cogging, stribeck) in &sets {
                let losses = Losses::scaled(friction, cogging, stribeck);
                for fraction in [0.1, 0.3, 0.6, 0.9, 0.95] {
                    for speed in [-10.0, -5.0, -2.0, -0.5, -0.1, 0.1, 0.5, 2.0, 5.0, 10.0] {
                        let case = Case { closed, holding, load: fraction * holding, speed };
                        let o = measure(case, losses);
                        let fmt = |b: Option<f64>| b.map_or("null".to_string(), |b| format!("{b:.6e}"));
                        println!(
                            "{{\"closed\":{closed},\"holding\":{holding},\"losses\":\"{name}\",\"load_fraction\":{fraction},\"speed\":{speed},\
                             \"moving\":{:.6e},\"held\":{:.6e},\"final_error\":{:.6e},\"base_final_error\":{:.6e},\"bound_moving\":{},\"bound_held\":{},\
                             \"peak_drive\":{:.6},\"lift\":{:.6},\"tau_d_rest\":{:.6}}}",
                            o.moving,
                            o.held,
                            o.final_error,
                            o.base_final_error,
                            fmt(bound(case, losses, true)),
                            fmt(bound(case, losses, false)),
                            o.peak_drive,
                            o.lift,
                            losses.peak(0.0),
                        );
                    }
                }
            }
        }
    }
}
