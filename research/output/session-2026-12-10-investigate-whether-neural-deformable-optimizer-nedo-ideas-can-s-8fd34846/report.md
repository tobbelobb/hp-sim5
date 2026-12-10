# Can NeDO ideas accelerate hp-sim5 without changing physics?

**Short answer.** Yes for the workloads where Gauss-Seidel (GS) convergence is the
bottleneck, and the winning idea is a plain direct solve, not a learned optimizer.
Solving all cable rows together with a small dense Newton/Schur system (2–3 passes per
step) gives **2.7× (HP3), 2.2× (HP4), 2.8× (HP5)** lower native physics time per step on
real autocalibration workloads (20 GS iterations, closed loop), and 1.64× on interactive
HP4 (10 iterations). On HP3 and HP5 at their default **1** iteration, the coupled solve is
~8% *slower* (but 10³–10⁴× more accurate); there is nothing to win in speed there.
The 2× research target is met on autocal-style runs and not on default interactive HP3/HP5.
It is a numerical-method option, default off; no physics, material parameter or timestep
semantics changed. Known limitation: at taut/slack transitions with a very heavy
effector it can land on a different valid solution than GS (see Limitations).

Sources: NeDO (https://zhoujingyu.com/nedo/, https://github.com/zhojyu/nedo,
https://github.com/newton-physics/newton-neural/pull/8). Only the project summary was
read; the code was not run.

## Where time goes (native Rust, replay of recorded runs, µs/step)

| | total Rust | GS iterations | attachments | pre/post sync | rows build | transport |
|---|---|---|---|---|---|---|
| HP3 (1 it) | 19.7 | 3.2 (17%) | 8.1 | 3.2 | 1.7 | 1.3 |
| HP4 (10 it) | 112.7 | 52 (47%) | 25.7 | 10.3 + 8.3 | 4.9 | 4.6 |
| HP5 (1 it) | 26.2 | 5.0 (19%) | 10.5 | 4.0 | 2.0 | 1.7 |

JS/bridge adds 6–9 µs/step outside Rust (HP3 ~29 end-to-end, HP4 ~120, HP5 ~37.7). So
convergence limits speed only for HP4 and for any run with ~20 iterations (autocal uses
20 for all three machines). HP3/HP5 at 1 iteration are cheap but badly unconverged
(single-step error vs converged truth: HP3 14 µm rms / 102 mN tension, HP5 47 µm / 284 mN,
HP4 at 10 it 0.19 µm / 1.8 mN). GS converges linearly at ≈0.55–0.7 per sweep.

## What was tried

| idea | result |
|---|---|
| Over-relaxation (SOR ω 1.3/1.5/1.7), HP4 | worse: error 1.0→1.3→3.9→12 µm. Negative. |
| Warm start from previous λ | no measurable gain. Negative. |
| Adaptive iteration budget (stop at tolerance) | ~1.2× on HP4 at equal accuracy. Modest. |
| Reverse sweep order | same accuracy; used to measure the noise floor (below). |
| **Coupled Newton/Schur with active set** | main result (below). |
| Learned optimizer (NeDO-like) | not built; cost model says it cannot win (below). |

### Coupled solve

All rows are linearised together: sparse per-row gradients over entity translation and
rotation slots, a separate damping-displacement gradient (the damping term's gradient
differs from the constraint's because rotation of spools is counted in its displacement;
an early version that ignored this converged linearly to the wrong point), the dense
R×R matrix `Kc + γ·Kd + α` (R ≈ 9–12) solved with pivoted LU, and the one-sided
(λ ≤ 0) condition by active set. Convergence is judged on the exact residual, with
fallback to the production sweeps. Torque-limit yield is handled by marking and
re-solving. ~2–2.5 passes/step; one pass ≈ 7 µs on HP4. Enabled through options slot 19 /
`coupledSolveTolerance` (m, 0 = GS).

### End-to-end timing (Node headless harness, PGO native addons, physics ms/step, 2 rounds × 3 repeats, mean)

| workload | baseline GS (HEAD) | candidate GS | coupled (1e-7 m) | speedup vs baseline |
|---|---|---|---|---|
| HP3 interactive (1 it) | 27.6 | 25.9 | 30.0 | 0.92× |
| HP3 autocal (20 it) | 81.8 | 83.1 | 30.1 | **2.71×** |
| HP4 interactive (10 it) | 114.8 | 107.1 | 70.0 | **1.64×** |
| HP4 autocal (20 it) | 148.2 | 144.1 | 67.6 | **2.19×** |
| HP5 interactive (1 it) | 34.1 | 31.7 | 36.8 | 0.93× |
| HP5 autocal (20 it) | 107.7 | 108.3 | 39.0 | **2.77×** |

(Unit: µs/step; `evidence/end_to_end_summary.json`, raw log in `evidence/`.) The
"candidate GS" column is the same default GS code in a build with a retrained PGO profile
(the trainer now also exercises the coupled path); its ~6% difference on interactive runs
is a code-layout/profile effect, not an algorithmic gain, and is not counted.

### Accuracy (one-step shadow vs 300–500-iteration GS truth)

Same-set steps (both agree which cables are taut): coupled solve position error 0.001 µm
(HP3) — 10³–10⁴× better than production GS at the default iteration count. Stress cases
(20 GS iterations): soft cables (EA/100) ~0 error, 3× faster; stiff cables (EA×100): GS-20
is **not** converged (111 mN rms tension error) while Newton gets 1.1 mN; light effector
(mass ×0.1): GS-20 3.2 µm vs Newton 0.003 µm; worn bearings (friction transitions, HP4):
GS-20 359 µs vs Newton ~116 µs (3.1×) with same-set error 0.002 µm.

Real autocal traces (60 000 steps, closed loop, 20 iterations): max encoder error against
the recorded reads: HP3 0.0430° (GS) vs 0.0430° (coupled); HP4 0.1106° vs 0.1111°; HP5
0.0360° vs 0.0501°. HP4's solver noise floor (GS-20 vs GS-40 vs GS-60) is 0.11–0.115° max, so
coupled-vs-GS differences (0.107° max, 0.027° rms) are inside it.

Trajectory level (30 000-step logo replays at 20 iterations; GS-60 as reference):
position difference rms GS-20 / coupled: HP3 158 / 180 µm, HP4 84 / 85 µm, HP5 0.0006 /
0.004 µm. The HP3/HP4 trajectories are chaotic through stick-slip, and the coupled solve
stays inside the GS-20-versus-GS-60 spread (tension rms 42→60 mN HP3, 24→40 mN HP4: somewhat
larger, same order). Rust-level time for these 20-iteration replays: HP3 76→23, HP4 166→69,
HP5 118→32 µs/step.

Energy: after the host freezes all commands, every solver variant settles to the same rest
state with monotone-decreasing energy. Worst upward energy step: HP3 1-iteration GS 5×10⁻⁵ J,
GS-20 1×10⁻⁵ J, coupled 5×10⁻⁹ J; HP4 1.6×10⁻⁷ / 1.3×10⁻⁸ / 1.5×10⁻⁸ J; HP5 1.5×10⁻⁹ /
5×10⁻¹¹ / 3×10⁻¹⁵ J (`replay_bench --settle`). Production 1-iteration GS injects the most.

### Important finding: converged GS is not unique

When a geometrically slack cable would be kept taut by damping, converged GS depends on row
order: forward- versus reverse-order converged GS differ in ~2–4% of steps by up to ~13 µm
and ~370 mN. This is the noise floor for any validation; the coupled solve differs from
GS-truth exactly that much and no more (same-set steps ~1 nm, ~10 µN).

### Learned optimizer (NeDO) cost model — negative

NeDO's gains are for large GPU problems (thousands of vertices, f32). Ours has 9–12 rows,
f64, on CPU, and the exact solve is already cheap. An 83K-parameter MLP evaluated per row
costs 28 µs per row in plain scalar Rust (242 µs per 9-row sweep; `examples/mlp_cost.rs`),
versus ~0.4 µs per row for a GS sweep and ~7 µs for a full Newton pass. Even a 5× faster
SIMD implementation is slower than the whole coupled solve, f32 precision (~10⁻⁷ m at
1 m) cannot meet the 10⁻⁷ m tolerance without a classical fallback, and NeDO has no
residual-based fallback of its own. A learned per-sweep relaxation schedule is excluded by
the SOR result (ω>1 hurts). No network was trained; this is an arithmetic cost argument,
not a measured accuracy result.

## Limitations and open issues

- **Heavy effector (mass ×100, 8.1 kg), HP3 stress scene:** 5 of 1475 sampled steps show
  large differences (worst 3.8 N tension, 0.54° encoder in a 20-iteration run). The
  largest was diagnosed: both GS (forward and reverse, 20–500 iterations) and Newton are
  valid fixed points of the same discrete problem (GS polish sweeps started from Newton's
  state do not move it) during a taut/slack transition where one cable's tension swings
  24 → 7 N in 3 steps. Which fixed point is physically better is not decided here. Those
  steps are why the coupled solve is opt-in.
- Speed-ups depend on iteration count: at 1 iteration (HP3/HP5 defaults) GS is cheaper.
  A hybrid (coupled solve only when `iterations` ≥ ~5) would be a policy choice not made here.
- 2× end-to-end for HP4 interactive was not reached (1.64×). Remaining time is
  non-solver work (attachments 23–41%, pre/post sync, row build, transport), unexplored
  beyond measurement; `atan2` is ~11% of HP4 instructions.
- WASM build does not expose the option (binary not rebuilt); only the native addon.
- Real hardware was not involved; "truth" is converged GS in the same model.

## Reproduce

- `scripts/record_engine_replay.mjs` records a run (use `--native-addon` with a build of the
  same revision); `src/wasm/cable_solver/examples/replay_bench.rs` replays it:
  timing, `--shadow v0,v1,...` (variants `it:N`, `rev:N`, `gs:...`, `nt:MAXAPPLY:TOL:FLAGS`),
  `--settle F:K --variants ...`, `--trace` (compare with `scripts/engine_trace_compare.py`),
  phase timers and the per-row audit dump are in `evidence/phase_timing_and_audit_instrumentation.patch` (apply with `patch -p1` from the crate directory after `cd` to a scratch copy; the repo's own tests forbid conditional compilation in physics sources).
- `scripts/profile_headless.mjs --solver-iterations N --coupled-solve TOL` for Node runs;
  `scripts/bench_coupled_solve.sh OUT BASE.node CAND.node [REPEATS]` for the table above.
- `cargo test --release` in `src/wasm/cable_solver` (new `tests/coupled_solve.rs` checks the
  coupled solve against converged GS on a frictional wheel with bearing drag).
- Inputs (command streams, autocal event traces, stress scenes with EA÷100/×100 and mass
  ×0.1/×100) were generated under gitignored `output/experiments/nedo/`; the stress scenes are
  test inputs only, not changes to any machine.
- Source: revision fceed731 plus working-tree changes (`evidence/tracked_source.patch` and the new
  files: record_engine_replay.mjs, engine_trace_compare.py, bench_coupled_solve.sh,
  examples/replay_bench.rs, examples/mlp_cost.rs, src/prof.rs, tests/coupled_solve.rs).

## What would change the conclusion

A resolution of the heavy-effector ambiguity (e.g. the coupled solution being the physically
preferable one, or a continuation rule that makes it match GS) would allow making it the default
for ≥10-iteration runs. A hardware comparison showing GS-20's non-uniqueness matters for
calibration would strengthen it; large-scale (hundreds of rows) problems could favor a learned
or iterative scheme.
