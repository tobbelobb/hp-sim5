# Physical invariants of the cable solver: two reproducible violations

Code under test: `01071e99` (PR #203 branch). Checked-in Wasm sha256 starts `b99908fb`.
All evidence is simulation, from direct calls to the Rust engine and the Wasm interface. The probe crate in `repro/rust` builds the unmodified repository solver and reuses the crate's own test scene builders. Nothing was fixed.

Rerun everything: `repro/run_all.sh` (about 10 s build, about 1 min run; logs in `evidence/`). Each finding binary exits 1 while the defect is present. The program manager rebuilt and reran both findings independently and got the same numbers.

## Findings

### 1. A 65-row cable group cannot take its first step; 64 rows solve exactly (medium; latent for shipped scenes)

- Reproducer: `repro/rust/src/bin/repro_dense_limit_cliff.rs`
- Scene: a 0.1 kg mass hangs from N identical ropes (EA 20 kN, the production stiffness), anchors evenly on a horizontal unit circle 1 m above, step 2 ms.
- Result: N = 64 settles at the analytic tension (0.021677 N). N = 65 fails the first step with `Unconverged`; the state is restored, so the world never moves.
- Threshold: at N = 65, masses ≤ 0.1 kg fail and ≥ 0.15 kg work. N = 128 also fails at 0.2 kg. 48 combinations with ≤ 64 rows (EA 2e4–2e10, mass 0.001–1000 kg) never failed (`evidence/neg_dense_path_scan.log`).
- Cause (code reading): above `MAX_DENSE_ROWS = 64` the solver drops the dense correction and relies on sequential passes, which must reach 1e-12 m within 256 passes. They cannot when many rows act on a light body with few degrees of freedom.
- Oracle: analytic statics. Adding one identical rope cannot make a well-posed system unsolvable. The solver README says the 256-pass cap "only guards against pathological workloads"; this scene is not pathological.
- Reachability (instrumented scratch solver, `repro/diag_row_counter.patch`, `repro/diag_row_counts.mjs`, spools ramped to load the lines):

  | Scene | Largest row count |
  | --- | --- |
  | HP3, HP4 | 9 |
  | HP5, HP5r | 12 |
  | `hp4_worn_bearings` | 33 |
  | HP5r with 0.002 N·m wheel bearing friction (impaired-benchmark setting) | 44 |

  Shipped scenes stay below the cliff; the worn HP5r is 20 rows away. Sticking worn wheels split paths into extra rows.
- Novelty: the cap and rejection are documented and one crate test asserts rejection, but only for a deliberately stiff 65-mass chain (EA 1e10). The cliff at production parameters, and exact-answer vs no-step at 64 vs 65 rows, is not in the catalog, topics or implementation map.

### 2. Rest pose and reported tensions depend on the time step as dt² (low)

- Reproducer: `repro/rust/src/bin/repro_static_tension_bias.rs`
- Scene: 1 kg at rest on 3 ropes at 45° (also near-vertical ropes and a single vertical rope).
- Result at 2 ms:
  - 45° ropes: pose matches the analytic equilibrium, but reported tension is 2.05e-5 (relative) below the rope's own law at that pose, and the reported tensions miss balancing the weight by 1.92e-4 N.
  - Vertical rope: reported tension balances exactly, but the rope stretches too far by 1.93e-8 m (3.9e-5 relative).
  - The error scales 4× per doubling of dt, is proportional to mass and independent of stiffness. For 45° it matches g·dt²·cos²θ/(s·sinθ) = 1.96e-5.
- Cause (code reading): rope stiffness and force direction are both taken at the gravity-predicted pose, g·dt² below the actual one; tension is reported as |λ|/dt² along those directions.
- Oracle: a static equilibrium must not depend on dt, and reported tension should satisfy the simulator's own rope law at its own pose.
- Relevance: about 0.4 mN on a 10 N line; matters only for exact force-balance checks.
- Novelty: partly new. The "route frozen at predicted positions" design is documented only for its effect on moving cables. The earlier check that tensions matched supported weights used a vertical chain, where the error is zero.

## Negative results (held)

- Mirror symmetry and path-order invariance: V-shaped two-rope hang agrees to about 4e-18 m.
- Statics vs analytic: within 3e-11 m at 1 ms, apart from the dt² effect.
- More than 64 rows, when converged: symmetric to 2e-12 m.
- Handedness: flipping the wheel axis to −z, with winding flags and motor commands flipped, is bitwise identical (fixed rollers slipping and holding, free wheel, worn-bearing wheel; open-loop, closed-loop and torque-mode spools; rolling and hybrid ends).
- Spool sign: a positive commanded angle raises the load by R·Δθ.
- No energy gain without damping: wrapped-roller pendulum (μ 0 and 0.2, material drift ≤ 2e-14 m); peg-catching pendulum with insertion/removal, slack-and-snap, layering on/off; rope hysteresis (h 0.35, recovery 0–1 s) returns absorbed energy in single steps (≤ 2e-3 J) but never exceeds the start.
- Native vs Wasm: 10 scenes × 1000 steps agree to 1.9e-13 m, 1.8e-10 N, 3.8e-12 rad.
- Checked-in Wasm staleness: Rust source changed after the last Wasm build (slot-naming refactor `f5f3b81b`). Wasm rebuilt from current source and from the binary's own commit behave identically on all 10 scenes; byte hashes differ, attributed to toolchain (a rebuild of the binary's own commit also differs).
- Seen but already known: XPBD energy loss when a slack rope snaps taut; torque-mode drag adding energy (A21); passive wheel inertia ignored (2026-11-18 report). The last two were not retested.

## Test-harness hazard (not a simulator bug)

`tests/common/mod.rs::path()` gives every path the same segment ids. The engine treats equal ids in different paths as one shared physical segment, without checking that they join the same objects. A first two-rope probe therefore coupled unrelated ropes (3.1 m span, 1.414 m rest length, 9 N). Existing crate tests and real scenes use unique ids, so this only affects new tests. Probes use `unique()` in `repro/rust/src/lib.rs`.

## Limitations

- Point masses only; rigid-body effectors, swivel pulleys, layered spools with spool physics and shared segments untested.
- Parity used the probe scene set with layering off; production-scene parity not run (no native addon built in this checkout).
- Native results from an opt-level 2 build without LTO/PGO, not the production addon.
- Finding 1 reachability checked at one loading ramp per scene, not across whole calibrations.

## Suggested follow-ups

1. Measure sequential-pass convergence against rows per degree of freedom and stiffness ratio; search authored scenes for > 64 rows.
2. Either report tension along final rope directions or document the dt² bias next to the frozen-route bounds.
3. Extend energy and handedness probes to rigid-body effectors and layered spools; rerun production-scene native/Wasm parity.

`repro/diag_row_counts.mjs` needs the instrumented Wasm built from `repro/diag_row_counter.patch` (scratch build in `/tmp/hp-sim5-instr`, not preserved).
