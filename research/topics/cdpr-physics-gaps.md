# CDPR Simulator & CI Physics Gaps — Prioritized Research Tasks

This document records the open physical modeling and CI test-coverage gaps in [engine.rs](../../src/wasm/cable_solver/src/engine.rs) and [benchmark_history.py](../../autocal/tools/benchmark_history.py) identified by auditing `hp-sim5` against:

1. Thomas Reichenbach (2026), *Experimentelle Modellbildung synthetischer Faserseile zur Schlupfkompensation für die Anwendung in Seilrobotern* (PhD dissertation, ISW Stuttgart, DaRUS-5171).
2. Reichenbach, Trautwein, Pott & Verl (2023), *Development of a Cable Actuator Test Rig for Identification of Dynamic Running Properties of Synthetic Fiber Ropes* (Logistics Journal, DaRUS-3600).
3. Existing `hp-sim5` hardware validation suites: [darus3600_rig.rs](../../src/wasm/cable_solver/tests/darus3600_rig.rs), [darus5171_ropes.rs](../../src/wasm/cable_solver/tests/darus5171_ropes.rs), and [darus4614_copacabana.rs](../../src/wasm/cable_solver/tests/darus4614_copacabana.rs).

Tasks are recorded separately so they can be investigated, validated, and merged one at a time. Priority order favors effects that can be **validated directly against existing measured physical data** (DaRUS-3600/4614/5171 or Hangprinter hardware logs) before adding speculative physics.

---

## Priority 1 — Pulley-Sheave Bearing Friction & Tension Transmission ($\Delta T_{\text{sheave}}$)

- **Physical & experimental basis:** Controlled live ablations on `hp5_pulley_reduced` (`2026-12-01`) revealed that `0.002 Nm` wheel bearing friction alone — with zero cable hysteresis and nominal `1×` motor friction — induced a **`-5.84 mm` top-anchor Z bias** (`rmsAnc = 2.98 mm`) despite stopping cleanly via `good-fit` (`rms = 0.0372 mm`), persisting identically in the true-`EA` oracle refit (`-6.03 mm` top-Z bias). It also produced a **33.4% apparent exponential transient** during force steps that fooled the unguarded transient estimator into falsely diagnosing cable hysteresis.
- **Mechanism:** On pulley-reduced machines (`HP5r`), the top anchor (`I`) uses a 4:1 pulley train (multiple sheaves) while lower anchors (`A..D`) use 2:1. Bearing torque $\tau_b$ on each sheave creates a directional strand-to-strand tension loss $\Delta T_k = \tau_b / r_{\text{sheave}}$ (and capstan/efficiency factor $\eta^m$) between motor torque and actual effector tension, distinct from a scalar motor-force offset.
- **Available measured validation data:**
  - DaRUS-4614 measures forces at the winches. The 3.6% lower-path and 12.8% upper-path losses come from a fit to static wrench closure. An independent platform-side tension measurement would distinguish competing transmission laws.
  - Preserved `hp5r-ts-20261201-abl-bearing-only` dataset + traces (`output/experiments/hp5r-ts-20261201-abl-bearing-only/`).
- **Scope:** Model per-sheave directional tension transmission in autocal's static tension / compliance models (separately from motor friction and cable hysteresis) and validate offline against `abl-bearing-only` and `abl-full-subsweep` before live testing.
- **Done criteria:** Eliminates the `-5.8 mm` top-Z bias on `abl-bearing-only` without regressing clean machines, and distinguishes sheave-friction transients from cable viscoelasticity.
- **Later matched-load evidence:** Controlled native reversals verify the per-contact law, including a grip-limited middle wheel. A separate seed-1 archived HP5r refit reaches +0.104 mm worn top-Z error with simulator strand loads and fixed EA. The earlier ablation target and independent held-state inference remain open. [Matched-load report](../output/session-2026-12-10-b1-matched-contact/report.md)

---

## Priority 2 — Nonlinear Low-Tension Rope Stiffness $EA(F)$ & Structural Compliance

- **Physical basis:** Braided synthetic ropes exhibit a low-tension toe region where axial tangent modulus $EA(F)$ increases significantly with tension as braid strands compact. In `darus4614_copacabana.rs` (`copacabana_blind_payload_sag_quantifies_prediction_error`), transferring linear $EA = 118.5\text{ kN}$ from DaRUS-5171 under-predicts COPacabana's 13.9→29.1 kg vertical sag by **50–58%** (`−1.85 mm` simulated vs `−3.69 / −4.40 mm` FARO laser tracker). Hangprinter operates at `2–30 N` (even deeper inside the toe region).
- **Available measured validation data:**
  - DaRUS-4614 (COPacabana PlaneA, 13.9 kg & 29.1 kg payloads, APC25/50/75, FARO tracker + 8 force sensors).
  - DaRUS-5171 (`FDP-FC-MAP` across 5 load levels 75–180 N for D-Pro XTR, Vectran HT T190, PolyTrop FOX).
  - Future Hangprinter compliance-probe traces (`1x -> 2x -> 3x` via `force_dependent_stiffness` in `autocal/compliance_sysid.py`).
- **First validation step:** Reconstruct each STD run’s initial preload and check the tracker reference before interpreting the payload difference. The [CircPath contract](../../tests/fixtures/reference_data/circpath/README.md) now drives the simulator from recorded encoder motion and scores the FARO reflector track with fixed geometry, sensor scaling and material parameters across modes and masses. Check the paper’s path accuracy (maximum error of the mean trajectory) separately from repeatability (maximum repeat dispersion, Eq. 11). Match the authors’ registration and cycle alignment. The hybrid force-feedback loop changes the commanded motion, so a replay driven by measured encoders tests the plant conditional on that motion.
- **CircPath sensitivity (simulation, `344e3123`):** On Colab CPU, replaying the eight cases with the committed WASM gave 24.00–31.96 mm RMS. Repeating each replay with only cable EA changed from 118.5 kN to 1.185 MN raised RMS by 1.24–2.63 mm. Setting only scene gravity to zero changed peak error by +1.15 to +1.59 mm at 29.1 kg and +0.38 to +0.50 mm at 13.9 kg. The per-case gate detects all eight stiffness changes and the four loaded gravity changes. The fixed-orientation controller trajectory exceeds the per-case RMS bound in all eight cases. These interventions measure sensitivity at two deliberately large perturbations. They leave the identifiability of individual parameters open. [Reference runs and acceptance margins](../../tests/fixtures/reference_data/circpath/contract.json)
- **Experimental benchmark:** At APC75 the reported circular-path accuracy error fell by 52% unloaded and 58% loaded relative to STD, and repeatability error by up to 30% and 55%. Settled position accuracy improved 15% on average at APC75, with no clear static trend across preload levels. Higher preload also raised signed net shaft power (Eq. 13) and computed geometric stiffness (Eq. 14). These observables can check a replay before fitting extra physics. [Reichenbach et al. (2025), §§3–4](https://doi.org/10.1007/978-3-031-94608-0_17) · [Replication data](https://doi.org/10.18419/darus-4614)
- **Scope:** Evaluate a minimal tension-dependent compliance law $EA(F)$ (e.g., asymptotic toe model) vs lumped anchor/frame/drive series compliance on COPacabana blind sag without breaking DaRUS-3600/5171 constant-speed validation.
- **Physical attribution:** Account for initial preload and geometry, then require a held-out comparison that distinguishes the two compliance laws. If both fit within measurement uncertainty, retain an effective model and seek independent line-extension or frame-deflection measurements. Preserve the existing DaRUS-3600/5171 regression bounds (`<300 ppm`).
- **Hangprinter calibration:** The maintainer approved command-only calibration and a common effective structural compliance model. Retain independently configurable axes. Compare the shared model with rope-only and per-axis baselines on held-out sweeps, including realistic force errors. The synthetic pilot shows why force transfer between training and prediction matters. [Shared-C pilot](../output/session-2026-12-08-physics-semantic-integrity-audit/report.md#shared-compliance-pilot)

---

## Priority 3 — Dynamic Pre-Sliding Friction (LuGre) & Rope-on-Drum Force Loss $\Delta F_V$

- **Physical basis:** Reichenbach (2026, Ch. 2.1.2, 4.2.2–4.2.3, 5.1.1) shows that static Stribeck models fail hardest at low speeds and direction reversals (pre-sliding hysteresis), that rope-on-drum friction contributes **~50% of total winch friction** ($F_{R,C} \approx 0.5\,F_{R,\text{ges}}$), and that internal inter-fiber bending friction creates a force loss $\Delta F_V(\dot{x}, F_L)$ independent of free cable length (Hypothesis 4, `5–35 N` on 6 mm ropes at `80–180 N`).
- **Current simulator gap:** `engine.rs` uses a memoryless smoothed Stribeck curve (`omega / (|omega| + 1e-3)`), applies motor Coulomb/stiction/cogging **only in `torque_mode`** (absent in open/closed-loop position mode), and has no rope-on-drum sliding friction or internal bending force loss. Moreover, controlled live ablations on `hp5_pulley_reduced` (`2026-12-01`) revealed that `0.002 Nm` pulley-sheave bearing friction alone induces a `-5.84 mm` top-anchor Z bias (4:1 reeving on anchor `I` vs 2:1 on `A..D`) even when `rms = 0.0372 mm` (`good-fit`) and even under an oracle true-`EA` refit (`-6.03 mm`), underscoring the need to model directional sheave tension loss $\Delta T_{\text{sheave}}$ in both calibration fitting and simulator validation.
- **Available measured validation data:**
  - DaRUS-5171 dynamic velocity/load reversal & LuGre friction datasets (Ch. 4.2.2, Fig. 4.6; Ch. 5.1.1, Fig. 5.2).
  - DaRUS-4614 COPacabana fitted guidance and drivetrain losses (`~3.6%` lower 1-pulley vs `~12.8%` upper 3-pulley + `56–119 N` winch Coulomb friction).
- **Scope:**
  1. Prototype a stateful LuGre bristle model (or pre-sliding elastic-plastic friction) in `cable_solver` behind an explicit opt-in USD attribute, active in both torque and position modes.
  2. Validate reversal force spikes and pre-sliding hysteresis loops against DaRUS-5171 before enabling in impaired autocal benchmarks.
- **Done criteria:** Reproduces DaRUS-5171 pre-sliding friction loops and directional asymmetry with bounded parameter count; preserves zero-overhead default path when disabled.

---

## Priority 4 — Velocity- and Power-Loss-Dependent Dynamic Cable Slip (*Dehnschlupf* / Unwind–Rewind Asymmetry)

- **Physical basis:** Reichenbach (2023; 2026 Ch. 4.2.2, 4.2.4–4.2.5, Hypotheses 1 & 3) demonstrates that beyond quasi-static radial flattening and strained spool storage (`M666 K/V`), dynamic trajectories exhibit velocity- and power-loss-driven drum slip plus unwind-vs-rewind traction asymmetry (constant $\mu_H \beta \approx 12$ on wind-in vs velocity-dependent traction loss on unwind).
- **Current simulator gap:** `SpoolEnd` in `engine.rs` reproduces steady-state DaRUS-3600/5171 LSV ratios (`<300 ppm`), but lacks velocity/power-loss creep-slip during dynamic accelerations and load reversals.
- **Available measured validation data:**
  - DaRUS-5171 dynamic motion/load validation splits (`DynCompensationValid`, Ch. 4.2.5 & 5.2.2).
  - DaRUS-3600 unwind vs rewind passes across `0.5, 2.0, 5.0 m/s`.
- **Scope:** Quantify residual position error of current `SpoolEnd` on DaRUS-5171 dynamic profiles first; only introduce a dynamic drum-slip term if a physically interpretable low-parameter law improves blind dynamic replay significantly.
- **Done criteria:** Quantified dynamic replay benchmark added to `darus5171_ropes.rs` showing before/after error on held-out dynamic trajectories.

---

## Priority 5 — Multi-Layer Spool Winding (`M666 Q > 0`), Radial Crushing & Fleet-Angle Drag

- **Physical basis:** Real Hangprinter machines wind thin braided line (`0.5–1.0 mm`) in multiple overlapping layers onto narrow spools, causing buildup radius growth (`M666 Q`), coil-to-coil radial crushing/bedding-in, and fleet-angle guide drag (Reichenbach 2026 Ch. 2.2 p. 22 notes multi-layer winding is significantly more complex than single-layer grooved drums).
- **Current simulator / CI gap:** `engine.rs` supports buildup `M666 Q`, **but `hp5_pulley_reduced.usda` and the `*_hyst_stickslip` CI benchmarks currently run with `Q = 0`**, and there is no multi-layer radial crushing or spool fleet-angle friction.
- **Available measured validation data:**
  - Existing Hangprinter hardware calibration logs (to check whether buildup `Q` + bedding-in shifts explain real-machine residuals).
  - Synthetic multi-layer spool stress tests (`spool_physics.rs`).
- **Scope:** First enable realistic non-zero `M666 Q` in an impaired benchmark scenario to verify autocal interaction between buildup `Q`, radial flattening `K`, and compliance probes; defer radial-crushing constitutive models until hardware spool-radius data is collected.
- **Done criteria:** Verified autocal accuracy and `M666 S` identification with realistic `Q > 0` + `K > 0` + `V = 1`.

---

## Priority 6 — Expanded Impaired CI Benchmark Matrix

- **Current CI gap ([benchmark_history.py](../../autocal/tools/benchmark_history.py#L20-L40)):** Impaired CI currently runs only `seed=1`, `stiffness_scale=0.9`, `Q=0`, default `1x` cogging, and zero encoder noise bursts.
- **Scope:** Keep default CI fast while adding a periodic/Colab regression suite covering:
  - Multiple random anchor/stiffness seeds (`stiffness_scale ∈ [0.75, 1.30]`).
  - Raised cogging (`2x–4x`, including frequency mismatch `51` vs `50` cycles/rev).
  - Isolated single-impairment ablations (`hysteresis-only`, `motor-friction-only`, `bearing-friction-only`) so regressions localize immediately.
  - Non-zero buildup (`M666 Q > 0`) and realistic encoder noise/quantization.
- **Note on intentionally omitted effects:**
  - **Thermal drift:** Explicitly tested by Reichenbach (2026 Ch. 4.3.4, Hypothesis 5): continuous `5 m/s, 180 N` operation produces `≤ 9 K` heating with negligible slip impact; low priority for Hangprinter loads/speeds.
  - **Cable catenary sag:** For ~1 mm Dyneema at `2 N`, transverse sag is roughly 2 mm over 2 m and 7.5 mm over 4 m. The resulting line-length (payout) error stays below 0.1 mm (`8s²/3L` ≈ 0.005–0.04 mm). The payout error grows as `w²L³/(24H²)` and reaches 0.1 mm at about 5.6 m span at `2 N`, or at about `1.2 N` on a 4 m span. It is low priority inside that envelope ([EX1](../../PHYSICS_implementation_map.md#ex1)).

## Raised print installations

The [tool mechanics study](../../physics/work_packages/tool-mechanics.md) tests whether the longer nozzle amplifies tilt and contact enough to affect tracking. The [clearance study](../../physics/work_packages/print-clearance.md) uses the same motions to check for interference with the bed and earlier layers. The small payout error under EX1 does not bound the vertical drop relevant to clearance. Start with the existing [level geometry checks](../../hp-sim-3d/CABLE_CLEARANCE.md). The [physics dashboard](../../physics/README.md) tracks the work and its dependencies.

## Future Hangprinter hardware validation

Deferred by the maintainer. Proceed with confirmed software fixes using the
existing kinematics regressions and integration checks. Keep ordinary
calibration available with command-only data.

When a machine and suitable sensors are available, record shaft angle, optical
material payout, proximal and distal forces, and support and attachment
displacement on the same clock. Take two loaded span lengths and two known
prewinding loads, with controlled reversals in both directions and two rates.
Check independent home pose and loaded-home strain if testing the reference
handoff. Reserve a load history and pose for prediction. Use separate observables
to distinguish X3 calibration, B1 contact loss, L1/L3 strain and support motion,
and S5/S6 storage. These measurements are for testing physical attribution and
the operating envelope. [Issue #162](https://github.com/tobbelobb/hp-sim5/issues/162)
