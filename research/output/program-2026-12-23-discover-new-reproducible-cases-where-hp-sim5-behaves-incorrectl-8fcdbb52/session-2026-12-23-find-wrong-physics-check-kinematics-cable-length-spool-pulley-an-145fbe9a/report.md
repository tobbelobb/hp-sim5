# Wrong-physics hunt: kinematics, cable length, spool buildup, swivel pulleys, solvers

Session `session-2026-12-23-find-wrong-physics-check-kinematics-cable-length-spool-pulley-an-145fbe9a`.
Revision `480087892310407c15b087ca8f45bf78e74c915a` (main). Nothing outside this directory was edited.

Paths below are relative to this directory (`$S`). Run commands from the repo root.

Evidence types: **S** = simulation or numerical model of a firmware/autocal algorithm, **D** = derivation, **X** = cross-implementation comparison. There is no physical (hardware) measurement in this session.

## Summary

| # | Finding | Severity | Confidence | Novel? |
| --- | --- | --- | --- | --- |
| 1 | Firmware homing (`hangprinter_homing.h`) misplaces the nozzle on spools with large buildup: it linearises the start's turn offset in the buildup law | Wrong physics. User-visible in the simulator's "with line layering" presets (0.56–8.6 mm, still reports success). Negligible on hardware with realistic Q. | High (root cause isolated by a one-line control) | Yes |

Most leads came back negative (listed below). That includes the inherited swivel brute-force lead: its oracle was wrong. The kinematic core is consistent across Python, C and Rust wherever I checked: swivel geometry, buildup law, S5/S6 storage and the flex formulas.

## Finding 1: homing linearises the buildup expansion point

**Where.** `RRF/ReprapFirmware/src/Movement/Kinematics/hangprinter_homing.h:206`. The file is byte-identical in `klipper/klippy/chelper/hangprinter_homing.h` and `forward-transform-dev/hangprinter-forward-transform/hangprinter_homing.h`, so both firmwares are affected.

```c
const float before = (start - c->origin_length[i]) / c->mm_per_turn[i];
const float rope = start + turns * (c->mm_per_turn[i] + c->mm_per_turn2[i] * (turns + 2.0f * before));
```

**Contract.** `hph_config` says `mm_per_turn2` is the buildup term of `mm = a t + b t^2`, with `t` counted in motor turns from the origin state. Both firmwares set the coefficients from their own buildup law:
- RRF: `HangprinterHoming.cpp:227-228`, `b = k2/4·(a/R)²`.
- Klipper: `kin_winch.c:2296-2298`, from `motor_position_to_relative_payout`.

`hph_length` re-expands that law about the unknown start pose. That needs the start's turn offset T0, which solves `a T0 + b T0² = start − origin_length`. The code divides by `a` instead and drops the `b T0²` term. The resulting rope-length error is about `2 b t (b T0²/a)`. It grows with the buildup coefficient (squared) and with the start's distance from the origin. Nothing documents this approximation. The physical model the code claims to implement is the exact quadratic.

**Reproducer.** `.venv/bin/python $S/reproducers/homing_buildup_linearized_start.py` takes about 20 s. It exits 1 on failure. Output is in `evidence/homing_buildup_hp4_layered.txt`.

Setup:
- The rigid point-mass harness from `tests/python/test_homing_core.py`, with HP4 anchors.
- The HP4 "with line layering" spool parameters as shipped: `config_hp4_w_line_layers.g` M666 R46.6045, Q0.6366, U2:2:2:4, O1, L/H 20:20. That gives `a` = 146.4/146.4/146.4/73.2 mm/turn and `b` = −3.14/−3.14/−3.14/−1.57 mm/turn².
- The truth uses the firmware's own smooth buildup law. The firmware model is therefore exact except for this one line.
- Control: a copy of the header where only that line uses the exact (stable) quadratic root (`build/homing_exact/hangprinter_homing.h`, diff in `evidence/homing_exact_root.diff`).

| Start distance from origin | Stock header: found-position error | Exact-root control |
| --- | --- | --- |
| 200 mm | 0.558 mm (status DONE) | 0.0001 mm |
| 400 mm | 2.904 mm (DONE) | 0.0002 mm |
| 600 mm | 5.783 mm (DONE) | 0.0004 mm |
| 800 mm | 8.602 mm (DONE) | 0.0006 mm |

Expected: under 0.5 mm, matching the existing core tests on rigid lines without buildup. Actual: the error is several mm, and homing still reports success with no error code. On the generic toy machine (`checks/homing_buildup_probe.py`, `evidence/homing_buildup_stock.txt` and `evidence/homing_buildup_exact_root.txt`), Q = 0.6366 from (−700, 400, 0) goes further: homing **fails** (status FAILED) with 37 mm error, and the exact root homes to 0.0004 mm.

**Magnitude in practice.**
- Q = 0 and the realistic hardware default Q = 0.007 give at most 0.0007 mm. That is negligible: the error scales roughly with b², and hardware b is about 90× smaller.
- The "with line layering" simulator presets for HP3, HP4, HP5, HP5r, cube corners, skycam and slideprinter all use Q = 2/π. That matches the simulator's 2 mm line wound one turn per layer. Simulated G28 on these presets carries this bias.
- `tests/python/test_homing.py::test_homing_from_slack_lines_with_rope_in_layers` allows 4 mm. Its comment attributes the error to "the simulated radius grows in steps ... worth up to 0.8 mm". Part of the tolerated error is this firmware linearisation, which is independent of step layering. Its starts are only just over 150 mm from the origin; farther starts take more of the budget or exceed it.

**Why it is a bug and not an intended approximation.** Within the firmware's own model, the exact root costs one `sqrtf` per line and removes the error completely. The control shows nothing else in the search limits accuracy. Nothing documents the approximation, and the test comment attributes the resulting error to something else.

**Novelty.** Not in `research/catalog.md`, the topic notes, `PHYSICS_implementation_map.md` (G28 is mentioned at line 520 without this caveat) or the 2026-12-11 and 2026-12-22 bug-hunt reports.

## Leads checked that held (negative results)

1. **Inherited swivel brute-force lead: discarded, the oracle was wrong.** The script is now at `checks/discarded_swivel_length_bruteforce.py`. With the wrap direction fixed, `F(θ) = R(π−θ) + |P − exit(θ)|` has `dF/dθ = −R(1 + u·t) ≤ 0`. Its minimum is therefore always the pinhole distance, with the free span cutting through the wheel. That explains its 3565/4000 "mismatches". The correct oracle checks four things: exit on the wheel, a free span tangent in the wrap's sense, length = arc + span, and the envelope gradient ∂L/∂P = (P − exit)/|P − exit|. Result for `autocal/swivel_pulley.py`: tangency 1e-15, length 1e-13 mm, gradient 1e-8, wrap angle always in [0, 2π] (`checks/swivel_tangency_check.py`, `evidence/swivel_tangency_check.txt`). I also confirmed analytically that θ ≤ π whenever ρ ≥ 0, so the wrap is never negative. [D, X]
2. **`hp_swivel_turn`'s documented Hessian** `(I − uuᵀ − k nnᵀ)/span` agrees with finite differences of `hp_swivel_length`. The largest relative difference, 0.47 %, is finite-difference noise at 4.6 m spans; the median is 2.6e-4 (`checks/swivel_hessian_check.py`). [S]
3. **Rust engine swivel pulleys over a wide range.** This extends the existing P0..P5 test with a kinematic mover (`rust_swivel/tests/swivel_probe.rs`, `evidence/rust_swivel_probe.txt`). Paths: ±1.5 m moves, a full 360° turn of the fork about its axis, a pass 0.1 mm from the swivel axis, and poses behind the entry (wrap > π). Exit tangent, wrap, total length and material all agree with the analytic header to within 1.5e-13 m. [S, X]
4. **Swivel conical pendulum.** Angular momentum about the vertical swivel axis falls 7.57 % in 4 s at dt = 2 ms and 1.96 % at 0.5 ms. The pinhole control gives 7.52 % and 1.94 % (`rust_swivel/tests/swivel_pendulum.rs`, `evidence/rust_swivel_pendulum.txt`). This is the documented first-order XPBD projection dissipation (`cable_physics.rs` pendulum test, 2026-11-18 integration report). The swivel adds nothing. [S]
5. **S5/S6 drum storage.** The C `spool_history.h` (double, 256 coils) matches `autocal/flex.py SpoolStack` to 6.8e-12 mm over 60 random sequences of up to 3000 wind/unwind steps (`checks/spool_history_c_vs_python.py`, `evidence/spool_history_c_vs_python.txt`). The RRF build profile (float, 64 coils) differs by up to 0.32 mm under adversarial step-to-step tension alternation. Double with 64 coils gives the same 0.32 mm and float with 256 coils gives 1.6e-6 mm, so the cause is the documented bounded-overflow merge, not float precision. [X]
6. **Buildup law across implementations.** By derivation, these all express the same law `R² = R0² − U·O·Q·x`: RRF `MotorStepsToRelativePayout`/`RelativePayoutToMotorSteps`, `autocal/spool_model.py` (`payout_mm`, `linear_travel_mm`, `WinchSpoolModel`), the homing coefficients (RRF and Klipper) and Klipper `k2`. Klipper omits O, as documented. The layered presets' Q = 2/π matches the engine's layering geometry: one turn per layer with halfWidth 1 mm gives an equivalent Q of 2h/π. [D]
7. **Flex formulas.**
   - `hp_span_extension` with spring length U·d + Y gives `F(Ud+Y)/(EA U² N)`, which is physically right and matches the registry formula.
   - `hp_storage_correction` reduces to `rest·(1/ρ − 1)` with `ρ = (1 − sink)/(1 + strain)`.
   - The flattening sink `K·T/R²` is dimensionally consistent.
   - In RRF force → torque, O cancels correctly. Using the configured radius rather than the current one is the documented setpoint convention (`physics/force_observation.md:7`). [D]
8. **Effective anchors with attachments (COPacabana).** RRF/Klipper lengths ignore E because the anchors are written as A − E. Swivel geometry is translation-invariant, so lengths and exit directions stay exact, and the moment rows use the matching directions. [D]
9. **Homing support code.**
   - RRF and Klipper compute the homing config consistently, apart from trivially different zero-length stretch guards.
   - Klipper's `turn_distance` divides by `gear_ratio`.
   - Strain tuning converts linearly, which is fine because Q is excluded whenever storage is tracked. [X]
10. **Scene unit normalisation (`src/js/usd/scene_units.js`).** All shipped scenes use metersPerUnit = 1. `cablePath:seriesCompliance` is explicitly in m/N, and `renderPolyline` holds references, not lengths. No unscaled length attribute affects physics. [D]
11. **Engine crate tests at HEAD.** `spool_physics`, `darus4614_copacabana` and `cable_physics` pass (release build of `public/wasm`'s sources in a scratch target dir, since deleted). [S]

## Not covered / limits

- No hardware data. Finding 1's simulator impact is inferred from the firmware algorithm on a rigid toy machine. I did not rerun `test_homing.py` (slow, needs the firmware simulator) to split its observed error between this and step layering.
- I did not run a large-move accuracy sweep on the layered presets. Earlier sweeps covered only unlayered machines; layering versus Q is a known model difference.
- Forward-transform branch selection near workspace limits and the QP/Tikhonov solvers were only read, not stress-tested. Earlier sessions established RRF/Klipper parity there.
- Native addons in `target/native*` are stale (Dec 3/5). All engine runs here compiled the current Rust sources.

## Files

- `reproducers/homing_buildup_linearized_start.py`: Finding 1 (exit 1 while the defect is present).
- `checks/homing_buildup_probe.py [header_dir]`: generic toy machine, stock vs exact-root header.
- `build/homing_exact/hangprinter_homing.h`: control copy with the one-line exact root.
- `checks/swivel_tangency_check.py`, `checks/swivel_hessian_check.py`, `checks/spool_history_c_vs_python.py` (needs `build/*.so`; rebuild with gcc from the `build/*.c` shims).
- `rust_swivel/` is a scratch crate. Run `cargo test --release -j2 -- --nocapture` there; it builds in about 15 s.
- `evidence/*.txt`: outputs quoted above.
