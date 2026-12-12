# Kinematics and flex transforms across RRF, Klipper and references: seven reproducible disagreements

Checkout `01071e99`, RRF `ae0de51c2`, Klipper `7119939e4`. This worktree has no firmware submodules; the scripts read firmware from `/home/torbjorn/repos/hp-sim5` (same pinned commits), overridable with `HP_SIM5_FW_ROOT`. RRF ran on the existing host build (its generated `HangprinterKinematics.cpp` is identical to the pinned source). Klipper ran through its C library. All host simulation with synthetic poses and configs; no hardware; nothing fixed.

Run from the repo root: `.venv/bin/python <this dir>/repro/<script>.py`. Each reproducer prints numbers and ends with PASS or FAIL; all seven exit 1 (slowest 5.5 s). The program manager reran all seven independently and they failed with the numbers below. Saved outputs are in `evidence/`.

Novelty: all seven were searched for in `research/catalog.md`, `research/topics/*`, `PHYSICS_implementation_map.md` and the tests; none is documented.

## Findings, most severe first

### 1. RRF reports motor millimetres as X/Y/Z when the forward transform fails

`repro/repro_fk_failure_reports_motor_mm.py`

- `MotorStepsToCartesian` returns without writing the position when reconstruction fails (no convergence, cost > 10, or pose outside the allowed region). After a raw `G1 H2` move the requested motor mm stay in the coordinate array and become the user's X, Y, Z.
- Oracle: the function must return Cartesian coordinates (list 12 in `Kinematics_spaces_lists.md`). Klipper returns `None` in the same situation.
- Onset (config_hp4.g from (100,100,100)): paying out line A by 8.5 mm still gives a least-squares pose (≈ 4 mm RMS residual). At 9 mm, M114 reports (126.72, −116.28, 57.73), exactly the motor mm. Tightening all four lines by 5 mm at home reports (−5, −5, −5); at 2 mm the pose is still sensible.
- Consequence: a commanded 0.100 mm move afterwards changed motor counts by [−7721, 2781, 3985, 3031] steps = [−227, 82, 117, 45] mm of line, at the feed rate of the 0.1 mm move.
- Reproducer note (2026-12-12): the 0.1 mm move is now commanded relative to the reported position, and a firmware that refuses it because the position is unknown also passes.

### 2. An M666 rejected for a wrong value count still changes the machine

`repro/repro_m666_rejected_array_applied_later.py`

- M666 arrays are parsed straight into live settings; the "wrong number of values" error is raised after the first values are written. Readback shows the rejected values immediately; they take effect at the next unrelated M666 that changes something. From code reading, the spool history is then not flagged uncertain (not read back).
- Oracle: an erroring command must change nothing. M669 already behaves this way and has a test for it.
- Numbers (control counts at (100,100,100): 3997, −3948, 1960, −6414): rejected `M666 R50:50` then `M666 W0.08` gives 2398, −2369, 1960, −6414 (−47 mm of line on A). Rejected `U1:1` halves axes A and B; rejected `J100:100:100` halves A, B, C.
- Config-file case: a three-value typo `R40:40:40` in config_hp4.g produces two errors and the machine boots with R40:40:40:75, Q0.007, K0, V0. Steps/mm become 25.47 instead of 33.95.

### 3. Autocal's per-anchor buildup export is silently cut to one value by RRF

`repro/repro_autocal_per_anchor_q_export.py`

- Autocal emits `M666 R… Q0.62:0.65:0.63:0.66 K0 V0` (its tests assert this format). RRF accepts it without error and applies Q0.62 to every axis. Autocal's readback check then fails before M500, but the live firmware is already changed and nothing rolls it back.
- Oracle: firmware should run with the fitted values or reject the command without changing state.
- Size: a Q difference of 0.03 moves lines by up to 3.07 mm at (300,−500,200). Rounding the radius to 4 significant figures in the same export costs at most 1 step.

### 4. Klipper drum radius is wrong on geared winches unless `gear_ratio` is used

`repro/repro_klipper_geared_spool_radius.py`

- Klipper computes drum radius as `rotation_distance × MA / 2π`; the radius feeds buildup and flattening. Its docs define `rotation_distance` per stepper-motor turn. On a 20:255 geared winch configured that way, steps/mm are right but the radius is 12.75× too small.
- Oracle: RRF and Klipper should give the same motor position for the same machine and pose.
- Numbers vs RRF (config_hangprinter.g geometry): buildup Q0.08 → 0.48 steps with `gear_ratio`, 23 223 steps with gearing in `rotation_distance`. K0.015 V1 flex on → 0.51 vs 34.6 steps (1.6 mm).
- Scope: latent; every shipped Klipper config is 1:1.

### 5. RRF rejects targets Klipper accepts because of the 1500 mm default print radius

`repro/repro_rrf_default_print_radius_workspace.py`

- `M669 P` print radius is enforced even with `M564 S0`. No stock config sets it; `config_hangprinter.g` calls it "unused". Klipper uses only the shared reachability test.
- Oracle: both firmwares should accept the same workspace for the same anchors.
- Size: 1.2 % of the reachable HP4 volume and 6.6 % of the cube-corner volume are rejected by RRF only ("outside machine limits").

### 6. RRF default tables have 5 entries for 8 anchors

`repro/repro_rrf_defaults_anchors_6_to_8.py`

- Anchors J, L and O default to radius 0, U0, gear teeth 0, J0 and max force 0. Klipper's defaults are uniform.
- Oracles: defaults must give finite steps/mm; a symmetric machine at a symmetric pose should get symmetric commands.
- Numbers: `M669 N8` with no M666 halts the first move ("microstep position too large"). Stock cube-corner config without its `M666 X` line, flex on, at (0,0,0): lower anchors get [−54, −50, −50, −50] steps instead of four equal values (53 steps = 3.12 mm off the configured-limits case). Min force > max force is not rejected.

### 7. RRF M666 accepts physically meaningless values

`repro/repro_m666_invalid_values_accepted.py`

- Negative R flips motor direction. H0 or J0 silently freeze an axis at 0 steps. L0, U0, R0, N0 are accepted and the next move halts. W−1, Q−0.1, T−10 and negative X are accepted, while RRF itself rejects Z−1 and Klipper rejects negative mass and buildup. `M666 F3` returns the whole parameter dump as part of its error reply.

## Parities that held

| Check | Conditions | Result |
| --- | --- | --- |
| RRF vs Klipper motor positions with the full force solver | HP4 with three force-limit/mass sets; HP5, HP5r, cube corners (moment rows); QP and Tikhonov; with and without spool history; 19–25 poses each | ≤ 0.52 steps (`evidence/negative_parity.txt`) |
| RRF inverse then forward, replayed as raw moves | HP4 flex, interior and 1 or 20 mm inside the workspace boundary | ≤ 0.031 mm, identical counts (`evidence/negative_roundtrip.txt`) |
| Geared buildup with Klipper `gear_ratio` | config_hangprinter.g geometry | ≤ 0.51 steps |
| Forward acceptance threshold | RRF and Klipper | both accept cost ≤ 10 |

Previewing a target from the pre-move spool state differs from committing along the path by up to 134 steps (7.9 mm, cube corners). Both firmwares agree; this is intended spool-history path dependence.

Already known, not counted: simulator layering vs firmware Q buildup; stateless vs history-based storage; Q excluding K/V including default Q0.007 forcing explicit `Q0`; different `M666 F` toggle behaviour between RRF and Klipper.

## Limitations

No hardware evidence for the severity of findings 1 and 4. Finding 2's effect on the uncertainty flag is inferred from code. Parity covered only the listed machines and poses (no swivel pulleys or sheave states).

## Suggested follow-ups

1. Make a failed forward transform visible to callers in RRF; rerun finding 1 including the line-tightening workflow.
2. Parse M666 arrays into local copies as M669 does; add the wrong-count case to the rejected-geometry test.
3. Decide whether firmware supports per-axis Q or Autocal exports a global Q; have RRF reject list syntax on single-value parameters.
4. Add a geared machine to the RRF/Klipper parity fixture; document that Klipper needs `gear_ratio` for buildup and flattening.
5. Revisit the shared cost ≤ 10 forward acceptance, which accepts poses with ≈ 4 mm RMS residual.
