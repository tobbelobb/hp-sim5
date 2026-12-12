# Reproducible incorrect behaviour in Autocal at PR #203 (`01071e99`)

Checkout `research/sim-failure-hunt` at `01071e99` (PR #203 head). Firmware binary and sources from `/home/torbjorn/repos/hp-sim5` at the same pinned commits (`HP_SIM5_FW_ROOT` overrides). Run reproducers from the repository root; each needs the prebuilt RRF host simulator, the second also `node`. Each prints PASS or FAIL; FAIL means the defect is present. Both scripts exit 1 when they print FAIL (until 2026-12-12 they exited 0). The program manager reran both and saw FAIL with the numbers below.

Files: `repro/_common.py`, `repro/repro_cubecorners_m669_labels.py`, `repro/repro_lines_per_spool_encoder_scale.py`, `evidence/*.txt`, `scratch/scan_recordings.py`, `scratch/dropped_fields.py`.

The observation boundary itself withstood every attack tried (see negative results).

## Finding 1 (high for cube-corner machines): Autocal writes cube-corner anchors with labels RRF does not use

Reproducer (2.4 s): `.venv/bin/python <this dir>/repro/repro_cubecorners_m669_labels.py`

- For machine types other than HP3/4/5, `_format_m669_command` (`autocal/_autocal_common.py:655`) labels anchors `A B C D I J K L O`. RRF uses `A B C D I J L O` (`HangprinterKinematics.h:107`, `ANCHOR_CHARS = "ABCDIJLO"`). `cubecorners` is a supported 8-anchor Autocal machine type with its own headless preset. Autocal writes anchor 6 as `K`, anchor 7 as `L`, never writes `O`. In M669, `K` selects the kinematics type. `scripts/plot_optimizer_diagnostics.py` and `scripts/plot_dataset_diagnostics.py` copy the same list.
- Oracle: RRF's `ANCHOR_CHARS` and `RRF/run/vsd/sys/config_cubecorners.g` (`... J L O`). The contract says application writes the selected fit; written anchors must equal fitted anchors, or the firmware must reject the write without changing state. The reproducer uses production `_m669_from_plan` (with the plan shape `fit_stage` returns) and production `_verify_applied_firmware_parameters`, with configured geometry plus ≈ 1 mm noise as the fit.
- Observed on the RRF host simulator with `config_cubecorners.g`, depending on anchor 6's x (read by RRF as a kinematics type):

  | Anchor 6 x | RRF result | Autocal outcome |
  | --- | --- | --- |
  | −1284.49 (stock geometry; any x < 0) | `Error: M669: expected a string or unsigned integer`; whole write discarded; firmware anchors up to 2.33 mm from the fit | Reply check catches it; run exits 1. A cube-corner calibration can never be applied. |
  | 0.37 (0 ≤ x < 1; 1 ≤ x < 2 gives CoreXY) | Kinematics becomes `cartesian`, then `Error: Invalid kinematics matrix` | Run fails; live firmware left on wrong kinematics; no rollback |
  | 6.20 (`K6` keeps Hangprinter) | No error; A–J written; RRF `L` gets anchor 7 (off by 2571.5 mm); `O` unchanged (1.4 mm off) | Readback raises, no M500; partial geometry stays live, no rollback |

  Large positive x gives `Unknown kinematics type`; nothing applied.
- Scope: unit-level formatter-vs-firmware check; no closed-loop cube-corner run. `research/topics/autocal-stretch.md` says newer methods are still being staged for cube corners, but application fails for every cube-corner fit regardless of quality. Skycam and slideprinter labels are correct.
- Novelty: not in catalog, topics, implementation map, PR #203 report or sibling reports. No test formats 8 anchors. Distinct from the sibling's M666 Q truncation and wrong-count partial-apply, though sharing their no-rollback consequence.

## Finding 2 (medium, latent): M666 O scales the collector's encoder conversion but not RRF's or Autocal's Python one

Reproducer (≈ 3 s): `.venv/bin/python <this dir>/repro/repro_lines_per_spool_encoder_scale.py`

- The collector's `computeMmPerDegree` (`autocal/control/primitives/encoder_utils.mjs:111-129`) returns `2πR/(gear·U·O·360)`. Its result becomes `config.mm_per_degree`, feeding all `l_drive`/`l_sensor`, spool-trace lengths and winding replay. RRF's `Recalc` (`HangprinterKinematics.cpp:479-491`) uses O only in the buildup slope `k2 = −U·O·Q`. Autocal's Python spool model agrees with RRF (`WinchSpoolModel`, whose comment says O affects k2 "not the base mm/deg factor"; `spool_fit.spool_lengths_mm`; `anchor_seed._resolve_mm_per_degree_for_seed`).
- Oracle: the conversion of the firmware that drives the motors (M92 steps/mm, with O set and read back via M666), and Autocal's independent Python model. The same motor angle must mean the same line length in all three.
- Observed with `config_hp3.g`, RRF M666 reply parsed by the production JS parser:

  | | O=1 | O=2 | Ratio |
  | --- | ---: | ---: | ---: |
  | RRF steps/mm (A) | 16.9770 | 16.9770 | ×1.000 |
  | Collector mm/deg (A) | 0.523599 | 0.261799 | ×0.500 |
  | Python seed mm/deg | 0.523599 | 0.523599 | ×1.000 |
  | Python spool model, mm per motor degree | 0.523599 | 0.523599 | ×1.000 |

  At O=2, 2000 mm of line commanded by RRF would be recorded as 1000 mm.
- Scope: all shipped configs use O=1; no benchmark or PR #203 result is affected. On a physical machine with O > 1, collector ranges would be off by a factor of O, and the point fit would disagree with the spool search and rough seed by the same factor. The new contract (`physics/autocal_observation.md:29`: "O sets the shared-spool motion scale and buildup") matches the collector but contradicts firmware and Autocal's Python model. hp-sim does not model O, so simulation cannot settle the physical meaning.
- Novelty: earlier sessions (2026-11-11 interactive, 2026-11-19 playback study) noted RRF uses O only for buildup but did not link it to the collector. No test uses O ≠ 1.

## Negative results (the boundary held)

- 216 of 218 local recordings in `hp-sim5/output` project and validate; the other 2 are empty fixtures whose raw files fail the same check. All 16 legacy bootstrap markers verify (read-only).
- Projection drops only unused fields: simulator fields, previous anchors (`m669.A–D/I`, `P`), M666 `A B C E F M P`, force-tuning diagnostics (`edge_knee`, two `edge_samples` fields). No production code reads them. A heuristic cross-check of collector-written keys against Python reads found no admissible field lost.
- No relabelled force fields: `spool_trace.forces_n` has held only M569.4 commands since `c1abb843`; `force_source` other than `commanded` is refused; `raw_angles_zero_tension_deg` holds encoder angles; `sensor_force_n` and `strand_tension_n` are planned/commanded values.
- Live resume validates the raw legacy file (`autocal.py:1004`); the validator checks only observation fields, so malformed `force_observation` content cannot change resume behaviour.
- The collector reads only `R` and `V` from M669.
- Simulator-only acquisition differences: same 30 s settling timeout on both backends; simulation clock only replaces wall clock; `_apply_simulation_defaults` changes only transport flags.
- Winding plumbing: every corrective refit passes `winding_model`; probe and sweep replays share trace rows; no sign or unit error found in `trace_direction_forces_with_sources` or `F/(U·N)` (code reading only, no simulator comparison).
- Other application paths: non-point ellipse gcode matches its anchors; HP5, Skycam, slideprinter labels correct; M666.1 C always has `num_anchors` values (never hits the wrong-count path); PR #203 closed-loop runs applied only M669, so the sibling's Q truncation needs a spool search to occur.

## Known or accepted (not reported)

- Bootstrap digest covers only the refined prefix and rough file, not `config` or `spool_trace` (same as legacy).
- Winding interval rule, equal sharing `F/(U·N)` and the carried proxy are stated in the contract.
- Restart assumes encoders and drums continue unchanged; a resumed headless run starts a fresh world (simulator-fidelity question, not investigated).

## Limitations

Unit-level only; no closed-loop Autocal run; no simulator ground truth for winding. Finding 1's Cartesian and partial-apply rows use deliberately shifted anchor-6 coordinates to show RRF's parse paths; the stock-geometry row is the realistic one. Finding 2's oracle is consistency with firmware, not a physical check of O > 1.

## Suggested follow-ups

1. Use `ABCDIJLO` in `_format_m669_command` and the two plotting scripts; add an 8-anchor formatter test against the RRF host simulator.
2. On any failed write or readback, restore the M669, M666 and M666.1 values read before the write (covers this finding and the sibling Q and wrong-count cases).
3. Settle what O means; align `computeMmPerDegree`, RRF and `WinchSpoolModel`; correct `physics/autocal_observation.md:29`; add a JS-vs-Python encoder-scale test with O ≠ 1.
4. Optionally run a short headless cube-corner Autocal to see whether earlier stages also fail with 8 anchors.
