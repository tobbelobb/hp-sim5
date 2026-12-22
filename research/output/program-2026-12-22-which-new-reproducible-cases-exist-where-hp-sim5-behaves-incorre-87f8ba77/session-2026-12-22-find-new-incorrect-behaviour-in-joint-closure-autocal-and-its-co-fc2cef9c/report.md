# Joint-closure Autocal: failure hunt, 2026-12-22

> Reviewed. Where they differ, [review 1](../reviews/review-1/review.md) and the [program agenda](../agenda.md) supersede the severities and wording below. In finding 2 the saved anchors are not loaded after a restart; sending `M501` restores them.

Revision `7b74650b`. HEAD and tracked files did not change. Run the commands from the repository root. `S` is this session directory.

Two new defects, both between an accepted fit and the firmware. One known open defect was measured again and is listed separately.

## 1. A replay with the wrong `--machine-type` is applied and saved (medium-high)

**Trigger:** `autocal.py --machine-type hangprinter_5 --dataset <HP3 recording> --no-collect --collector-args --server <HP5 printer>`.

`.venv/bin/python S/repro/repro_wrong_machine_type_applied.py` (exit 1, [output](evidence/repro_wrong_machine_type_applied.txt))

| Case, real RRF host firmware | Exit code | Largest anchor change | `config-override.g` written |
| --- | --- | --- | --- |
| Expected | nonzero | 0 mm | no |
| HP3 recording declared as HP5, HP5 firmware | 0 | 2983 mm (D) | yes |
| Control: HP3 recording declared as HP3, HP3 firmware | 0 | applied as intended | yes |

HP5's low anchor D goes from (-1900, 0, -280) to (0, 0, 2020), the HP3 top anchor. Anchor I stays at (0, 0, 1900), so the machine now has two top anchors. A, B and C are overwritten too. The error does not scale with noise; it is the difference between the two machines.

The console does not mention the mismatch. A warning goes only to `<dataset>.full_auto.log`, unless `--verbose` is set. A stub firmware also received the HP3 anchors when the recording was declared as `slideprinter`.

**Oracle:** the program's own guard, "Joint recording requires the original machine type" (`autocal/autocal.py:584-585`), and the README instruction to keep the original machine setup when applying a recording.

**Cause:** `autocal/autocal.py:310-314` replaces the requested type with the recorded one (`mismatch="warn"`) inside a block that redirects output to the log. The guard at line 584 then compares the recorded type with itself and can never fire. The guard was added in `6a45e2de`; the override is older.

**Novelty:** not in the earlier agenda, `OSSIFICATION.md`, the implementation map or the topic notes. No test covers a mismatch through the CLI.

**Limits:** needs a user mistake and `--no-collect`. `--research-replay` writes nothing.

## 2. "Saved" anchors are lost at the next restart with every shipped RRF config (medium-high)

**Trigger:** an accepted RRF calibration, then a firmware restart, on a machine whose `config.g` has no `M501`. None of the configs in `RRF/run/vsd/sys/` has one.

`.venv/bin/python S/repro/repro_saved_anchors_lost_on_restart.py` (exit 1, [output](evidence/repro_saved_anchors_lost_on_restart.txt))

| HP3 config | Autocal exit | `saved_parameters_permanent` | Largest coordinate loss after restart (tolerance 0.05 mm) |
| --- | --- | --- | --- |
| Shipped | 0 | true | 120.00 mm (whole correction lost) |
| Control: same file plus a final `M501` | 0 | true | 0.00 mm |

The loss equals the difference between the configured and calibrated anchors.

**Oracle:** the firmware. RRF writes `config-override.g` on `M500` but loads it at boot only through `M501`. It says so in its reply: `M500: No M501 command was executed in config.g`.

**Cause:** `autocal/firmware_apply.py:73` passes that reply through `_gcode_reply_error`, whose pattern (`_autocal_common.py:68`) matches only error, failed, cannot and unable. Line 103 then sets `saved_parameters_permanent`. On the hardware path the reply is kept only in a throwaway dictionary (`autocal.py:501`), so the user never sees it. The README does not mention `M501`.

**Novelty:** no mention of the `M501` requirement for Autocal in the docs, research notes or tests. The headless check that the override file exists passes in this state.

**Limits:** tested on the RRF host build, not a Duet board. A user whose own `config.g` runs `M501` is unaffected.

## Known defect, still open: old recordings count hold error twice

Not counted as new. The [ellipsoid report](../../session-2026-11-20-ellipsoid-autocal/report.md) (section 5.5) found it, `24991efd` fixed the collector, and the report left the loader unrepaired. The README still offers replay of older recordings, and `--no-collect` can apply them.

`.venv/bin/python S/repro/known/repro_legacy_replay_double_counts_hold_error.py` (exit 1, [output](evidence/repro_legacy_replay_double_counts_hold_error.txt))

| Recording (all accepted) | Range error | Anchor error, as recorded / rebased | Omitted path error, as recorded / rebased |
| --- | --- | --- | --- |
| HP3 benchmark | 0.039 mm | 0.88 / 0.13 mm | 0.058 / 0.003 mm |
| HP4 mesh | 0.029 mm | 0.55 / 0.50 mm | 0.016 / 0.010 mm |
| HP5r benchmark | 0.046 mm | 0.99 / 0.49 mm | 0.053 / 0.003 mm |
| HP5r mesh | 0.031 mm | 1.26 / 0.46 mm | 0.033 / 0.003 mm |

"Rebased" measures the errors from the recorded `fixed_lengths`, so target plus error equals the encoder reading. Reading the current collector shows it records targets, so new recordings should be unaffected. I did not run a collection to confirm that.

## Refuted or not raised

- **Stated uncertainty too small.** `max_std_mm` assumes 0.02 mm range noise and ignores the residual size. It is conservative up to 0.02 mm of added noise, about right at 0.035 mm, and at most 1.4 times too small at 0.05 mm, where the inlier check starts rejecting ([numbers](evidence/uncertainty_coverage.txt)). A rigid synthetic HP3 with 0.05 mm noise was worse (median error 1.14 mm, stated 0.35 mm), but its near-infinite rope stiffness removes the force uncertainty a real machine has.
- **Home offset on a low line moves the anchors** (1 mm on A gives 2.6 mm). This is a shift of the home position, which the data cannot distinguish.
- **Mirrored or rotated machines** come out in the documented frame (A on -Y, B on +X, top anchor above the origin).
- **Ctrl-C while an accepted fit is being applied** marks the finished recording as incomplete, so it cannot be replayed. The README tells users to start again after an interruption, so I did not count it.
- **A wrong-length `mm_per_degree`** crashes with `IndexError` instead of a clear message. It needs a damaged file.

## What held

- No accepted fit was wrong on 700 noise-free random geometries (Slideprinter, HP3, HP4, HP5; two splits of rough and profiled paths for the Hangprinters). Many Hangprinter cases stopped at the rough geometry check, so 192 fits were accepted, all within 0.1 mm.
- Reversed sweeps or points gave the same result. Duplicated sweeps or points moved the anchor error by at most 0.03 mm.
- Sign flips, stuck encoders and 1 % scale errors on one motor were never accepted (first and last motor of the HP3, HP4 and HP5 recordings).
- Null, missing or text ranges and bad anchor indices in an HP3 recording were refused. Two damaged inputs were accepted: sensor forces with the sign flipped (anchor error 0.99 mm, against 0.88 mm undamaged) and a doubled `mm_per_degree` (1.45 mm). Both need a hand-edited file, so I did not raise them.
- On real RRF, `M669`, `M666 S V F` and `M666.1 C` survived a restart when `M501` was present (HP3, HP5r, Slideprinter). A failed `M500` rolled back `M669` and `M666` on HP3 ([output](evidence/apply_restart_rollback_real_rrf.txt)).

## Not covered

- Live or headless collection, force tuning and the JavaScript collector, beyond reading parts of the code.
- Spool-trace replay with `V1`, compliance probes, matched pairs and positive buildup in the fit.
- Cube-corner and skycam machines: the joint estimator refuses them.
- Slideprinter fault injection, swivel anchors and Klipper replay.
- Physical hardware.

## Exploration scripts

`evidence/scripts/` holds the scripts behind the "held" and "refuted" sections. They are a record, not reproducers: several import each other from `/tmp/ac-hunt`, which is deleted. Copy the directory there to rerun them. `e7`/`e8` are the random geometries, `e4` the damaged recordings, `e9` the damaged fields, `e14` the uncertainty check and `e12` the firmware round trip.
