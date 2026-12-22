# Strain storage tuning during G28

## Question

With spool history compensation on, RepRapFirmware and Klipper correct line lengths for the strain stored in the rope on each drum (S5/S6). They need to know how tightly each part of that rope was wound. Rope that was on the drums at switch-on has an unknown history. Can encoder homing (G28) leave the history in a known state without making G28 slower? How far does that known state reach? Is the commanded force (statics) good enough to record the winding, or do the firmwares need dynamics (EX4)?

## What was tried

All runs are simulations. The real firmware ran against the hp-sim-3d physics through the simulated ODrive link: the RRF host build, and Klipper in batch mode. The machines were HP3, HP4 and HP5 on the unlayered scenes with their standard profiles, which enable `V1` storage compensation. The tuning was implemented in both firmwares (see `evidence/klipper.patch` and `evidence/rrf.patch` against the revisions in `provenance.json`):

- With compensation on, homing restarts the history with empty stacks, uncertain.
- Every 20 ms tick it commits the encoder interval at the static storage law of the force it commanded in the previous tick.
- The search sees rest-length turns. Rope below the recorded coils counts at the storage law of the hold force.
- At hand-over the history is moved to the found pose. The uncertain flag clears when G28 ends well.
- A later commit that pays out more material than the stack holds sets the flag again.

Rope history before G28 was varied through `cablePath:initialStorageTension` (prewind 0, 20 and 40 N per strand). The firmware assumes 0 N (S6 default) for rope it did not wind itself.

Some comparisons used temporary hooks that the final patches do not contain:

- **`HP_TUNING_OFF`** (environment): in Klipper's `winch_homing_alloc`, set `h->tuning = 0` when it is set, so that the old behaviour runs. It was used for the `off` rows in `evidence_klipper.jsonl` and `far_matrix.jsonl`.
- **`HPH_REACH_SCALE`**: scaled the homing loop or added a second lap in `hangprinter_homing.h`. It was used for `reach_matrix.jsonl` and `two_pass.jsonl`.

Reproducing those rows needs the hook re-added. Everything else runs at the recorded revisions with the patches applied.

## Findings

**No cost in time or accuracy.** `evidence_klipper.jsonl` has 18 pairs, tuning off against on, over HP3, HP4 and HP5, prewind 0/20/40 N and centred or (150, −100) starts.
- The torque-mode time differs by at most 0.04 s.
- The search error (found pose against simulator truth) differs by at most 0.11 mm.
- The error at Z 20 after homing differs by at most 0.15 mm.
- RRF (`evidence_rrf.jsonl`, tuning on): 3.3–4.0 s in torque mode, with errors similar to Klipper.

Far from the origin, compensating with the recorded history gives the same error as counting all rope at the S6 prior. Within 0.1 mm at Z 400, at (−250, 150, 60) and at (200, 200, 5) on HP4 and HP5 (`far_matrix.jsonl`). This compares two firmware treatments under the same unknown history.

**What paying out older rope costs.** `floor_error.py` homes, settles at Z 20, then goes out to Y 280, where line A lets out rope from before G28. It comes back and settles at Z 20 again (`floor_error.jsonl`, both firmwares, HP4 and HP5). Old rope wound at 0 N matches the firmware's `M666 Z0` assumption and is the control. Its round trip moves the nozzle by 0.09–0.11 mm, from effects other than the old rope. Old rope wound at 20 N adds 0.04–0.10 mm to that; at 40 N it adds 0.09–0.19 mm. This is the error the sticky uncertain flag warns about.

**What it does not fix.** The search itself cannot tell how tightly the old rope was wound. The found origin moves with the old winding tension in both firmwares and on all three machines, independent of the tuning:
- prewind 0 N: about 0.02–0.44 mm in XY
- prewind 20 N: 0.47–1.29 mm
- prewind 40 N: 1.16–2.48 mm

A second search lap, on rope that the first lap wound at a known pull, removes that bias (`two_pass.jsonl`). At 20 N it brings HP4 from (0.74, 0.12) to (0.04, −0.17) mm, HP3 from (1.04, 0.46) to (−0.03, 0.10) and HP5 from (0.50, 0.43) to (−0.05, 0.10). It costs 3.1–3.7 s of torque mode. A larger single loop (`reach_matrix.jsonl`, 1.5× and 2× reach) costs 1.2–3.0 s and does not remove the bias. The tuning keeps the single lap; a second lap is an option for later.

**Reach of the known state.**
- **Lower lines.** During the search they get 155–254 mm longer than at the origin (`search_line_out.txt`).
- **Top line.** It never gets longer than at the origin, unless G28 starts further out.
- **HP4, centred start** (`reach_flag.jsonl`):
  - The flag stays clear at Z 500. It is set at Z 700.
  - At Z 0.3 the flag stays clear at X 80 and Y −80. It is set at X 120, Y 120 and Y −160, where the top line lets out older rope.
- **Lift.** A vertical lift lengthens a lower line by about H²/2r for an anchor r away, so 300 mm gives only about 66 mm on HP4. With `strain_tuning_height: 900` the flag stays clear at Z 700. At Z 900 it is set, a fraction of a millimetre beyond the lift. A 700 mm lift takes about 4.6 s, up and down, in both firmwares. During it the lower lines carried at least 3.4 N and the top line at least 1.1 N.
  - A review found that the first RRF version sent each leg of the lift as one segment. On a vertical move the lower line lengths are not linear in Z, so interpolated motor positions would have slackened them by up to about 27 mm halfway up a 700 mm lift. Both legs are now segmented, and a height above `M208` Z or out of reach is skipped with a warning. Klipper plans its moves per step and was not affected.
- **Flag check** (`flag_check.py`): both firmwares, HP4 and HP5, with and without a 300 mm lift. The flag is clear after G28, after Z 250 and back, and after Z 450 and back.
- **Slow tests** in `tests/python/test_homing.py` repeat this. One move at Y 280 sets the flag; with a 700 mm lift the flag stays clear after Z 650.

**Statics suffice for recording the winding (EX4).** `winding_tension.py` integrates, over rope that goes onto each drum during one traced Klipper HP4 G28, the stored-strain deficit (T/EA per strand) from the commanded force against the true proximal strand tension (`winding_tension_hp4.json`).

| Axis | Rope left on the drum (mm) | True deficit (mm) | Static error (mm) | Median true/commanded tension |
| --- | --- | --- | --- | --- |
| A | 763 | 0.173 | +0.064 | 1.04 |
| B | 763 | 0.209 | +0.031 | 1.00 |
| C | 944 | 0.252 | +0.053 | 0.93 |
| D | 127 | 0.004 | +0.001 | 0.70 |

Divided by the axis' mechanical advantage times lines, the error is 0.002–0.016 mm of line length at the mover. That is a line-length equivalent, not a measured nozzle error; a forward transform of the per-line errors would give the Cartesian effect. Statics overestimate the deficit by about a third relative. The lower true tension is consistent with friction between motor and drum, but this run does not isolate the cause. Dynamics would matter only for much softer or flattening rope, or much harder pulls.

## Scope and limitations

- Simulation only, with the simulator's rope, drum and friction models. Nothing has run on a real machine.
- Prewind tension stands in for unknown history. Real old rope may vary along its length.
- The recorded tension is the commanded one, at ticks of 20 ms. The analysis covers one HP4 run for statics against truth.
- The uncertain flag is advisory, and nothing reads it automatically. The first layer of a wide print usually sets it through the top line. In these simulations the error behind it was 0.04–0.19 mm for 280 mm of older rope wound 20–40 N tighter than assumed.
- Klipper batch mode generates steps lazily. Status reads need a flush first; the tests use `M666 A1`, which calls `_wait_for_winch_moves`.

## What would change the conclusion

- Hardware traces where the commanded and true winding tension differ by much more than the simulated friction does.
- Rope with large flattening (`K`), or rope much softer than EA 20 kN.
- A machine where the top line runs at a shallow angle.

Any of these could make dynamics, or a second lap, worth their cost.

## Reproduce

From the repository root, with the patches applied at the recorded revisions and the RRF host build made (`.venv/bin/python scripts/build_test_artifacts.py rrf`):

```sh
D=research/output/session-2026-12-22-strain-storage-tuning/evidence
JOBS=8 .venv/bin/python $D/tuning_matrix.py hp3,hp4,hp5 0 0,20,40 0:0:0,150:-100:0 klipper
JOBS=8 .venv/bin/python $D/tuning_matrix.py hp3,hp4,hp5 0 0,20,40 0:0:0,150:-100:0 rrf
.venv/bin/python $D/reach_flag.py
.venv/bin/python $D/flag_check.py klipper,rrf hp4,hp5
.venv/bin/python $D/winding_tension.py hp4
.venv/bin/python $D/floor_error.py rrf,klipper hp4,hp5 0,20,40
.venv/bin/python -m pytest -m slow tests/python/test_homing.py -k strain
```

Node v24.14.1. The film on hangprinter.org/homing comes from an RRF HP4 run of the same kind (see `human_docs/film.md`).
