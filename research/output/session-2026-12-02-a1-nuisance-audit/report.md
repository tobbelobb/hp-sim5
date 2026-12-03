# A1 audit: autocal-only nuisance terms

Date: 2026-12-02. Branch `physics/a1-nuisance-cleanup`, base `43f90d03`.

## Question

A1 in [PHYSICS_implementation_map.md](../../../PHYSICS_implementation_map.md#a1) asks two things of each autocal-only nuisance term:
- Does it have a simulator model and an approved "measurement-only nuisance" exception?
- If not, should it be removed?

The terms audited:
- the VarPro blocks `ripple`, `hyst`, `dir_fric`, `creep`, `rw_creep` and `alpha_split`;
- `--fit-sensor-force-offset`;
- `--adapt-friction-force-floor`;
- `--compliance-estimator transient`.

## Method

1. **Live selections.** Count the `blocks=` lines in `sweeps.full_auto.log` for every preserved experiment in the experiments drive. That gives 366 fits.
2. **Offline ablation.** Run [replay_varpro_blocks.py](replay_varpro_blocks.py) at `43f90d03`. It refits every prefix of 4 or more sweeps with the production pose fit plus VarPro.
   - Each prefix is fitted once with every block allowed (`full`).
   - It is then refitted once per selected block, with that block disabled (`no_<block>`).
   - The score is the worst-coordinate anchor error against the truth (`acc_mm`).
   - Raw rows are in [replay_results.jsonl](replay_results.jsonl): 61 prefixes from 11 runs. Two cancelled runs had no final firmware state and were skipped.
3. **Historical flag runs.** Read the #146 ablation in [session-2026-12-01-timeseries-compliance-sysid/REPORT.md](../session-2026-12-01-timeseries-compliance-sysid/REPORT.md).

**Limitation.** In the 4 HP3 runs, VarPro declined every replay fit (`blocks: null`, 21 prefixes). The replay starts from the final firmware anchors with k = applied `M666 S` / initial S, and VarPro's acceptance check then rejects its result. The live HP3 fits used the compliance-probe k and did select blocks (for example `k,creep` 6 times in `e2e-hyst-stickslip`). So all replay evidence below comes from the 7 HP5r runs (40 prefixes).

Every replayed dataset injects h = 0.35 hysteresis with **90 s recovery**. None injects permanent creep.

## Live selections (366 fits)

| Blocks | Fits |
| --- | --- |
| k | 165 |
| k, ripple | 110 |
| k, creep | 54 |
| k, ripple, alpha_split | 20 |
| k, hyst | 16 |
| k, ripple, dir_fric, creep | 1 |
| anything with rw_creep | 0 |

## Replay ablation (fits where `full` selected more than `k`)

`acc` is in mm.

| Run, sweeps | full blocks | full acc | Arm without one block: blocks, acc |
| --- | --- | --- | --- |
| hp5r-nominal 4 | k, ripple | 0.605 | no_ripple: k, 0.832 |
| hp5r-nominal 5 | k, ripple | 0.634 | no_ripple: k, 0.859 |
| hp5r-nominal 6 | k, ripple, alpha_split | 1.240 | no_alpha_split: 1.139; no_ripple: k, 0.912 |
| abl-hyst-only 4 | k, ripple, dir_fric, creep | 4.492 | no_dir_fric: k, ripple, hyst, 3.757; no_creep: 2.196; no_ripple: k, 4.129 |
| abl-motor-fric-only 4 | k, ripple | 0.585 | no_ripple: 0.941 |
| abl-motor-fric-only 5 | k, ripple | 0.794 | no_ripple: 0.429 |
| fric-offset-floor 4 | k, ripple | 1.074 | no_ripple: 1.203 |
| fric-offset-floor 5 | k, ripple | 0.655 | no_ripple: 0.760 |
| fric-offset-floor 11 | k, hyst | 1.639 | no_hyst: k, 2.942 |
| fric-offset-floor 12 | k, creep | 2.230 | no_creep: k, hyst, 1.594 |
| fric-offset-floor 13 | k, creep | 2.677 | no_creep: k, hyst, 1.845 |
| fric-offset-only 4 | k, ripple, creep | 2.200 | no_creep: k, ripple, dir_fric, 1.538; no_ripple: k, 1.251 |
| fric-offset-only 10 | k, creep | 2.152 | no_creep: k, hyst, 1.934 |
| fric-offset-only 11 | k, hyst | 1.280 | no_hyst: k, 2.264 |
| fric-offset-only 12 | k, hyst | 1.359 | no_hyst: k, 2.262 |
| fric-offset-only 13 | k, creep | 1.512 | no_creep: k, hyst, 1.939 |
| fric-offset-only 14 | k, creep | 1.898 | no_creep: k, hyst, 1.947 |
| post3-hp5r 4 | k, ripple | 0.571 | no_ripple: 0.627 |
| post3-hp5r 5 | k, ripple | 0.705 | no_ripple: 0.790 |

In the other 21 HP5r prefixes, `full` selected only `k`. That includes all 13 `impaired-default-head` fits, the only default-flag run of the stick-slip scenario.

Summary per block. A negative change means the block helps.

| Block | Selected (replay) | Block helps | Median acc change from the block |
| --- | --- | --- | --- |
| ripple | 11 | 7 | −0.09 mm. The sweep rms falls about 5× (0.03 → 0.006 mm). |
| hyst | 3 | 3 | −0.98 mm |
| creep | 7 | 2 | +0.64 mm. It mostly takes the place `hyst` would have had. |
| dir_fric | 1 | 0 | +0.74 mm |
| alpha_split | 1 | 0 | +0.10 mm |
| rw_creep | 0 | — | — |

## Audit and decisions

| Item | Simulator model | Used in recorded runs | Benefit | Kind of property | Decision |
| --- | --- | --- | --- | --- | --- |
| `ripple` | M6 cogging in `motors()`, `engine.rs`, all modes | 131 of 366 live fits | Better in 7 of 11 replay fits, median −0.09 mm | Motor. It biases force only in torque-mode collection. | Keep; **Proposed EX7** |
| `alpha_split` | M8 emerges from M3–M6 and B1 | 20 live fits | One replay fit: +0.10 mm. It also gives the gravity-separated EA when no probe ran. | Measurement (commanded vs realised force) | Keep; **Proposed EX8** |
| `hyst` | L6 `elongation_hysteresis()`, world-global, injection only | 16 live fits | Better in 3 of 3, about 1 mm | Line. It acts while printing. | Keep pending a physical model, **A12** |
| `creep` | L7 = L6 with recovery 0 | 55 live fits | Worse in 5 of 7, median +0.64 mm; no creep-true dataset exists | Line. It acts while printing. | Keep pending a physical model, **A12**. Test it with permanent creep injected, or remove it. |
| `dir_fric` | Stand-in for M4 (`motors()`) and B1 (`bearing:frictionTorque`) | 1 live fit | That fit was 0.74 mm worse | Machine | **Removed** |
| `rw_creep` | None (no sudden stretch jumps) | 0 | — | — | **Removed** |
| `--fit-sensor-force-offset` | Stand-in for B1/M8 | 2 runs (`fric-offset-only`, `fric-offset-floor`) | 14 sweeps, 1.90 mm, against 9 sweeps and 1.67–1.86 mm for the settled baseline | Machine | **Removed** |
| `--adapt-friction-force-floor` | Stand-in for M4/B1 | 1 run (`fric-offset-floor`) | 13 sweeps, 2.68 mm. Lower-anchor rms fell, but the worst anchor got worse. | Machine | **Removed** |
| `--compliance-estimator transient` | L6 | #146 runs | 2.18 mm in 12 sweeps against 1.67–1.86 mm in 9 for `settled` | Line (diagnostic) | Keep opt-in, under **A12** |
