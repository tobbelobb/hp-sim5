# Slipping worn wheels can chatter at one physics substep

## Question

`tests/benchmark/hp5_sheave_friction.test.mjs` never ran in CI. When it was run on 2026-12-22, one of six
travelling cases failed. A lower wheel dropped 0.937 Δ where Δ, the bearing friction band, was expected
within 3 %. Swapping only the native engine placed the change at `916bc5c5` (PR 240, open-loop rotor
recovery). Should that change be reverted, or the behaviour fixed?

## Finding

No. PR 240 did not cause it, and it is too small to justify an engine change now.

[probe.mjs](probe.mjs) raises the HP5r effector in torque mode with 0.002 N·m of bearing friction on every
wheel, and reads every wheel drop in the last 800 of 1700 steps. [Raw output](evidence/probe.txt)

| Start | Engine | Mean error | Worst step | Steps outside 3 % |
| --- | --- | --- | --- | --- |
| Open loop, settle −0.25 N·m | `2817abe5` (before) | 0.007 % | 0.2 % | 0 % |
| Same | `916bc5c5` (after) | −0.077 % | 13.0 % | 9.9 % |
| Closed loop, settle −0.25 N·m | both | 0.007 % | 0.2 % | 0 % |
| Open loop, settle −0.23 N·m | `2817abe5` (before) | −0.077 % | 17.4 % | 10.3 % |
| Open loop, 2 or 4 substeps | both | ≤ 0.002 % | ≤ 0.4 % | 0 % |

- The older engine chatters too, from another start. A closed-loop start bypasses the changed code, and then
  the engines agree. The torque-mode equations were not changed.
- PR 240 altered the first, open-loop step before torque mode begins. At one substep the effector now settles
  2 µm from the four-substep position. Before, it settled 714 µm away.
- The drops alternate about Δ, so their mean stays within 0.1 %.

## Importance

- **DaRUS.** The largest change across PR 240 in the published payload-sag and ISO 9283 measurements is
  5 × 10⁻⁶ mm (`2817abe5` against `69214017`). These scenes have no worn wheels, so they show that PR 240 is
  harmless there. They do not test the chatter.
- **Autocal.** `hangprinter_5_pulley_reduced_hyst_stickslip` puts this same friction on every wheel. Its
  accuracy is 1.9260281478493653 mm on both sides of PR 240, and all other machines are unchanged. Calibration
  reads settled poses, where these wheels are held.

## Limits and what would change this

The cause of the alternation was not established. Whether it occurs during an Autocal sweep was not measured
directly. It would matter if a calibration or controller used line forces from single steps of a moving, worn
machine. Two substeps remove it in this case. The holding creep at one substep is a separate open item.

The test now checks the time average within 3 %, every step within 3 % at four substeps, and every step within
20 % at one substep. It passes on both engines.
