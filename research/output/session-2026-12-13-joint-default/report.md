# Joint Autocal on new Hangprinter calibrations

The command now chooses joint calibration for a new standard HP3, HP4, HP5 or reeved HP5 dataset. The [operator guide](../../../autocal/README.md#sparse-joint-calibration) covers what is measured and when settings can be applied.

## Scope

All runs use the native simulator and simulated RRF. Only the scorer reads the scene coordinates. The controller receives the ordinary [hardware observations](../../../physics/autocal_observation.md). No direct force measurements, simulator pose, spool state or world coordinates enter the fit. There are no physical machine trials here.

The first four pairs use new seeds 19071 through 19074. Each pair shares its scene, firmware and engine hashes. The scene generator varies geometry, scales motor friction by 2.5 and cogging by 1.3, sets stiction speed to 0.2 and gives the line 22% delayed response with 75 s recovery. HP4 and reeved HP5 also have 0.001 N m bearing friction. The control is the previous dense default on revision `5479a4c401d6340a248314d847d0135b82ae52be`. The joint arm uses the same eight-attempt budget and path limits as the previous opt-in procedure. Both use the benchmark patience setting of eight, which only affects dense runs.

Error is the largest absolute coordinate difference in millimetres after aligning the saved M669 readback and the independent reference in the benchmark convention. Time is simulated machine time from startup through application. Controller CPU time is the main Python process, excluding the firmware and physics processes. Positions count all retained measurements, including the initial pass even when dense fitting discards it. Failed attempts add time and winding history but no positions. These are single trials, with no error bars.

## Paired results

Each cell gives dense first and the selected joint setting second (four positions per direction, six on reeved HP5). All eight runs saved anchors. These pairs were used to choose the sampling policy, so they are development results. They cannot establish accuracy on unseen machines.

| Geometry | Largest error (mm) | Machine seconds | Retained positions | Controller CPU seconds | Split difference (mm) |
| --- | ---: | ---: | ---: | ---: | ---: |
| HP3 | 1.144 / 0.405 | 4475 / 1936 | 308 / 64 | 351.4 / 8.7 | 0.82 / 0.96 |
| HP4 | 1.451 / 0.726 | 5070 / 2153 | 280 / 64 | 282.5 / 7.7 | 0.31 / 0.61 |
| HP5 | 2.143 / 0.266 | 2315 / 1556 | 178 / 56 | 55.8 / 5.6 | 3.39 / 1.13 |
| Reeved HP5 | 0.948 / 0.952 | 2165 / 1512 | 180 / 84 | 67.8 / 4.6 | 1.33 / 0.29 |

The selected joint settings reduced total simulated time across these pairs from 14,025 to 7,156 seconds (49%) and used 268 retained positions compared with 946. The largest saved coordinate error across the four pairs fell from 2.143 to 0.952 mm. The first three machines improved. The reeved machine differed by less than the 0.01 mm readback resolution. The two split fits agreed more closely on both five-anchor machines but less closely on HP3 and HP4. The CPU comparison excludes startup in the native engine, and concurrent runs make wall times unsuitable for speed claims.

## Choosing the number of positions

The split check fits alternating steps independently from a common geometry seed and the recorded winding history. It measures internal repeatability. Both halves share the same scale, configuration and load assumptions. Benchmark scoring now uses all paths used by the production fit. Older scores on the profiled file alone are not directly comparable.

Three points per direction leave one half with only the middle point on each leg. Among the four changed machines and six reference cases, three splits could not be estimated. The changed reeved HP5 split differed by 21.88 mm although its saved error was only 1.04 mm. Four positions per direction gave both halves two samples and all four changed machines had a usable split. Denser collection changes movement and load history too. It is not equivalent to adding samples to an existing recording.

| Reference case | Three positions, error (mm) | Four positions, error (mm) | Four positions, split (mm) |
| --- | ---: | ---: | ---: |
| HP3 | 0.550 | 0.552 | 0.87 |
| HP4 | 0.660 | 0.590 | 0.39 |
| HP5 | 0.460 | 0.590 | 0.92 |
| Reeved HP5 | 0.450 | 0.570 | 1.40 |
| HP3 stress | 0.455 | 0.667 | 1.55 |
| Reeved HP5 stress | 0.604 | No write | — |

The stress cases use the repository's existing settings for softer cable, delayed recovery, extra motor friction, stick-slip and, on reeved HP5, bearing friction. Four positions on the reeved stress case exhausted all eight profiled attempts. After 96 retained positions the largest predicted path error was still 0.185 mm. The geometry shift was inside its limit at 1.86 mm. Keeping the separate 0.15 mm prediction limit prevented application.

### Reeved HP5

Six positions passed the same limits on all three reeved machines. The four-position run on the changed geometry had a 0.657 mm error in 1,623 seconds with a 0.34 mm split. On the stress case it could not validate the settings. The choice of six allows three points per direction on both sides of the split and gave consistent estimates across all three tests. It has a real cost on the stress case. The three-position procedure was more accurate there. The six-position result is also worse than the 1.46 mm reported for dense collection in the [earlier study](../session-2026-12-12-autocal-design/report.md), which used a different revision.

| Reeved case at six positions | Largest error (mm) | Split difference (mm) | Machine seconds | Retained positions |
| --- | ---: | ---: | ---: | ---: |
| Stock | 0.470 | 0.21 | 1691 | 84 |
| Changed geometry | 0.952 | 0.29 | 1512 | 84 |
| Stress | 1.744 | 1.00 | 1673 | 84 |

The selected settings gave verified saves and a usable alternating-point comparison on all ten cases. The largest saved coordinate error was 1.744 mm. The hardware gets the same sampling choice as the simulator for its machine type. No setting depends on a scene, simulated friction or knowledge of the reference anchors.

## Additional features

- HP3 with changing pulls saved anchors within 0.34 mm. Its measured profiles used commanded strand targets of 1.417, 2.835 and 1.417 N. The controller tries the higher target only when the force table is feasible.
- HP3 with adaptive probes saved anchors within 0.52 mm. The probe measured an effective stiffness of about 19,889 N. The final four-position run combined adaptive probes and changing pulls, saved anchors within 0.46 mm and estimated about 20,166 N. Both runs left M666 S alone. The shared range correction is never a material measurement.
- HP4 with independently declared rope stiffness saved anchors within 0.58 mm. It kept the declared S and wrote M666.1 C of 0.000321 mm/N on each axis. This checks the command and readback path. It does not establish that the machine has that structural compliance.
- The reeved HP5 reversal run used 21 matched pairs, estimated 0.0040 N loss per wheel and saved anchors within 0.46 mm. The loss is used during fitting only. It does not identify a physical bearing torque.
- Changing the encoder scale or winding configuration between acquisitions now stops the fit. Completion binds the observations and replay settings. The command history includes rejected paths. Standard collection has no access to the simulator force sidecar.

## What failed and what remains

The first HP3 trial on changed geometry retained only two of eight profiled attempts. Repeated bisection approached an endpoint that worked during the initial pass but failed with changing force. After three rejected excursions beyond the same edge, the revised search moves a quarter of the way back from the extreme toward zero. It still drops rejected configurations. The repeated three-position trial passed at 0.79 mm. Initial geometry checks now recover from an explicitly rejected extra sweep too. Motion errors, unstable encoders, missing history or an invalid setup still stop acquisition.

The two layered HP3 attempts both ended without a write. The first stopped at a rejected extra rough path. The second passed the rough check after choosing another path. Its first joint fit failed to converge and the fifth attempted profiled path timed out waiting for encoder stability. A separate ideal test inverts the firmware spool curve for both measured ranges and force tables. Real layered payout and the continuous curve may differ. The joint procedure with nonzero Q remains report-only, limited to O1 with K0 V0 and no probes or matched pairs. The next useful evidence is a measured, stable complete layered run with independent scale and readback checks.

No threshold was relaxed. Every accepted fit still needs at least three profiled paths, 90% inliers, supported geometry when any path is omitted, at most 0.15 mm median prediction error on every omitted path and an effective extension scale from 0.45 to 2.2. At the standard precision the uncertainty limit is 1 mm, the omitted-path limit 3 mm and the shift limit 2 mm. These are local checks. A common length-scale error can pass them all.

The original HP3 pullout investigation in [M8-X3](../../../physics/work_packages/M8-X3.md#hp3-stress-calibration) is still open. These trials change the measurement procedure and do not resolve the physical origin of the earlier change in endpoints. Dense calibration is still needed for old recordings, unknown spool parameters, alternative acquisition models and some research options. No physical machine was calibrated.

## Reproduction and audit trail

[Provenance](provenance.json) maps each batch to a compressed source patch relative to the control commit. The [archive](evidence/runs.tar.xz) contains original recordings, state markers, controller logs, readbacks, trial inputs and results. The [audit](verify.py) produced [40 recorded outcomes](evidence/readbacks.jsonl). It checks readback against the independent reference, checks matched scene and binary hashes, and repeats each successful joint fit from its hardware observations, including the material write decision. The independent-declaration pilot predates the bound options block, so the audit takes that declaration from its recorded invocation. The original controller source is preserved in each patch. Later edits to documentation and tests do not alter the recorded runs.

The development pilot named `joint` is excluded. Its HP3 rejection motivated the planner change. Two processes encountered incompatible Python revisions during a source update, and the HP5 result was superseded. All four comparisons were repeated in frozen directories (`revised` for three positions and `four` for four). The dense controls were started with the original controller. The collector edits during those runs were confined to the unused joint branch. Batches `stock` and `stress` use three positions and `even` uses four. Batch `six` uses six positions per direction on the three reeved cases. Runs before `ready` recorded the new stop reason and verified permanent saves, but the supervisor did not yet recognize that reason as normal completion. The original flags remain in the archive. Fresh `ready`, `release` and `six` jobs test the corrected completion flag, including the requirement for actual parameter application.

Run the replay on Colab or an equivalent worker from the repository root with its Python environment. The archive has no executable controller code.

```sh
study=research/output/session-2026-12-13-joint-default
(cd "$study/evidence" && sha256sum --check sha256.txt)
mkdir -p output/joint-audit
tar -xJf "$study/evidence/runs.tar.xz" -C output/joint-audit
PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv/bin/python "$study/verify.py" output/joint-audit >output/joint-audit.jsonl
```

For fresh collection, use the [single-run driver](run.py) on a worker with the native engine and RRF available. For example, `PYTHONPATH=. .venv/bin/python "$study/run.py" output/trial pair0 --sweep-points 4` runs the changed HP3 case. Use a fresh directory for each arm. The driver imports the earlier [trial harness](../session-2026-12-12-autocal-design/trial.py). The manifest records the engine, firmware and scene digests, and each result records the exact extra arguments. Select the corresponding overlay from the provenance file to reproduce an older arm. Do not mix controller versions in a running job.
