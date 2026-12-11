# Autocal hardware observation validation

The calibration reader now admits G-code responses, encoder observations and declared machine parameters. Simulator results are available through separate research recordings. Previous firmware anchors are excluded from winding, probe decisions and anchor fitting. The parameter audit documents which assumptions still affect the result. [Hardware observation contract](../../../physics/autocal_observation.md)

## Closed-loop results

These seven runs cover the original PR revision reviewed at `57e8f333`. [Review follow-up](#review-follow-up) records subsequent validation.

Each case started a fresh headless simulation and its own RRF process. Autocal tuned forces, collected and fit sweeps, chose when to stop, and verified the applied firmware parameters before M500. Scene truth entered scoring after the run. The same HP3 scene and physical parameters were used for the nominal-versus-displaced firmware pair.

| Case | Largest anchor coordinate error | Retained sweeps | Simulated machine time | Stop |
| --- | ---: | ---: | ---: | --- |
| HP3, defaults | 0.30 mm | 6 | 2,907 s | Stable estimate |
| HP3, two probe sweeps requested | 0.29 mm | 6 | 2,919 s | Stable estimate |
| HP3, same probe request and displaced firmware anchors | 0.29 mm | 6 | 2,919 s | Stable estimate |
| HP3, smaller probe steps | 0.28 mm | 6 | 2,938 s | Stable estimate |
| HP3, smaller probe steps and displaced firmware anchors | 0.28 mm | 6 | 2,938 s | Stable estimate |
| HP3, benchmark hysteresis and stick-slip | 2.15 mm | 10 | 4,219 s | Rough-path validation |
| HP5r, benchmark hysteresis and stick-slip | 1.46 mm | 5 | 2,332 s | Good fit |

Compared with the #202 published stress comparison, HP3 used three more sweeps and finished with a smaller anchor error. These runs differ in winding reconstruction and probe scheduling, so the comparison does not isolate either change.

Both HP3 pairs started with different M669 coordinates and produced identical encoder and command histories after normalization of the session identifiers. Within each pair, the rough checks, probe behavior, stop and final M669 matched exactly. With multipliers `2,3,1`, all four probes aborted on held-line encoder drift. With `1.25,1.5,1`, both runs retained four cycles with anti-phase companions, for 32 recorded levels in eight records. Both estimated 19,868.9 N effective span stiffness. Rope and frame compliance remained unseparated, so Autocal applied only the anchors. The reported anchor errors were evaluated against the common simulated scene geometry. The displaced firmware coordinates were deliberately large enough to move one coordinate by 1.7 m. [Readbacks, times and input hashes](closed_loop.json)

These tests establish behavior for the reported simulated scenarios. Physical force realization, startup from other mechanical states, and probe caps on hardware still need physical validation.

## Benchmark history

The audit used the published [benchmark-history snapshot](https://github.com/tobbelobb/hp-sim5/blob/aefdc141606982d6cc42bfd4b9e95ef58403e81e/results.jsonl), the original local benchmark backfill, and the per-parameter enrichment log. Grouping by the runtime commit gives the following.

| Measurement inputs | Successful published rows | Local benchmark backfill |
| --- | ---: | ---: |
| Before the winding replay began reading configured geometry | 218 | 122 successful |
| Winding replay estimates loads using configured anchors | 126 | 0 |
| Winding replay can consume simulator strand tensions | 84 | 0 |
| Simulator stream filter from #202, with configured anchors and simulated probe defaults still active | 6 | 0 |

All 84 successful simulator-force rows are from 14 revisions with all six benchmark cases each. The four underlying firmware presets enable `K0.015 V1` across those revisions and both configured-anchor periods. [#185](https://github.com/tobbelobb/hp-sim5/pull/185) started feeding simulator proximal strand readings to winding replay. The affected published revisions are `3230f661`, `2f337256`, `36dd731c`, `42bd07f7`, `805c7c76`, `a6d10e83`, `ce2e08d4`, `d60e4cdb`, `fceed731`, `08803f12`, `d47d3d08`, `3a48e2d4`, `df232dd1` and `12f6364b`. [#202](https://github.com/tobbelobb/hp-sim5/pull/202) filtered streams marked as simulator state. Its six published rows at `5a1f01b1` still used the older anchor-dependent replay and simulated probe default.

The 261 deduplicated local backfill rows include 139 unsuccessful or unsupported cases. They predate the winding dependency on firmware anchors and #185's simulator force input. Their settings and code remain historical. The 118 per-parameter enrichments recovered scores from existing runs. All 118 matched earlier published rows and none reran a calibration. Older revisions can also differ in their collection and modeling defaults, so passing this audit's ancestry checks establishes only the absence of the targeted winding inputs.

The original #202 closed-loop comparison identified a concrete effect of the input change. On HP3 stress, excluding simulator force streams alone moved the same strategy from 5.96 mm on 16 sweeps to 3.06 mm on 12 sweeps. That matched control still used the preconfigured anchors and simulator probe default. Its evidence remains useful for the specific change it isolated. [Original matched and default comparisons](../session-2026-12-11-autocal-path-validation/report.md#full-pr-against-the-default-calibration)

Keep the historical rows and their scores. A hardware-equivalent frontier requires fresh closed-loop reruns under the new protocol. The affected rows cannot be converted by rescoring their final firmware values, or by stripping the instruments from the same recordings. Those inputs could have changed the trajectory, probe timing, stopping and which parameters were applied. Offline replay of old data is useful as a regression check on the supplied data. CI will report all six benchmark cases on the new protocol. Historical rows and per-parameter enrichment stay on their original revisions.

## Regression checks

The replay regression compares actual fitted anchors and parameter commands, ranked sweep choices, stopping policy decisions and final verified firmware commands for a cleaned recording, a legacy recording carrying force fields, and a version with corrupted or misleading instrumentation and displaced configured anchors. It runs the production CLI against a fake RRF write and readback transport. Separate tests check the collector ingress and native transport clock, command-only winding, probe geometry, and bootstrap hashes. The bootstrap test also shows that changing a legitimate encoder range invalidates the binding.

Each of five temporary mutations made its targeted regression fail. The original source was restored after each run.

| Mutation | Observed failure |
| --- | --- |
| Pass the simulator reply envelope into collection | Expected reply text only. Privileged fields appeared in the returned value. |
| Enable probe steps by default when the transport is simulated | The same request returned an empty probe schedule on hardware and a nonempty schedule in simulation. |
| Read an instrument force stream as winding input | Winding correction changed on the direct two-row fixture. |
| Infer loads from the firmware's existing anchors | The initial replay already used firmware geometry, violating the command-only bootstrap check. |
| Pass a legacy archive directly to calibration | The fit's dataset included the firmware's previous anchor coordinates. |

## Review follow-up

Live restart verifies the original refined sweep prefix and exact rough-file bytes before migrating a legacy marker. Report-only research replay can accept stale legacy hashes and issues no firmware commands. Rough planning, traced compliance, and corrective refits use the fit's frozen winding geometry. Research preflight keeps the raw firmware anchor readback in the run manifest and the simulator's realized torque in the raw transport response.

Five additional mutation runs in an isolated copy failed targeted assertions. They separately skipped each legacy hash, reverted rough planning to command-only winding, computed probe material from the final anchors and home offsets, and imported a research force reader into the ordinary fitter. The PR workflow runs the boundary checks on every pull request. Enforcement at merge time requires repository rules for the status check and code-owner approval.

Three follow-up RRF simulations finished and saved verified firmware parameters. The two HP3 runs with smaller probe steps used the same scene and differed only in starting firmware anchors. Their encoder and command traces match after removing session IDs. They each kept six sweeps, eight probe records and 32 probe levels, returned the same effective span stiffness of 19,868.9 N, and applied the same anchors with a largest coordinate error of 0.28 mm. Stressed HP3 kept ten sweeps, stopped on rough-path validation and reached 2.15 mm. The small-probe pair used the common unmodified preset as its scoring reference. The stressed case used the published scene's anchor coordinates. [Follow-up readbacks and hashes](closed_loop_review.json)

A five-sweep legacy recording kept an exact copy when replay transitioned to live collection and added a sixth sweep to the working dataset. The regression failed before the copy was enabled for recordings longer than the bootstrap. The pinned HP3 stress prefix replay and A14 probe rescore also ran against their archived inputs at their original analysis revisions. [Runner registry](../../pinned_runners.json)

The impaired HP5r smoke test now supplies checked geometry from archived encoder observations to simulate resuming after bootstrap. It recorded two complete force cycles and retained its fit and planning checks. The archived B1 matched-contact replay also reproduced the original force-transfer results at its pinned revision. [B1 reproduction](../session-2026-12-10-b1-matched-contact/report.md#reproduction)

## Reproduction

Run from the repository root with the prebuilt RRF and native solver. Use fresh output paths. The original source was `5a1f01b1` plus the working changes from this PR. Cases from the standard benchmark use its published scene seed and settings. The HP3 probe pair uses the two-sweep opt-in shown below.

```sh
PYTHONPATH=. .venv/bin/python research/output/session-2026-12-11-autocal-path-validation/evidence/closed_loop.py \
  output/autocal-boundary-reproduction hangprinter_3 hangprinter_3_hyst_stickslip hangprinter_5_pulley_reduced_hyst_stickslip

.venv/bin/python autocal/autocal.py --headless-sim --machine-type hangprinter_3 \
  --recording-mode none --patience 8 --compliance-probe --compliance-bootstrap-sweeps 2 \
  --dataset output/autocal-boundary-reproduction/probe/sweeps.json
```

For the displaced pair, use a temporary copy of `RRF/run/vsd/sys/config_hp3.g` as the headless firmware preset. Change only the anchor line to `M669 A0:-3500:-800 B2600:1200:-1250 C-3500:1700:550 D430:-560:3600`. Use the same probe command with `--rrf-config sys/<copy-name>.g`. Score both runs against the original HP3 scene geometry.

To reproduce the smaller probe steps, replace `--compliance-probe` with the raw collector option. Keep the two-sweep cap.

```sh
.venv/bin/python autocal/autocal.py --headless-sim --machine-type hangprinter_3 \
  --recording-mode none --patience 8 --compliance-bootstrap-sweeps 2 \
  --dataset output/autocal-boundary-reproduction/small-probe/sweeps.json \
  --collector-args --compliance-probe 1.25,1.5,1
```
