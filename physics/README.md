# Physics dashboard

The [Physics dashboard](https://tobbelobb.github.io/hp-sim5/physics/) shows our current understanding of the physics, implementation coverage, unfinished work and measured progress.

Our goals and modeling strategy are defined in [PHYSICS.md](../PHYSICS.md).

## Sources of truth

| File | Contents |
|---|---|
| [PHYSICS.md](../PHYSICS.md) | Goals, strategy and phenomenon inventory |
| [Semantic registry](semantic_registry.md) | Physical meanings and conventions (enforced by T0 invariants in `tests/python/test_semantic_invariants.py` and `src/wasm/cable_solver/tests/semantic_invariants.rs`) |
| [map.json](map.json) | Structured source of truth for phenomena, coverage marks, asymmetries (`A*`) and exceptions (`EX*`); generates [PHYSICS_implementation_map.md](../PHYSICS_implementation_map.md) via `scripts/generate_physics_map.py` |
| [Work packages](work_packages/) | Per-package engineering details, problems to solve and success criteria |
| [status.json](status.json) | Package phenomena, validation states, gaps, tests, evidence, milestones, their dependencies, measured gap ablations and a glossary |
| [evidence.json](evidence.json) | Evidence and metric definitions |
| [history.json](history.json) | Measurements recorded from research |

Keep these sources truthful. The dashboard is generated from them.

## Work package overview

Each dashboard card answers these questions:

| Line | Source |
|---|---|
| Established | The `**Established:**` line under the work package title |
| Remaining | The `**Remaining:**` line under the work package title |
| Ready | Generated: the package's open milestones whose needs are all done, most error removed first |
| Waiting on | Generated: unfinished milestones of other packages that this package's open milestones need |
| Evidence | Generated from the package's `validation` states |

Keep the Established and Remaining lines to one short sentence each. The work package text below them holds the details. Update them when the work changes.

Issues and PRs are optional. Link them in the work package text when they help.

## Milestones and dependencies

Each package in status.json lists its `milestones`. The dashboard opens with the milestones that are ready to work on, largest measured error first. It then draws every milestone as a graph with one lane per package and an arrow from each milestone to the milestone that needs its result.

```json
{"id": "worn-top-z", "title": "Worn pulleys: find the top anchor height within 1.15 mm from measured forces",
 "state": "open", "gaps": ["A2"], "touches": ["autocal/range_model.py", "autocal/contact_observation.py"],
 "needs": [{"milestone": "M8-X3/distal-legs", "provides": "Observed distal-leg forces in place of simulator truth"}]}
```

| Field | Meaning |
|---|---|
| `id` | Lowercase words joined by `-`, unique within the package. The full ID `PACKAGE/id`, such as `L1-L3-S3-S4/scene-initialization`, is unique in the repository. Use it when you refer to a milestone |
| `title` | One plain line of at most 80 characters. Prefer plain words; plain must not mean less exact. The generator warns about codes that are not phenomenon IDs, gap IDs or `glossary` terms. The work package text holds the details |
| `state` | `done`, `open` or `deferred` (postponed by decision, such as hardware validation) |
| `gaps` | Map gaps and exceptions the milestone helps close. Every open gap and exception of the package needs an unfinished milestone that lists it |
| `touches` | Optional. Repository files or directories the milestone will likely change. Leave it out while the scope is unknown; use `[]` when no existing file should change. Ready milestones that list the same paths are flagged as possible conflicts. The flag is advisory |
| `decision` | Optional, `true` for a maintainer decision, such as approving an exception. Agents can gather evidence and recommend, but do not decide. The dashboard lists these apart from agent work |
| `needs` | Optional. `milestone` is `PACKAGE/id`, or a bare `id` in the same package. `provides` says what result is needed |

One milestone may serve several gaps, and a gap may need several milestones. Do not split a simple gap into several milestones when one would do.

### Gaps, measured ablations and stopping rule

The `gaps` list in status.json has an entry for every open asymmetry finding (A) and explicit exception (EX) in the [implementation map](../PHYSICS_implementation_map.md), so the graph is exhaustive. Closed gaps need no entry; the map's heading names them.

```json
{"id": "A2", "title": "Worn pulleys distort the top anchor height",
 "ablation": {
   "status": "measured", "metric": "autocal_anchor_mm", "noise_mm": 0.50,
   "sensitivity_mm": 1.32, "removed_mm": 1.32,
   "basis": "Matched refits of one worn HP5r recording: true strand loads cut worst-anchor error from 1.743 to 0.423 mm.",
   "source": "b1-matched-contact"
 },
 "why": "With worn pulleys, the top anchor height was off by more than 2 mm in the last live trial."}
```

| Field | Meaning |
|---|---|
| `title` | A plain name for the problem, at most 70 characters |
| `ablation` | Required while the gap is open. Two measurements in millimetres on one benchmark `metric`, with its `noise_mm`, a one-line `basis` and a `source` in `evidence.json`. `status` is `"measured"` or `"unmeasured"` |
| `sensitivity_mm` | How far the result moves when the effect is toggled, for better or worse. It bounds what the gap can matter. It does not show that closing the gap helps |
| `removed_mm` | Error a correction took off in a matched comparison: same recording or run settings, before and after. Negative when the tested correction made the error worse. A regression between two revisions counts as sensitivity until a correction recovers it. `null` when none has been tested, or when the scored model already has the effect |
| `counted_with` | Optional. Another gap whose number comes from the same comparison, so that both count once |
| `why` | Optional. One or two plain sentences saying why it matters. Keep the scientific meaning of the map text; do not add causes it does not establish |

| Benchmark metric | Noise floor | Basis |
|---|---|---|
| `held_out_error_mm` | `0.50 mm` | Calibrated held-out COPacabana RMS (PlaneA / CircPath); FARO repeat scatter is 0.40–0.70 mm and CI margin is 0.50 mm |
| `print_accuracy_mm` | `0.10 mm` | Paired HP4 Print Logo nozzle-tip RMS; matches the approved EX1 payout bound and cross-firmware round-trip tolerance |
| `autocal_anchor_mm` | `0.50 mm` | Autocal worst-anchor error (translates ~1:1 to print positioning); matches robustness pass margin and split-fit repeatability |

**Stopping rule:** if a gap's sensitivity is below its benchmark noise floor (`sensitivity_mm < noise_mm`), defer its milestones and stop adding model granularity for it unless new evidence or a larger operating envelope pushes it above the noise floor. Run [`scripts/reference_data/ablate_physics_gaps.mjs`](../scripts/reference_data/ablate_physics_gaps.mjs) to measure or refresh print-accuracy and COPacabana held-out ablations.

Whether a gap is open comes from the map: a finding whose text starts with **Closed**, or an exception whose status starts with *Approved*, is closed. Closing a gap in the map needs no change to its entry; its numbers stop counting.

Milestones rank by `removed_mm`, summed over the distinct open gaps they help close, directly or through open milestones that wait on them. Amounts below the noise floor count as zero. Each gap counts once, and so does each comparison shared through `counted_with`, so splitting work or evidence does not raise the score. Milestones with sensitivity alone come next, shown as `±` and ordered by their largest sensitivity, then those with unmeasured gaps. Ties go to the milestone with more open work waiting on it. Deferred work adds nothing until it resumes.

To move a gap up from sensitivity alone, test a correction and score it before and after on the same benchmark.

The `glossary` list explains terms that titles cannot avoid: `{"term": "HP5r", "means": "..."}`. The page shows the explanation on hover or click.

### Derived views

Only the milestone fields above and the gap entries are maintained by hand. The generator derives the rest:

- **Ready:** open milestones whose needs are all done, ordered by error removed, with maintainer decisions listed apart. Ready means the results they need exist, not that they can safely run at the same time. Ready milestones whose `touches` overlap are marked; touching no shared path does not prove independence.
- **Blocked:** open milestones with an unfinished need. A deferred need blocks like any other.
- **Waiting on another package:** unfinished milestones with an unfinished need in another package.
- **Holding up other work:** unfinished milestones, including deferred ones, that other work needs. *Makes ready* lists the open milestones whose only unfinished need it is.
- **Dependencies already met:** needs whose milestone is done.
- **Deferred (below noise floor):** milestones stopped automatically under the stopping rule because every gap they serve has a sensitivity below its benchmark noise floor.

Add a need only when the milestone cannot be completed without the other result. Exploratory work that can use simulator truth or synthetic inputs does not need production observation. A deferred milestone keeps its genuine needs.

When a milestone is finished, set its state to `done` in the same change. Keep done milestones so satisfied dependencies stay visible.

Finishing milestones does not close a gap. A gap or exception closes when the evidence meets the acceptance criteria in its map row, or by a recorded maintainer decision. Until then it stays open and needs an unfinished milestone, which may mean adding one. A deferred evidence milestone, such as EX6 slack evidence, informs the decision without approving the exception.

The generator enforces scientific consistency. It rejects unknown milestones and gaps, retired 1–5 importance scores, cycles, done milestones with unfinished needs, packages that list closed gaps, and open gaps without a package, a valid ablation record or an unfinished milestone. Planning and editorial quality only warns: unexplained codes in titles, `touches` paths that no longer exist, open milestones that serve no open gap, and open non-decision milestones whose gaps are all below the noise floor.

`scripts/generate_physics_dashboard.py --dependencies` prints the ready list, a Mermaid graph and the other lists locally.

The repository is the only source of these dependencies. Do not mirror them as GitHub issue relationships, sub-issues or project fields. Link issues from the work package text.

### Coverage by physical evidence

Coverage counts the phenomena each layer models. The dashboard splits every count by the physical evidence for the phenomenon in the overview matrix's Evid. column: real data (M or R), literature (L), or no physical evidence (S or none). Simulation alone is not physical evidence. This is evidence that the effect exists and matters, not validation of each layer's implementation; the package validation states record that. Aim for modelled effects with real-data evidence, not coverage alone.

<a id="progress-and-benchmark-history"></a>
## Progress measurements

| Track | Data source |
|---|---|
| Simulator accuracy against COPacabana (headline: calibrated on one PlaneA run, scored blind on 7 PlaneA + 8 CircPath runs) | `physics-benchmark-history` |
| Phenomenon coverage | Git history of the implementation map |
| Autocal parameter accuracy | `benchmark-history` |
| Autocal robustness | Both benchmark history branches |
| Autocal speed | `benchmark-history` |

Package metrics show additional measurements relevant to individual work packages.

Calibration accuracy and speed include all six benchmark cases. The speed plots show machine time,
time to reach 2 mm anchor accuracy, CI computer time, and the number of measurement sweeps.

Autocal history marks changes in the observations used during calibration. Early winding fits used configured anchors. Later runs also used simulator rope tensions for a period. Current runs use firmware replies and encoder-based estimates. The older data remain available in the plots and history. [Protocol audit](../research/output/session-2026-12-11-autocal-observation-boundary/report.md#benchmark-history)

Measurements retain their tested revision and measurement protocol. Missing and failed measurements remain visible. Incompatible measurement protocols are not joined into a continuous trend.

## Recording and publishing

CI measures new revisions and stores the results in the benchmark history branches. The dashboard generator combines these histories with the current physics registry and publishes the result to GitHub Pages.

PRs receive a preview containing their candidate results.

Recording and rendering are separate operations, so new measurements can be preserved even when a dashboard render is superseded.

[`scripts/physics_publish.sh`](../scripts/physics_publish.sh) saves the dashboard. After successful main CI and its final render, [Publish Pages](../.github/workflows/pages.yml) ships that snapshot, the demos and the simulator together. Run `./deploy.sh` from a clean, current main checkout to republish manually using the GitHub CLI.

## Maintenance

Generated dashboard files are not committed. CI renders them after each merge to main and stores the [latest snapshot](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) beside the measurements.

Run `scripts/physics_publish.sh preview output/dashboard-preview` from the repository root to render your current edits with both published benchmark histories. Open `output/dashboard-preview/dashboard.html`. This uses the same rendering step as CI and makes no push or Pages deployment.

CI runs `scripts/generate_physics_dashboard.py --check` to reject inconsistent references. Running the script without `--check` writes a local copy to the ignored `physics/dashboard.{json,md}`. The source descriptions must still be scientifically accurate.

Register new metrics in `evidence.json`. The benchmark collection scripts supply their measurements.

A metric's `scope` is the precise technical record. Its plot shows `title` and `note` instead when given (also per entry in `views`). A view's `means` draws one averaged line per group of series and puts the individual series behind a toggle labelled `details_label`.

Historical data can be recovered with `scripts/backfill_autocal_parameters.py` and `scripts/backfill_physics_measurements.py`.

To republish the dashboard without collecting new measurements, use the Physics Completion workflow's `render_only` option.
