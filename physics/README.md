# Physics dashboard

The [Physics dashboard](https://tobbelobb.github.io/hp-sim5/physics/) shows our current understanding of the physics, implementation coverage, unfinished work and measured progress.

Our goals and modeling strategy are defined in [PHYSICS.md](../PHYSICS.md).

## Sources of truth

| File | Contents |
|---|---|
| [PHYSICS.md](../PHYSICS.md) | Goals, strategy and phenomenon inventory |
| [Semantic registry](semantic_registry.md) | Physical meanings and conventions |
| [Implementation map](../PHYSICS_implementation_map.md) | Models, coverage, evidence and gaps |
| [Work packages](work_packages/) | Problems to solve and success criteria |
| [status.json](status.json) | Package phenomena, validation states, gaps, tests, evidence, milestones, their dependencies, gap importance and a glossary |
| [evidence.json](evidence.json) | Evidence and metric definitions |
| [history.json](history.json) | Measurements recorded from research |

Keep these sources truthful. The dashboard is generated from them.

## Work package overview

Each dashboard card answers these questions:

| Line | Source |
|---|---|
| Established | The `**Established:**` line under the work package title |
| Remaining | The `**Remaining:**` line under the work package title |
| Ready | Generated: the package's open milestones whose needs are all done, most important first |
| Waiting on | Generated: unfinished milestones of other packages that this package's open milestones need |
| Evidence | Generated from the package's `validation` states |

Keep the Established and Remaining lines to one short sentence each. The work package text below them holds the details. Update them when the work changes.

Issues and PRs are optional. Link them in the work package text when they help.

## Milestones and dependencies

Each package in status.json lists its `milestones`. The dashboard opens with the milestones that are ready to work on, most important first. It then draws every milestone as a graph with one lane per package and an arrow from each milestone to the milestone that needs its result.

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

### Gaps and importance

The `gaps` list in status.json has an entry for every open asymmetry finding (A) and explicit exception (EX) in the [implementation map](../PHYSICS_implementation_map.md), so the graph is exhaustive. Closed gaps need no entry; the map's heading names them.

```json
{"id": "A16", "title": "Rope, frame and drum stiffness limits get mixed up", "importance": 4,
 "why": "Switching off one stiffness also switches off another on some paths. ..."}
```

| Field | Meaning |
|---|---|
| `title` | A plain name for the problem, at most 70 characters |
| `importance` | Required while the gap is open. How much the problem matters if left as it is (see below) |
| `why` | Optional. One or two plain sentences saying why it matters. Keep the scientific meaning of the map text; do not add causes it does not establish |

| Importance | Meaning |
|---|---|
| 5 Critical | Can make a normal setup give wrong results today |
| 4 High | A known error of millimetres, or it blocks a main accuracy goal |
| 3 Medium | A real error or blind spot in some setups |
| 2 Low | A small, bounded or unknown effect that mainly needs evidence |
| 1 Minor | Needs only a recorded decision or a tidy-up |

Importance values are engineering judgements, not measured quantities. Whether a gap is open comes from the map: a finding whose text starts with **Closed**, or an exception whose status starts with *Approved*, is closed. Closing a gap in the map needs no change to its entry; its importance stops counting.

A milestone's importance is the sum of the distinct open gaps it helps close, directly or through open milestones that wait on it. Each gap counts once, so splitting work into more milestones does not raise the score. Ties go to the milestone with more open work waiting on it. Deferred work adds nothing until it resumes. A prerequisite of important work therefore ranks high even if its own gap is minor, and a serious gap with no dependencies still ranks by its own importance.

The `glossary` list explains terms that titles cannot avoid: `{"term": "HP5r", "means": "..."}`. The page shows the explanation on hover or click.

### Derived views

Only the milestone fields above and the gap entries are maintained by hand. The generator derives the rest:

- **Ready:** open milestones whose needs are all done, ordered by importance, with maintainer decisions listed apart. Ready means the results they need exist, not that they can safely run at the same time. Ready milestones whose `touches` overlap are marked; touching no shared path does not prove independence.
- **Blocked:** open milestones with an unfinished need. A deferred need blocks like any other.
- **Waiting on another package:** unfinished milestones with an unfinished need in another package.
- **Holding up other work:** unfinished milestones, including deferred ones, that other work needs. *Makes ready* lists the open milestones whose only unfinished need it is.
- **Dependencies already met:** needs whose milestone is done.

Add a need only when the milestone cannot be completed without the other result. Exploratory work that can use simulator truth or synthetic inputs does not need production observation. A deferred milestone keeps its genuine needs.

When a milestone is finished, set its state to `done` in the same change. Keep done milestones so satisfied dependencies stay visible.

Finishing milestones does not close a gap. A gap or exception closes when the evidence meets the acceptance criteria in its map row, or by a recorded maintainer decision. Until then it stays open and needs an unfinished milestone, which may mean adding one. A deferred evidence milestone, such as EX6 slack evidence, informs the decision without approving the exception.

The generator enforces scientific consistency. It rejects unknown milestones and gaps, cycles, done milestones with unfinished needs, packages that list closed gaps, and open gaps without a package, an importance or an unfinished milestone. Planning and editorial quality only warns: unexplained codes in titles, `touches` paths that no longer exist, and open milestones that serve no open gap.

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

The publishing implementation is in [`scripts/physics_publish.sh`](../scripts/physics_publish.sh).

## Maintenance

Generated dashboard files are not committed. CI renders them after each merge to main and stores the [latest snapshot](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) beside the measurements.

Run `scripts/physics_publish.sh preview output/dashboard-preview` from the repository root to render your current edits with both published benchmark histories. Open `output/dashboard-preview/dashboard.html`. This uses the same rendering step as CI and makes no push or Pages deployment.

CI runs `scripts/generate_physics_dashboard.py --check` to reject inconsistent references. Running the script without `--check` writes a local copy to the ignored `physics/dashboard.{json,md}`. The source descriptions must still be scientifically accurate.

Register new metrics in `evidence.json`. The benchmark collection scripts supply their measurements.

A metric's `scope` is the precise technical record. Its plot shows `title` and `note` instead when given (also per entry in `views`). A view's `means` draws one averaged line per group of series and puts the individual series behind a toggle labelled `details_label`.

Historical data can be recovered with `scripts/backfill_autocal_parameters.py` and `scripts/backfill_physics_measurements.py`.

To republish the dashboard without collecting new measurements, use the Physics Completion workflow's `render_only` option.
