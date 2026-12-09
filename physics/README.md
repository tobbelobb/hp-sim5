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
| [status.json](status.json) | Package phenomena, validation states, gaps, tests, evidence, milestones and their dependencies |
| [evidence.json](evidence.json) | Evidence and metric definitions |
| [history.json](history.json) | Measurements recorded from research |

Keep these sources truthful. The dashboard is generated from them.

## Work package overview

Each dashboard card answers these questions:

| Line | Source |
|---|---|
| Established | The `**Established:**` line under the work package title |
| Remaining | The `**Remaining:**` line under the work package title |
| Can start | Generated: the package's open milestones whose needs are all done |
| Waiting on | Generated: unfinished milestones of other packages that this package's open milestones need |
| Evidence | Generated from the package's `validation` states |

Keep the Established and Remaining lines to one short sentence each. The work package text below them holds the details. Update them when the work changes.

Issues and PRs are optional. Link them in the work package text when they help.

## Milestones and dependencies

Each package in status.json lists its `milestones`. The dashboard draws them as a graph with one lane per package and an arrow from each milestone to the milestone that needs its result.

```json
{"id": "worn-top-z", "title": "Meet the 1.15 mm worn top-Z target with matched held-contact reversals",
 "state": "open", "gaps": ["A2"],
 "needs": [{"milestone": "S5-S6/material-payout", "provides": "Shared Autocal material payout"}]}
```

| Field | Meaning |
|---|---|
| `id` | Lowercase words joined by `-`, unique within the package |
| `title` | One line of at most 80 characters. The work package text holds the details |
| `state` | `done`, `open` or `deferred` (postponed by decision, such as hardware validation) |
| `gaps` | Optional map gaps and exceptions the milestone addresses |
| `needs` | Optional. `milestone` is `PACKAGE/id`, or a bare `id` in the same package. `provides` says what result is needed |

Only `state` and `needs` are maintained by hand. The generator derives the rest:

- **Can start now:** open milestones whose needs are all done. None of them needs another unfinished milestone, so they can proceed in parallel.
- **Blocked:** open milestones with an unfinished need.
- **Waiting on other packages:** milestones with an unfinished need in another package.
- **Blocking progress:** unfinished milestones that other work needs, ordered by how much work they hold up.
- **Satisfied dependencies:** needs whose milestone is done.

Add a need only when the milestone cannot be completed without the other result. When a milestone is finished, set its state to `done` in the same change; its dependents then become ready. Keep done milestones so satisfied dependencies stay visible.

The generator rejects unknown milestones and gaps, cycles, done milestones with unfinished needs and open milestones that need deferred ones.

`scripts/generate_physics_dashboard.py --dependencies` prints the same lists and a Mermaid graph locally.

The repository is the only source of these dependencies. Do not mirror them as GitHub issue relationships, sub-issues or project fields. Link issues from the work package text.

## Progress measurements

| Track | Data source |
|---|---|
| Simulator accuracy against COPacabana | `physics-benchmark-history` |
| Phenomenon coverage | Git history of the implementation map |
| Autocal parameter accuracy | `benchmark-history` |
| Autocal robustness | Both benchmark history branches |
| Autocal speed | `benchmark-history` |

Package metrics show additional measurements relevant to individual work packages.

Measurements retain their tested revision and measurement protocol. Missing and failed measurements remain visible. Incompatible measurement protocols are not joined into a continuous trend.

## Recording and publishing

CI measures new revisions and stores the results in the benchmark history branches. The dashboard generator combines these histories with the current physics registry and publishes the result to GitHub Pages.

PRs receive a preview containing their candidate results.

Recording and rendering are separate operations, so new measurements can be preserved even when a dashboard render is superseded.

The publishing implementation is in [`scripts/physics_publish.sh`](../scripts/physics_publish.sh).

## Maintenance

Generated dashboard files are not committed. CI renders them after each merge to main and stores the [latest snapshot](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) beside the measurements.

CI runs `scripts/generate_physics_dashboard.py --check` to reject inconsistent references. Running the script without `--check` writes a local copy to the ignored `physics/dashboard.{json,md}`. The source descriptions must still be scientifically accurate.

Register new metrics in `evidence.json`. The benchmark collection scripts supply their measurements.

Historical data can be recovered with `scripts/backfill_autocal_parameters.py` and `scripts/backfill_physics_measurements.py`.

To republish the dashboard without collecting new measurements, use the Physics Completion workflow's `render_only` option.
