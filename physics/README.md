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
| [status.json](status.json) | Package phenomena, validation states, gaps, tests, evidence and prerequisites |
| [evidence.json](evidence.json) | Evidence and metric definitions |
| [history.json](history.json) | Measurements recorded from research |

Keep these sources truthful. The dashboard is generated from them.

## Work package overview

Each dashboard card answers four questions:

| Line | Source |
|---|---|
| Established | The `**Established:**` line under the work package title |
| Remaining | The `**Remaining:**` line under the work package title |
| Prerequisite | `prerequisites` in status.json: the package that provides it and what it provides |
| Evidence | Generated from the package's `validation` states |

Keep the Established and Remaining lines to one short sentence each. The work package text below them holds the details. Update them when the work changes.

List a prerequisite only when the next remaining step needs another package's result. Other work in the package can proceed. The generator rejects unknown packages and cycles.

Issues and PRs are optional. Link them in the work package text when they help.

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
