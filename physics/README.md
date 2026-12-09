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
| [status.json](status.json) | Current package status |
| [evidence.json](evidence.json) | Evidence and metric definitions |
| [history.json](history.json) | Measurements recorded from research |

Keep these sources truthful. The dashboard is generated from them.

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

Regenerate the local dashboard snapshot:

```sh
python3 scripts/generate_physics_dashboard.py
```

CI uses `--check` to detect inconsistent references and stale generated output. Scientific accuracy of the source descriptions still depends on their authors.

Register new metrics in `evidence.json`. The benchmark collection scripts supply their measurements.

Historical data can be recovered with `scripts/backfill_autocal_parameters.py` and `scripts/backfill_physics_measurements.py`.

To republish the dashboard without collecting new measurements, use the Physics Completion workflow's `render_only` option.
