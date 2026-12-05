# Physics Completion

[Capability dashboard](dashboard.md) · [Agent JSON](dashboard.json) · [Published phone dashboard](https://tobbelobb.github.io/hp-sim5/physics/) · [Implementation map](../PHYSICS_implementation_map.md) · [Shared kinematics fixtures](../tests/fixtures/kinematics/README.md)

The [phenomenon inventory](dashboard.md#phenomenon-inventory) covers every ID in PHYSICS.md, including implemented transforms, diagnostics and omissions. Use the [space-by-space index](../Kinematics_spaces_lists.md#where-phenomena-enter-the-hierarchy) to locate a mechanism on the command or measurement path. CI checks the inventory against the overview matrix even for rows without an active package.

Each work package has a parent issue. Link contributing PRs with `Refs #NUMBER` and record decisions in the package. Edit layer coverage in the overview matrix of the detailed map. Record package membership, stage, parity and physical validation in `status.json`. Cite evidence by ID from `evidence.json`. Record what was measured, on which machine or fixture, with which revision and units. Keep historical values scoped to their original conditions.

Run `python3 scripts/generate_physics_dashboard.py` from the checkout to regenerate the three views. CI runs the same command with `--check` to validate references and detect stale outputs. A change to the requested scientific scope belongs in the map and contract before promotion across implementations.

The six workflow stages describe the current activity. A maintainer can accept the model, reject it, or approve a scoped exception. Implementation, parity, and predictive evidence each retain their own assessment.

## Benchmark history

[Project setup and workflow](project.md) · [Latest benchmark dashboard on GitHub](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) · [Downloadable HTML in Physics Completion runs](https://github.com/tobbelobb/hp-sim5/actions/workflows/physics-dashboard.yml)

The versioned dashboard ships with the reported baselines and measured points in `history.json`. On pushes to main, CI compares one blind COPacabana sag prediction at P1 with FARO measurements at P1 and, separately, at P0, appends each value under the tested commit, and publishes the combined dashboard on the `physics-benchmark-history` branch. The same HTML is published at the permanent Pages URL above. The existing site on `deploy_flipper` retains this page across Vite deployments. Pull requests also produce a downloadable review dashboard.

For another benchmark, add its metric and evidence source, then append measured points in execution order with a full tested commit, numeric value in the metric's unit, source path, and stable series name. Use separate series for different machines, protocols, seeds or fixture revisions. An unknown value or acceptance tolerance belongs in the baseline registry. Only measured values enter a plot. Record a protocol fingerprint over the named inputs and an experiment fingerprint over that protocol and the tested revision. The archived EA records identify the engine and captured trajectory separately, and retain unknown component revisions explicitly. The HTML disclosure shows the inputs behind each result.

A finite out-of-bounds sag prediction remains in the history. Execution failures without valid measurements appear in the results table and interrupt the plotted line. CI uploads the candidate artifact or publishes the main history before enforcing acceptance.

## How layer coverage is calculated

The generator reads the six implementation columns in the [overview matrix](../PHYSICS_implementation_map.md#overview-matrix). Each package selects its phenomena by `map_ids`. For each layer the dashboard reports the common mark across those phenomena. A layer with multiple marks is **mixed**, including a cell with separate marked clauses such as the diagnostic and gated terms in M6 autocal. Expand **Mechanisms and activation gates** in the HTML dashboard for the original cells.

| Mark | Coverage |
| --- | --- |
| ● | implemented |
| ◐ | gated |
| ≈ | mitigation or indirect compensation |
| ↗ | external driver interface |
| ◇ | diagnostic |
| ○ | missing |
| ⊘ | exception |
| ⊘? | proposed-exception |
| — | not-applicable |

For example, B1 is gated in the simulator. S5 and S6 have different simulator marks, so the winding package reports mixed. A gated model may run only during an injection experiment. A planning mitigation, diagnostic estimate or command to an external driver has its own mark. Its cell text identifies the precise capability. Package maturity, validation and the next milestone are separate assessments.

## Recovering publication

The publisher pushes each completed measurement to `physics-benchmark-history` before rendering. If validation fails, the last published dashboard stays available and the next successful render includes the saved attempt. PR runs upload their candidate measurements before rendering.

The `physics-benchmark-history` branch retains the generated dashboard alongside its measurements. To recover after an interrupted deployment, run the Physics Completion workflow on main. It records the new attempt, regenerates from the latest main registry and republishes the combined history. To restore a specific published snapshot, copy `dashboard.html` from the chosen history commit to `physics/index.html` on `deploy_flipper`, then rebuild Pages. A Vite-only deployment preserves the currently selected dashboard.
