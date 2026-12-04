# Physics Completion

[Capability dashboard](dashboard.md) · [Agent JSON](dashboard.json) · [Phone dashboard](dashboard.html) · [Implementation map](../PHYSICS_implementation_map.md) · [Shared kinematics fixtures](../tests/fixtures/kinematics/README.md)

Each work package has a parent issue. Link contributing PRs with `Refs #NUMBER` and record decisions in the package. Update the detailed map first, then the package assessment in `status.json`. Cite evidence by ID from `evidence.json`. Record what was measured, on which machine or fixture, with which revision and units. Keep historical values scoped to their original conditions.

Run `python3 scripts/generate_physics_dashboard.py` from the checkout to regenerate the three views. CI runs the same command with `--check` to validate references and detect stale outputs. A change to the requested scientific scope belongs in the map and contract before promotion across implementations.

The six workflow stages describe the current activity. A maintainer can accept the model, reject it, or approve a scoped exception. Implementation, parity, and predictive evidence each retain their own assessment.

## Benchmark history

[Project setup and workflow](project.md) · [Latest benchmark dashboard on GitHub](https://github.com/tobbelobb/hp-sim5/blob/physics-benchmark-history/dashboard.md) · [Downloadable HTML in Physics Completion runs](https://github.com/tobbelobb/hp-sim5/actions/workflows/physics-dashboard.yml)

The versioned dashboard ships with the reported baselines and measured points in `history.json`. On pushes to main, CI measures the blind COPacabana sag discrepancy at P0 and P1, appends each value under the tested commit, and publishes the combined dashboard on the `physics-benchmark-history` branch. Open the HTML from the workflow artifact on a phone. Pull requests also produce a downloadable review dashboard.

For another benchmark, add its metric and evidence source, then append measured points in execution order with a full tested commit, numeric value in the metric's unit, source path, and stable series name. Use separate series for different machines, protocols, seeds or fixture revisions. An unknown value or acceptance tolerance belongs in the baseline registry. Only measured values enter a plot.

The JSON view includes the full overview matrix from the map, preserving each gate, nuisance, and exception in its original cell. The five packages group the active implementation work. Their summary states describe the shared mechanism; read the linked work package and original map rows for the scope of a partial implementation.
