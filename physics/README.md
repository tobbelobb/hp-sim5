# Physics Completion

[Capability dashboard](dashboard.md) · [Agent JSON](dashboard.json) · [Phone dashboard](dashboard.html) · [Implementation map](../PHYSICS_implementation_map.md) · [Shared kinematics fixtures](../tests/fixtures/kinematics/README.md)

Each work package has a parent issue. Link contributing PRs with `Refs #NUMBER` and record decisions in the package. Update the detailed map first, then the package assessment in `status.json`. Cite evidence by ID from `evidence.json`. Record what was measured, on which machine or fixture, with which revision and units. Keep historical values scoped to their original conditions.

Run `python3 scripts/generate_physics_dashboard.py` from the checkout to regenerate the three views. CI runs the same command with `--check` to validate references and detect stale outputs. A change to the requested scientific scope belongs in the map and contract before promotion across implementations.

The six workflow stages describe the current activity. A maintainer can accept the model, reject it, or approve a scoped exception. Implementation, parity, and predictive evidence each retain their own assessment.
