## Summary

<!-- Briefly describe what changed and why. -->

## Checks

- [ ] Targeted tests pass (for transform, physics, or calibration changes: `npm run test:kinematics`).
- [ ] If touching `PHYSICS.md`, `PHYSICS_implementation_map.md`, `physics/status.json`, `physics/evidence.json`, or `physics/work_packages/*`: `.venv/bin/python scripts/generate_physics_dashboard.py --check` passes.
- [ ] If changing physical meanings, units, signs, stations, frames, transform ownership, or permissible Autocal observations (protected by `.github/CODEOWNERS`): explicit maintainer approval is recorded in this PR per `physics/semantic_registry.md#maintainer-approval` and `physics/autocal_observation.md#changes-and-approval`.
