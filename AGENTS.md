Use `.venv/bin/python` for Python commands. In a new worktree, run `scripts/setup_checkout.sh` first.

Run `npm run check` after editing. It lints and runs the tests that reference the changed files, before any longer suite.

In T3 Code, pass the verified branch as `head` when opening a PR from a side worktree. Use `list_thread_pull_requests` to look up linked PRs on an earlier thread.

Reuse [pinned verification evidence](human_docs/verify-change.md) when it covers the revisions and checks in question. Run live tests needed to verify the change.

## Physics contracts and progress

- Strategy and phenomena: [PHYSICS.md](PHYSICS.md).
- Physical meanings and transforms: [semantic registry](physics/semantic_registry.md) and [Kinematics_spaces_lists.md](Kinematics_spaces_lists.md). Run `npm run test:kinematics` after transform or physics changes.
- Autocal inputs: follow the protected [Autocal hardware observation contract](physics/autocal_observation.md); keep instrumented research inputs outside ordinary collection and replay.
- [Autocal](autocal/README.md) uses joint closure. Measure spool radius and buildup independently. Validated fits with configured buildup write anchors only.
- Changes to physical meanings or permissible Autocal observations (protected by `.github/CODEOWNERS`) require explicit maintainer approval recorded in the PR.
- Progress tracking: keep [PHYSICS_implementation_map.md](PHYSICS_implementation_map.md), `physics/work_packages/*`, `physics/status.json`, and `physics/evidence.json` truthful (plain language for human-facing titles/notes; details in `scope` or evidence). Check with `.venv/bin/python scripts/generate_physics_dashboard.py --check`, inspect ready work with `--dependencies`, and preview via `scripts/physics_publish.sh preview output/dashboard-preview`.

## Research and simulation tools

- Live experiments and Rerun: [research/README.md](research/README.md) (recording and querying `.rrd` files: [hp-sim-3d/FLIGHT_RECORDER.md](hp-sim-3d/FLIGHT_RECORDER.md#querying-saved-recordings-from-python)).
- Colab batches and Google Drive artifacts: [human_docs/simulation-infrastructure.md](human_docs/simulation-infrastructure.md).
- Prior findings: [research/catalog.md](research/catalog.md) (see `research-corpus` and `experiment-lookup` skills).

For animation and video work, see [film notes and geometry checks](human_docs/film.md).
