Use local Python interpreter: .venv/bin/python

Historical evidence is available in research outputs and archives directories.
The research catalog and an experiment-lookup skill can help if you want to discover that.

There's also [research tools for your current conversation](research/README.md#start-in-your-current-conversation) if you need to produce research or just run small simulator experiments, or things like that.

For a dashboard preview with both benchmark histories, run `scripts/physics_publish.sh preview output/dashboard-preview`.

In T3 Code, pass the verified branch as `head` when opening a PR from a side worktree. Use `list_thread_pull_requests` to look up linked PRs on an earlier thread.

## Physics development protocol

For overall physics strategy and goals, read PHYSICS.md.

Preserve the physical meanings defined in the [semantic registry](physics/semantic_registry.md) and the kinematics contracts.

Follow the protected [Autocal hardware observation contract](physics/autocal_observation.md). Changes that expand permissible Autocal observations require explicit maintainer approval. Keep instrumented research inputs outside ordinary collection and replay.

Keep the `PHYSICS_implementation_map.md`, `physics/work_packages/*`, evidence and Physics dashboard truthful and current.
The html one is used by the human to overview work and track progress.
Write all dashboard text the human reads (plot titles and notes, section intros, legends) as short, plain sentences: one or two per item, everyday words, no unexplained jargon or internal IDs. Put precise technical detail in `scope`, the data table or the linked evidence.

Work-package milestones and their dependencies are kept in `physics/status.json` ([format](physics/README.md#milestones-and-dependencies)). `.venv/bin/python scripts/generate_physics_dashboard.py --dependencies` lists what can start now and what blocks progress. Mark a milestone `done` when you finish it.

See the [portable simulation runner](human_docs/simulation-infrastructure.md) for Colab runs and Google Drive artifacts. See the [research tools guide](research/README.md) for Rerun.
