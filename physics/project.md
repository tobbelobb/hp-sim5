# Physics Completion on GitHub

Run this from the checkout using an authenticated GitHub CLI account with project write access for the repository owner and read access to the parent issues. For a CLI-managed classic OAuth token, add the Projects scope with `gh auth refresh -s project`.

```sh
.venv/bin/python scripts/sync_physics_project.py
```

The command creates or reuses **Physics Completion** under `tobbelobb`, links it to `hp-sim5`, adds each parent issue from [the registry](status.json), and sets its **Physics stage**. It prints the project URL. In the GitHub project view, group by **Physics stage** to see agents’ current work.

| Stage | What the parent issue should show |
| --- | --- |
| Investigation | Hypothesis, observations and identification limits |
| Contract established | Agreed equations, units, state and reference vectors |
| Implementation | Applicable layers and linked implementation PRs |
| Integration | Cross-layer parity results and regressions |
| Physical validation | Prediction errors on measurements and held-out cases |
| Maintainer acceptance | Decision to accept, reject or approve a bounded exception |

Advance the stage in the package registry when the work changes and run the sync again. Link investigation, implementation and validation PRs with `Refs #NUMBER` in the PR body. Keep the parent issue open through the maintainer’s decision.

The sync updates the registered issues’ stage field. It preserves unrelated project items, fields, option IDs and archive state. Rerun after an interrupted request. Use `--repo OWNER/REPO` for another checkout with its own issue numbers. If several projects share the title, select one with `--project-number NUMBER`.

For automatic stage updates after merge, configure the repository Actions secret `PHYSICS_PROJECT_TOKEN` with the same Projects and repository access. The Physics Completion workflow reads this credential only on main.
