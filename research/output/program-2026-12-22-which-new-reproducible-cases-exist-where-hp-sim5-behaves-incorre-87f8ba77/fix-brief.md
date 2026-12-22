# Brief for fixing agents

You fix defects from [agenda.md](agenda.md), one pull request per agent, in a stack. Agents run one after another in the shared checkout `/home/torbjorn/repos/hp-sim5`; nobody else edits it while you work. Read the repository's `AGENTS.md`, then only the parts of `agenda.md`, the session `report.md` and `reviews/` that cover your defects. The report's severity and wording are superseded by the review and the agenda. The hunt ran at `7b74650b`; your base is newer, so reproduce each defect first.

## Fixing
- Fix the root cause with the smallest clear change. The reviewers' scratch fixes show what cured a symptom; they are evidence, not a design. Choose a better fix if there is one.
- Follow the maintainer's decisions in your task where they differ from the agenda.
- Add a focused regression test to the existing test suites that fails without the fix. Do not copy the hunt's reproducer scripts into the test suite wholesale.
- If a defect no longer reproduces, or the right behaviour is a design decision, do not force a change. Explain it in the PR and in your final message.
- Update docs that the fix makes wrong, including `PHYSICS_implementation_map.md` and `physics/` records when physics changes (`AGENTS.md` says how). Files in `.github/CODEOWNERS` need explicit maintainer approval: avoid changing them; if you must, say so prominently in the PR.
- If you change the Rust engine, rebuild the native addon and the tracked `public/wasm/cable_solver.wasm` with the repository's scripts and commit the Wasm.

## Verifying
- Run your defects' reproducers and show before and after. Run targeted tests for what you touched. Physics changes also need `npm run test:kinematics` and a check of `human_docs/verify-change.md`.
- This is a shared 2-vCPU, 4 GiB machine. Wrap heavy work in `nice flock /tmp/hp-sim5-heavy.lock`, at most two build jobs, one heavy job at a time, each under 5 minutes. No full Autocal collections locally; CI covers the full suites.
- Ports 5173 and 5174 are in use. Leave no processes running. Kill only processes you started.

## Git and the pull request
- Create your branch from the base branch named in your task. Open the PR against that base branch, so it shows only your commits.
- Never stage `research/catalog.md` or anything in this program directory. They are uncommitted research records; leave them as they are. Stage files by name.
- For a submodule change (`klipper`, `RRF/ReprapFirmware`, ...): commit on a branch with the same name in the submodule, push it to the `tobbelobb` fork, and pin that commit. Do not push to the fork's main branches. Name the submodule branch in the PR.
- The PR title and body must make sense to someone who has not read the agenda: what a user saw, the cause, the fix, before and after numbers, tests run, and limits. The agenda is not published, so do not link to it.
- Do not merge, force-push another branch, or change other PRs. Wait for no reviews. Check CI once it has run, using the pull request tools; fix failures you caused. If checks need more than about 30 minutes, report their state instead of waiting.
- Leave the checkout on your branch with a clean tree apart from the research records.

## Final message
PR URL, branch, head SHA and check state; per defect: fixed, already fixed, or not changed, with before and after numbers; what you did not verify; anything the maintainer must decide.
