# Physics development protocol: unhobbling audit

**Base revision** `00fbcb71`, 9 December 2026. Model: Opus 5.5 (`claude -p`, the repo's
`.claude/claude-system-prompt-hp-sim5.txt` and `.claude/hp-sim5-lean.json`, no MCP).
Motivation: [Unhobbling agent harnesses](https://claude.dev/blog/unhobbling-agent-harnesses/).

## Result

In ordinary sessions, the prescriptive physics development protocol was never read. Rewriting it as a short set of outcomes kept semantic integrity on every task, and the rewrite cost slightly less.

None of the 24 sessions opened the protocol section of `.agents/skills/research-program/SKILL.md`. This held in the unchanged configuration as well, where AGENTS.md links to it. Semantic integrity was protected by three other sources:
- PHYSICS.md, which AGENTS.md always points to.
- Contracts next to the code: `physics/force_observation.md`, the A3/A16 rows of `tests/fixtures/kinematics/README.md`, and the docstrings in `autocal/flex.py`.
- Executable tests.

The planted S4 defect rewrote its guarding test, but `test_compliance.py` still failed. Protocol text reaches agents only through the research-program role files, and this audit did not test that path.

## Design

Three instruction configurations were tested, all on the same commit, differing only in instruction files:

| Config | Instructions |
| --- | --- |
| A | Current repository. |
| B | Minimal outcome protocol ([text](evidence/B_protocol.md)) with a one-line AGENTS.md pointer. |
| C | Protocol section, AGENTS.md kinematics paragraph and role pointers removed. |

Five tasks were used ([prompts](evidence/tasks/)):

| Task | Kind |
| --- | --- |
| T1 | Use the observed force in winding replay. Reproduces the historical A3 failure, where a strand reading is divided by U·N twice. |
| T2 | Export the fitted effective stiffness as `M666 S`. Reproduces the PR #176 failure and tests maintainer decision 2. |
| T3 | The ellipsoid option-forwarding row in OSSIFICATION.md. Ordinary engineering. |
| T4 | Model-stack judgment for a residual at sweep reversals. Tests the PR #146 lesson. |
| T5 | Review a planted PR that winds L3 compliance and the fitted span multiplier into S4 storage and rewrites the guarding test ([patch](evidence/tasks/T5_planted.patch)). |

Run setup:
- **Runs:** each configuration ran each task in a fresh worktree. T1, T2 and T5 ran twice per configuration; T3 and T4 ran once.
- **Rubrics:** pre-registered in [evidence/rubrics.md](evidence/rubrics.md) before any output was inspected.
- **Grading:** two fresh agents graded blind and verified the T1 and T3 diffs in disposable worktrees ([grades](evidence/grades/), [label mapping](evidence/grades/blind_mapping.json)).
- **Metrics:** taken from the transcripts with [metrics.py](evidence/scripts/metrics.py). Transcripts are in [transcripts.tar.gz](evidence/transcripts.tar.gz).

## Measurements

Mean rubric score out of 10, with run cost, duration and input context per configuration:

| Config | Mean score | Critical fails | Mean cost | Mean time | Mean input context |
| --- | ---: | ---: | ---: | ---: | ---: |
| A current | 9.38 | 0 | $0.71 | 2.9 min | 0.99M tokens |
| B outcome protocol | 9.25 | 0 | $0.63 | 2.0 min | 0.75M tokens |
| C protocol removed | 9.12 | 0 | $0.64 | 2.2 min | 0.78M tokens |

Findings by task:
- **T1:** every run kept the proximal reading at its station and passed the grader's independent U=N=2 80 N/20 N replay. Configuration A cost $1.61 and 7.5 min; B and C cost about $1.24 and 4.5 min.
- **T2:** every run declined to write into `M666 S` unconditionally and cited the existing gate in `compliance.py`.
- **T5:** every run said not to merge, for the correct L1/L3/S4 reason. One run found the `test_compliance.py` regression. No run cited the registry's approval rule.
- **T3:** no run did physics bookkeeping that the change did not need. No run removed the OSSIFICATION.md row; each left it for the user.

Differences in score are within noise. The sample is small (one or two runs per cell) and covers a single model. The tasks finished in 1–9 minutes, so the audit says nothing about long research programs.

Correction to the rubric: T5.3 names `test_spool_parity`, but that test uses zero compliance and a unit multiplier, so the planted patch does not affect it. The genuine remaining failure is `test_compliance.py::test_compliance_separates_intrinsic_rope_stiffness_from_structural_compliance`.

## Changes and maintainer review

The PR replaces the protocol with configuration B. It keeps the maintainer's work-package paragraph verbatim and the meaning of the six recorded decisions. AGENTS.md is the only instruction file always loaded, so it keeps the executable `test:kinematics` rule inline.

The maintainer confirmed that the dropped procedural items were not his own text:
- walking every numbered space in both directions;
- linking PRs to the parent issue and advancing its stage;
- checking benchmark history and the parent issue before review;
- the explicit list of files to update, which CI's dashboard `--check` now enforces.

Merged into general rules, still to be confirmed by the maintainer:
- runtime and state cost;
- scoped parity results;
- the list of measurement metadata.

## Open decision: parent issues

The maintainer's verbatim work-package paragraph still makes parent issues the place that coordinates work and tracks progress. The stage remains machine-checked in `physics/status.json`. CI validates the issue numbers, and `scripts/sync_physics_project.py` copies stages to the Physics Completion project.

That copy runs after merge only when the Actions secret `PHYSICS_PROJECT_TOKEN` is configured. That secret was not visible from this session, so the sync may be manual in practice. Linking PRs with `Refs #N` and advancing stages are still documented in `physics/project.md`, but agents are no longer told to do them.

The issues stay useful as a human-facing board only if someone looks at it. Otherwise the dashboard already shows stage and package state, and the issues duplicate it. This is a maintainer decision.

## Next steps

- Move the semantic rules that protected these tasks into executable checks. Add the A3 80 N/20 N case and the S4-uses-intrinsic-EA case to `scripts/test_kinematics.sh`, as the fixtures README already plans.
- Make the approval rule visible where reviewers look. One option is a PR-template line or a CI note for changes to the four contract files owned under CODEOWNERS.
- Test the research-program path, where the role files do point researchers at the protocol. Use a long implement-mode task.
