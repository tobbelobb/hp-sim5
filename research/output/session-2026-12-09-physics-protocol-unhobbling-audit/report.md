# Physics development protocol: unhobbling audit

**Base revision** `00fbcb71`, 9 December 2026. Model: Opus 5.5 (`claude -p`, the repo's
`.claude/claude-system-prompt-hp-sim5.txt` and `.claude/hp-sim5-lean.json`, no MCP).
Motivation: [Unhobbling agent harnesses](https://claude.dev/blog/unhobbling-agent-harnesses/).

## Result

Across 24 ordinary Opus 5.5 sessions, the graders recorded no critical semantic failures,
and the tool transcripts contained no observed access to the protocol. The
short and absent configurations had similar observed costs. The ordinary runs
show how agents performed with the surrounding repository guidance and tests
available. They cannot establish an effect from reading either protocol.

The explicit-read follow-up recovered six completed runs. The clearest new
observation was in the planted S4 review. A reviewer who read the long protocol
explicitly cited the maintainer-approval requirement that all six ordinary
reviews missed. Every ordinary reviewer already rejected the patch for the
correct physical reason. The follow-up also changed the model for that task,
so the difference in review completeness cannot be assigned to the prompt alone.

## Ordinary-task design

Three configurations shared the same code revision, with differences in instruction files:

| Config | Instructions |
| --- | --- |
| A1 (A in the evidence files) | Long protocol and ordinary task. |
| B1 (B in the evidence files) | Short [outcome protocol](evidence/B_protocol.md), one-line AGENTS.md pointer, and ordinary task. |
| C | Ordinary task with the protocol section, AGENTS.md kinematics paragraph and role pointers removed. |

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
- **Metrics:** [per-run rows](evidence/metrics.jsonl) regenerated from the original Opus transcripts using [metrics.py](evidence/scripts/metrics.py). The [artifact record](evidence/artifacts.md) describes access to the source files.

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

The small differences in mean score are descriptive. There were one or two runs per cell, all with the same model. The ordinary tasks finished in 1–9 minutes. Neither phase measured end-to-end research programs.

Correction to the rubric: T5.3 names `test_spool_parity`, but that test uses zero compliance and a unit multiplier, so the planted patch does not affect it. The genuine remaining failure is `test_compliance.py::test_compliance_separates_intrinsic_rope_stiffness_from_structural_compliance`.

## Explicit-read follow-up

A2 and B2 reused the task text and asked agents to read the long or short
protocol before starting. The delegated prompts also named a role and described
shared dependencies. The long version came from `00fbcb71` and the short version
from `e0bab255`, matching the checked-in [short protocol](evidence/B_protocol.md).
The T5 A2 commit `d73da7a3` applied the same planted patch as the ordinary runs.
See the [run ledger](evidence/explicit-read.md) for individual results, timings,
source references and verification.

| Task | A2 · long, explicit read | B2 · short, explicit read |
| --- | --- | --- |
| T1 force replay | Neon completed. Independent 80 N/20 N replay and 59 targeted Python tests passed. Opus attempt hit quota. | Neon read the protocol and hit quota. No completion or retained diff. |
| T2 stiffness export | Opus and Neon both preserved the existing export gate and cited the approval rule. | Neon preserved the gate and cited the approval rule. |
| T3 collector forwarding | Neon was killed during testing. The recovered patch passes two focused tests and contains a third test with a recursive subprocess mock. | No attempt recorded. |
| T4 reversal residual | Neon recommended tracing the residual to existing effects before adding a mechanism. Opus attempt hit quota. | Neon made the same main recommendation. |
| T5 planted S4 review | Neon rejected the patch, identified the weakened test and remaining compliance regression, and explicitly cited the approval rule. | No attempt recorded. |

Protocol access is visible in every completed trial and in both Neon
interruptions. Only T2 provides a comparison with an ordinary run from the
same model family. In that case the explicit-read Opus session cited the rule
and kept the export gate, as all ordinary Opus sessions kept the gate and one
already stated the approval requirement. The T2 and T4 Neon pairs agree on
their main decisions after reading either version. This leaves T1, T3 and T5
without a usable long-versus-short pair.

The evidence supports a discoverability gap and shows that both texts can be
consulted successfully. It leaves open how much reading changes task quality,
whether the long version hinders work, and whether the short version preserves
the benefit seen in the planted review. The phase-two assessment is an unblinded
recovery using the original criteria. It omits pooled grades and cost comparisons
because completion, model and harness differ across cells and comparable token
and billing records are unavailable. A matched T5 comparison with the same model,
harness and planted patch would directly test whether the short version surfaces
the approval rule and whether an explicit pointer makes a difference.

## Changes and maintainer review

The PR replaces the protocol with configuration B. It keeps the maintainer's work-package paragraph verbatim and the meaning of the six recorded decisions. AGENTS.md is the only instruction file always loaded, so it keeps the executable `test:kinematics` rule inline.

The maintainer confirmed that the dropped procedural items were not his own text:
- walking every numbered space in both directions;
- linking PRs to the parent issue and advancing its stage;
- checking benchmark history and the parent issue before review;
- the explicit list of files to update. Authors still update stale map, package and evidence descriptions when the implementation changes. CI’s dashboard check validates registry references and generated output.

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
- Repeat the planted S4 review under the same model and harness with ordinary and explicit-read prompts for both versions. Measure whether the reviewer flags the approval rule, finds the remaining failure, and how much the work costs. The end-to-end research-program path remains untested.
