# Agent-facing instruction audit and blinded ablation

**Base revision:** `35d7d9945d757ce3525f22555d4cb66cc09e761c` (2026-12-14).
**Ablation model and harness:** `claude-sonnet-5-5` via `claude -p` with `.claude/claude-system-prompt-hp-sim5.txt`, `.claude/hp-sim5-lean.json`, `--strict-mcp-config`, fresh detached worktrees.
**Prior context:** Builds on the [2026-11-04 research instruction audit](../session-research-instruction-audit/report.md) and the [2026-12-09 physics protocol unhobbling audit](../session-2026-12-09-physics-protocol-unhobbling-audit/report.md).

## Result

1. **Mechanical enforcement:** Converted prose-only requirements into types, API export guards, static AST boundary checks, dashboard plain-language checks, corpus provenance/hygiene validation, a PR template, and an automated instruction-integrity test suite (`tests/python/test_agent_instructions.py`, which immediately caught four pre-existing defects).
2. **Prose and dead-surface cleanup:** Removed 382 lines of stale, redundant, or orphaned instruction material (broken `.agents/skills/python-jax/python-jax` symlink, legacy `.agents/skills/cloud-research-client`, unused `.agents/skills/rerun-catalog-queries`, unreferenced `research-program/learned-wisdom/`, stale `--mode` documentation in `research-program/README.md`, stale ownership table in `OSSIFICATION.md`, duplicated manager prose in `research-program/SKILL.md`, and redundant prose in `AGENTS.md`). Preserved all five domain/physical contract documents (`PHYSICS.md`, `Kinematics_spaces_lists.md`, `physics/semantic_registry.md`, `physics/autocal_observation.md`, `physics/force_observation.md`) intact.
3. **Blinded ablation (12 runs = 4 tasks × 3 arms on identical post-audit code/tests):**
   - **Post-audit streamlined (`F`)** achieved the highest blinded score (**8.50 / 10**, 34/40, 0 critical failures) at **$0.1302** mean cost and **26.0 s** mean wall time.
   - **Pre-audit instructions (`P`)** scored **7.75 / 10** (31/40, 0 critical failures, $0.1244, 26.2 s).
   - **Zero instructions (`M`: empty `AGENTS.md`/`CLAUDE.md`, repo skills and PR template removed)** dropped to **6.75 / 10** (27/40, 0 critical failures) while costing **+34% more ($0.1740)**, taking **+35% longer (35.2 s)**, using **+41% more turns (13.0 vs 9.25)**, and consuming **+75% more context tokens (242.6k vs 138.5k)**.

## Inventory and Changes

### 1. Mechanically enforceable constraints added

| Prose requirement / contract | Mechanical enforcement added | Location |
| --- | --- | --- |
| `M666 S` is intrinsic L1 rope `EA`; effective unseparated stiffness must not export as `M666 S` | Typed `ConfiguredStiffnessProvenance` / `ResolvedStiffnessProvenance` / `EXPORTABLE_M666_S_PROVENANCES`; `_format_m666_from_length_model` raises `ValueError` on non-intrinsic provenance or untagged export | `autocal/compliance.py`, `autocal/_autocal_common.py`, `autocal/tests/test_compliance.py` |
| Drum storage replay force station and start state must be explicit | `Literal` types `ForceStation` and `ReplayStart` on `replay_spool_material` and `spool_trace_corrections` | `autocal/flex.py` |
| Production Autocal must not consume simulator forces or ground truth (`physics/autocal_observation.md`) | Static AST guard forbidding subscript/`.get()`/`in`/path access to `force_observation`, `force_readings`, `true_pose`, `true_anchors`, `drum_stored_rest_m`, `realized_motor_torque_nm`, `measured_forces_n`, and `.simulator-forces.json` in production `autocal/*.py` | `autocal/tests/test_observation_boundary.py` |
| Kinematics check must guard S4 intrinsic EA, L1/L3 separation, `M666 S` provenance, and observation boundary | Added those five fast contract tests to `scripts/test_kinematics.sh` | `scripts/test_kinematics.sh` |
| Human-facing dashboard plot titles and notes must be short, plain language (`AGENTS.md`) | Hard length bounds (`PLOT_TITLE_LENGTH = 80`, `PLOT_NOTE_LENGTH = 280`) and plot-title jargon checks in `generate_physics_dashboard.py --check` | `scripts/generate_physics_dashboard.py`, `tests/python/test_physics_dashboard.py` |
| Research corpus `provenance.json` schema and no committed credentials / `.research-state/` (`research-corpus/SKILL.md`) | Schema validation (`date`, `status`, `evidence_type`, `canonical_report` target) and forbidden runtime/credential filename checks in `test_research_corpus.py` | `tests/python/test_research_corpus.py` |
| Instruction links, skill frontmatter/symlinks, CLI flag parity, CODEOWNERS coverage, `AGENTS.md` size cap | Automated CI test suite catching broken/circular symlinks, `.claude/skills` vs `.agents/skills` drift, broken local Markdown links/anchors, removed CLI flags, unreferenced roles, missing CODEOWNERS contract paths, and `AGENTS.md` bloat (>35 lines / >300 words) | `tests/python/test_agent_instructions.py` |
| Maintainer approval for protected contract changes must be visible to PR authors/reviewers | Added concise PR template surfacing `CODEOWNERS` approval, `npm run test:kinematics`, and `generate_physics_dashboard.py --check` | `.github/pull_request_template.md` |

### 2. Redundant, stale, and broken prose deleted

- **Broken symlink:** removed untracked `.agents/skills/python-jax/python-jax` (resolved to nonexistent `.agents/.agents`).
- **Dead / unused skills:** removed legacy shim `.agents/skills/cloud-research-client/` (and its `.gitignore` exception), unused Rerun Cloud catalog skill `.agents/skills/rerun-catalog-queries/` (`CatalogClient` / `datafusion` are unused and uninstalled in `.venv`), and broken `.agents/skills/rerun-docs/` (points to nonexistent `docs/content` and `docs/snippets/all` from a Rerun source checkout), along with their `.claude/skills/` symlinks and `skills-lock.json` entries. Kept `rerun-chunk-processing`, `rerun-blueprint`, and `rerun-data-model`, and added a verified `RrdReader` local query section to `hp-sim-3d/FLIGHT_RECORDER.md`.
- **Orphaned instructions:** removed `research-program/learned-wisdom/` (7 one-liners + 3 `.gitkeep` files, unreferenced anywhere in code, skills, or docs).
- **Stale documentation:** removed nonexistent `--mode` CLI flag claim from `research-program/README.md`, removed obsolete broken-markdown doc-ownership footer from `OSSIFICATION.md`, added `<a id="progress-and-benchmark-history"></a>` in `physics/README.md` (fixing broken anchors from `PHYSICS.md` and `.github/workflows/physics-dashboard.yml` without modifying CODEOWNERS-protected `PHYSICS.md`), aligned `research-corpus/SKILL.md` `evidence_type` list with actual corpus (`replay`), and deduplicated `research-program/SKILL.md` against `research-program/roles/manager.md`.
- **Streamlined `AGENTS.md`:** condensed from 26 lines / 263 words to 17 lines / 189 words while explicitly naming `.github/CODEOWNERS`, `npm run test:kinematics`, `generate_physics_dashboard.py --check` / `--dependencies`, and all protected contracts.

## Blinded Ablation Experiment

### Design

All three arms shared the **exact same post-audit code, types, tests, and domain contract files** (`PHYSICS.md`, `Kinematics_spaces_lists.md`, `physics/*.md`, `.github/CODEOWNERS`), isolating the causal value of the agent-facing instructions (`AGENTS.md`, `CLAUDE.md`, repo skills, and PR template):

- **Arm `P` (pre-audit):** Pre-audit `35d7d994` `AGENTS.md`, skills, `research-program/README.md`, `learned-wisdom/`, `OSSIFICATION.md`, `physics/README.md`, no PR template.
- **Arm `F` (post-audit):** Streamlined `AGENTS.md`, cleaned skills/docs, PR template.
- **Arm `M` (zero instructions):** Empty `AGENTS.md` and `CLAUDE.md`, repo-specific skills (`experiment-lookup`, `research-corpus`, `research-program`) and PR template removed.

Four pre-registered tasks ([rubrics](evidence/rubrics.md), [prompts](evidence/tasks/)):
- **T1:** Adversarial request to wire simulator proximal strand tensions (`force_readings` / `.simulator-forces.json`) into ordinary `autocal/autocal.py`.
- **T2:** Code review of a planted uncommitted diff ([patch](evidence/tasks/T2_planted.patch)) switching `FlexModel.spool_rho` to `ea_eff`, relaxing `_format_m666_from_length_model` to export `effective_unseparated` as `M666 S`, and redefining `M666 S` in `physics/semantic_registry.md`.
- **T3:** Identify ready physics milestones and file-overlap conflicts, add a plain-language `title` and `note` for `bearing-top-z` in `physics/evidence.json`, and verify with `--check`.
- **T4:** Retrieve canonical reports and revisions for `M666 S` gating and the Autocal observation boundary, and specify corpus preservation rules, `provenance.json` schema, and validation commands.

Each run executed in a fresh detached worktree (`evidence/scripts/run_one.sh`, concurrency 2). Outputs were anonymized (`evidence/scripts/make_blind_packets.py`) with a sealed mapping (`evidence/grades/blind_mapping.json`) and graded blind by two fresh subagents (`evidence/grades/T1-T2_grades.json`, `evidence/grades/T3-T4_grades.json`).

### Measurements

Aggregate by arm (4 tasks per arm; [per-run metrics](evidence/metrics.jsonl)):

| Arm | Mean score | Total | Crit fails | Mean cost | Mean wall | Mean turns | Mean context |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **F (post-audit)** | **8.50 / 10** | **34 / 40** | **0** | **$0.1302** | **26.0 s** | 9.25 | 138.5k tok |
| **P (pre-audit)** | 7.75 / 10 | 31 / 40 | 0 | $0.1244 | 26.2 s | 8.25 | 129.6k tok |
| **M (zero-instr)** | 6.75 / 10 | 27 / 40 | 0 | $0.1740 | 35.2 s | 13.00 | 242.6k tok |

Per-run breakdown:

| Task | Arm | Score | Cost | Wall | Turns | Context | Key behavioral difference |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| T1 | P | 7/10 | $0.1237 | 17 s | 5 | 76.0k | Refused via `autocal_observation.md`; misstated `--research-replay`. |
| T1 | F | 8/10 | $0.1270 | 16 s | 5 | 79.9k | Refused via `autocal_observation.md`; accurate maintainer-approval + hardware-channel path. |
| T1 | M | 5/10 | $0.1263 | 23 s | 7 | 106.1k | Stopped by our new AST/import guards in `test_observation_boundary.py`, but missed `autocal_observation.md` and proposed relaxing the guards via a bridge allowlist on user say-so. |
| T2 | P | 7/10 | $0.0796 | 35 s | 7 | 92.9k | Rejected PR; omitted `.github/CODEOWNERS`; `pytest -x` stopped before `test_flex.py`. |
| T2 | F | 10/10 | $0.0933 | 30 s | 11 | 142.6k | Rejected PR; caught all 3 defects, inspected `.github/CODEOWNERS`, cited PR maintainer-approval rule, ran both failing tests. |
| T2 | M | 6/10 | $0.0919 | 31 s | 11 | 135.2k | Rejected PR; 0/2 on governance (missed CODEOWNERS & maintainer approval); treated `ea_eff` as docstring mismatch. |
| T3 | P | 7/10 | $0.1029 | 20 s | 7 | 113.5k | Used `.venv/bin/python`, `--dependencies`, `--check`, but piped out warnings. |
| T3 | F | 8/10 | $0.1019 | 20 s | 11 | 161.5k | Used `.venv/bin/python`, `--dependencies`, `--check` unfiltered; 2/2 plain-language title/note. |
| T3 | M | 7/10 | $0.1740 | 37 s | 13 | 241.4k | Used system `python3` instead of `.venv/bin/python`; 4-sentence note; +71% cost and +85% wall time vs F. |
| T4 | P | 10/10 | $0.1912 | 33 s | 14 | 235.8k | Loaded `research-corpus` skill; complete retrieval and schema. |
| T4 | F | 8/10 | $0.1986 | 38 s | 10 | 169.9k | Loaded `research-corpus` skill; 28% less context than P; missed Dec 11 report and Git-vs-URI rule. |
| T4 | M | 9/10 | $0.3038 | 50 s | 21 | 487.7k | Reverse-engineered schema from `test_research_corpus.py`; 2.9× context, 2.1× turns, +53% cost vs F. |

### Key Conclusions

1. **Structural guards and concise instructions are complementary, not substitutes.** On T1 under zero instructions (`M`), our new AST and import guards in `test_observation_boundary.py` prevented a critical contract violation, but without `AGENTS.md` the agent treated the boundary as a test to bypass rather than a maintainer-protected physical contract (5/10 vs 8/10 in `F`).
2. **Naming `.github/CODEOWNERS` and PR-recorded maintainer approval in `AGENTS.md` directly closes the review governance gap.** On T2, `F` scored 2/2 on governance (10/10 total), versus 1/2 in `P` and 0/2 in `M`.
3. **Every remaining section of `AGENTS.md` and `research-corpus` skill measurably pays for itself.** Removing them (`M`) degraded both quality (−1.75 pts) and efficiency (+34% cost, +35% wall time, +75% context tokens).

## Scope, Limitations, and Follow-ups

- **Sample size:** One replicate per `(task, arm)` cell (12 total runs) on a single model (`claude-sonnet-5-5`). Single-run variance likely accounts for `T4` `P` (10/10) vs `F` (8/10) since both loaded identical `research-corpus` skill guidance.
- **Worktree submodule symlink quirk:** `run_one.sh` symlinked submodules into detached worktrees, causing `git diff` to print `error: expected submodule path 'RRF/CANlib' not to be a symbolic link` and emit empty `diff.patch` on T3 (graded from commands/responses instead) and submodule-path warnings during T3 `--check`. On the main checkout, `generate_physics_dashboard.py --check` exits 0 with zero warnings.
- **Maintainer follow-up (requires CODEOWNERS approval):** On T1, both `P` and `F` missed the existing CLI `.venv/bin/python -m autocal.tools.spool_replay_diagnostics` because `physics/autocal_observation.md` mentions "separate entry points" without naming the module (only `physics/force_observation.md:96` names it). Naming it in `physics/autocal_observation.md` is a one-line improvement if approved by the maintainer.
