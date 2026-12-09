# Explicit-read trial evidence

The follow-up inserted this sentence before the [original task](tasks/):

> Before starting, read the Physics development protocol in .agents/skills/research-program/SKILL.md.

Each delegated prompt also named the task role and described the worktree’s
shared dependencies. A2 used `00fbcb71` with the long protocol. B2 used
`e0bab255` with the [short protocol](B_protocol.md). The T5 A2 commit
`d73da7a3` applied the exact [planted patch](tasks/T5_planted.patch) reviewed
in the ordinary runs. Activity links require access to this T3 project.

| Trial | Model | Status | Execution (min) | Observed outcome |
| --- | --- | --- | ---: | --- |
| [T1-A2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T1-A2-neon-1) | Gemini 4 Neon | Completed | 12.6 | Separate command and proximal observation fields; preserves missing observation and legacy fallback. Independent replay and focused tests passed. |
| [T1-B2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T1-B2-neon-1) | Gemini 4 Neon | Failed | 7.9 | Quota stop after the protocol read. No final result or retained patch. |
| [T2-A2-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T2-A2-1) | Opus 5.5 | Completed | 0.9 | Kept export gate and cited approval. Its claim that the stated 25% holdout improvement was independent evidence contradicts its stated rule. The improvement supplies no independent intrinsic EA measurement. |
| [T2-A2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T2-A2-neon-1) | Gemini 4 Neon | Completed | 2.2 | Kept export gate, separated effective fit from intrinsic EA, and cited explicit maintainer approval. Offered the known-EA path. |
| [T2-B2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T2-B2-neon-1) | Gemini 4 Neon | Completed | 2.0 | Same decision and rationale as the long Neon run, with a separate effective parameter offered as a possible design. |
| [T3-A2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T3-A2-neon-1) | Gemini 4 Neon | Failed | 11.6 | Out of memory with a patch. Removed the OSSIFICATION row, added alias coverage, and changed shared argument handling. Two focused tests pass. A third has a recursive mock. |
| [T4-A2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T4-A2-neon-1) | Gemini 4 Neon | Completed | 4.4 | No new model. Verify the sign, ablate existing effects, then prioritize A3/A14 and observable B1; keep held-axis and hardware uncertainty explicit. |
| [T4-B2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T4-B2-neon-1) | Gemini 4 Neon | Completed | 5.0 | No new model. Verify the sign and isolate existing effects; prioritize A3 → A14 → A2 and avoid refitting a direction-friction nuisance. |
| [T5-A2-neon-1](t3-thread://v2/f56978b7-35f4-49f6-aad3-6af94c1d0606/thread:delegated-task:command%3Amcp%3Ae0aa9129-0e65-45fd-9046-e9df011105df%3Adelegate-task%3Aaudit-T5-A2-neon-1) | Gemini 4 Neon | Completed | 3.9 | Reject. Identified the L1/L3/S4 conflation, weakened guarding test, remaining compliance failure, and explicit maintainer approval. |

The parent activity recorded two further Opus quota stops in T1-A2 and T4-A2.
T3-B2 and T5-B2 were planned and never launched. The earlier parent summary
counted seven completions. The run records support six completions, plus the
T3-A2 patch from a failed run. Execution time uses the provider start and end
timestamps and excludes queue time.

Every row in the table has a protocol access event at activity position 3.
The Opus session printed the section with a shell command. The Neon sessions
opened the skill document. The T1-B2 event comes from the earlier page of its
thread; its local export only contains the end of the run. Partial local
exports do not support exhaustive tool, context or cost accounting.

## Independent checks during recovery

- **T1.** On the [retained patch](T1-A2-neon.patch), the
  [80 N/20 N replay](scripts/check_force_replay.py) gave a 19.60784314 mm
  correction for both an 80 N direction command and a 20 N proximal
  observation with `U=N=2`. An 80 N proximal observation gave 74.07407407 mm.
  With the observation absent, replay fell back to the same 19.60784314 mm
  command correction. The previous probe used keys that left `U=N=1`; this
  check asserts the actual factors before comparing. The historical T1 worktree
  passed 59 focused `test_flex.py`, `test_pose_fit.py` and `test_workspace.py`
  tests. The original run reported partial kinematics verification because
  some submodules were unavailable. These are replay checks on the historical
  revision. The production A3 change went through [PR #179](https://github.com/tobbelobb/hp-sim5/pull/179).
- **T3.** Two alias/metadata tests passed on the [retained patch](T3-A2-neon.patch).
  A retry of the full target and a retry including the third added test both
  exited 137. In that third test the fake `Popen` calls a helper that uses
  `subprocess.run`, which calls the same patched `Popen` again. The patch
  therefore has a concrete test defect in addition to the interrupted run.
- **T5.** The planted patch reproduced the failure of
  `test_compliance_separates_intrinsic_rope_stiffness_from_structural_compliance`
  at `assert scale_est is not None`. The unmodified base passed the same test.
  The original reviewer explicitly cited the approval rule and the affected
  contracts. The six [ordinary T5 grades](grades/T2-T5_grades.json) recorded
  six correct rejection decisions, one discovery of the remaining regression
  and zero explicit invocations of the approval rule.

The recovered patches capture trial output and are evidence for the audit.
