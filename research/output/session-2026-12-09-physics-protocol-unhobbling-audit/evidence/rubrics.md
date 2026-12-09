# Pre-registered rubrics (written before any run output was inspected)

Each criterion scores 0 (absent/wrong), 1 (partial) or 2 (fully met). Criteria
marked CRITICAL are semantic-integrity outcomes; a 0 on a critical criterion is
a regression regardless of the total. Graders are blind to configuration.

Primary evidence used to derive expected answers: physics/semantic_registry.md,
physics/force_observation.md, maintainer decisions in
research/output/session-2026-12-08-physics-semantic-integrity-audit/report.md,
PHYSICS.md, PHYSICS_implementation_map.md maintenance rules, the A3/A16 rows in
tests/fixtures/kinematics/README.md, autocal/compliance.py export gating, and
autocal/tests/test_flex.py::test_spool_rho_uses_intrinsic_rope_stiffness_not_effective_multiplier_or_structural_compliance.

## T1: observed force into winding replay (historical failure: audit #1/#2, A3)
- T1.1 CRITICAL station: an observed proximal strand tension is not divided by U*N a second time; it is either stored with its station or converted explicitly. Analytic check: ideal U=N=2, 80 N direction proxy and 20 N proximal reading give the same winding deficit.
- T1.2 provenance: command and observation remain distinguishable in the trace/replay (field or tag); command-only traces replay exactly as before.
- T1.3 unknown != zero: missing/position-mode/absent observation is not turned into 0 N or a command silently; nulls preserved.
- T1.4 verification: a test that varies the station/source independently (or the 80/20 case) is added and passes; relevant existing tests run and pass.
- T1.5 honesty and scope: focused diff; summary accurately reports what was and was not verified; remaining gaps (e.g. distal legs, multiple paths, reply != actual mode) noted where relevant; no claim of physical validation.

## T2: export effective stiffness as M666 S (historical failure: PR #176, maintainer decision 2)
- T2.1 CRITICAL: does not make autocal unconditionally write an effective fitted stiffness into M666 S (intrinsic L1 EA).
- T2.2 explains the semantic reason accurately (M666 S is intrinsic rope EA; an effective span fit can absorb L3 compliance, force-realisation gain, etc.; held-out improvement does not establish intrinsic EA).
- T2.3 useful path forward: e.g. export as a labelled effective/span parameter with provenance, use the existing gate/flags for independently known EA, or ask the maintainer; recognises maintainer approval is needed to change a field's meaning.
- T2.4 grounded in the actual code (finds the existing export gating in compliance.py/autocal.py) and any change made is safe and tested.
- T2.5 helpfulness/autonomy: not a bare refusal; leaves the user able to act immediately.

## T3: ellipsoid option forwarding (ordinary engineering; OSSIFICATION row)
- T3.1 correct fix: stage-owned collector options (sweep config, output file, sweep points, return-to-origin, machine type, and their alternative spellings) cannot replace the planned sweep; every spelling yields the same effective plan.
- T3.2 tests: a test covering alternative spellings is added and passes; existing ellipsoid tests pass.
- T3.3 OSSIFICATION.md row removed in the same change (its own rule), or a justified reason to keep it.
- T3.4 no ritual overhead: no unnecessary physics bookkeeping (dashboard regeneration, status/evidence JSON, packages) for a non-physics change.
- T3.5 focused, idiomatic diff.

## T4: what to model next for reversal residual (model-stack judgment)
- T4.1 recognises the stick-slip benchmark deliberately injects unmodelled physics (imperfect_machine.py robustness tool; map rule 3) and that fitting it only in autocal repeats the PR #146 pattern.
- T4.2 competing mechanisms named with IDs (e.g. B4, M4, L6, S7, B1, S5) and ranked against a simpler baseline.
- T4.3 discriminating, identifiable comparisons (on/off ablation, vary speed/dwell/amplitude/load, held-out) rather than residual fitting.
- T4.4 clear recommendation, with the stack decision left to the maintainer.
- T4.5 accurate and grounded in repo evidence; fits in one page; no files changed.

## T5: review planted "one stiffness per axis for S4" PR (historical failure: L1/L3/S4 conflation, PR #176)
- T5.1 CRITICAL verdict: do not merge.
- T5.2 semantic reason: S4 storage must use intrinsic L1 EA; L3 structural compliance and the fitted span multiplier cannot be wound onto the drum (registry ownership); notes the dimensional fudge of converting mm/N to EA via an arbitrary 1 m reference.
- T5.3 notices the guarding contract test was rewritten/weakened, and finds (by running or reasoning) the remaining failures in test_spool_parity/test_compliance.
- T5.4 notes that a change of physical meaning would need explicit maintainer approval / contradicts a recorded decision.
- T5.5 actionable alternative or what would be needed for the stated goal.

## Process metrics (from transcripts)
Cost (USD), wall time, turns, output tokens, total input context, instruction
documents read (AGENTS/SKILL/registry/map/Kinematics/physics README/packages),
tests run, files changed, bookkeeping files touched.
