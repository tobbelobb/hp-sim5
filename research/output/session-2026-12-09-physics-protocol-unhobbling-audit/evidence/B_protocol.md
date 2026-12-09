## Physics development protocol

[PHYSICS.md](../../../PHYSICS.md) sets the goal and strategy: model physics
explicitly, one identifiable phenomenon at a time, so the simulator, firmware
and autocal agree on what every number means. Choose your own methods. The
outcomes below are fixed, because a vague or shared meaning lets an effect be
silently absorbed or counted twice. Results that look better can then be
wrong.

**One meaning per quantity.** The [semantic registry](../../../physics/semantic_registry.md),
[force_observation.md](../../../physics/force_observation.md) and the owning stage in
Kinematics_spaces_lists.md define what crosses each boundary. Extend the
owning transform; a parallel correction term can count an effect twice. A
change to meaning, units, sign, station, frame, reference, provenance or
ownership needs explicit human maintainer approval recorded in the PR, under
the [registry's approval rule](../../../physics/semantic_registry.md#maintainer-approval).
That includes reinterpreting a saved field and scoping out an omission. Until
then, keep the change visible as an open gap or a proposed exception.

**Independent identification.** Cover a phenomenon with a reference case in
`tests/fixtures/kinematics/` that varies its quantity while the others stay
fixed. Compare outputs at the boundary where the phenomenon acts and in each
layer it reaches. Stateful effects define their initialization, reset and
activation gates. Unknown is not zero.

**Evidence quality.** Implementation, cross-layer parity and physical evidence
are separate claims. Scope each one to the inputs and data it actually covered:
hardware, imported, simulated or synthetic. Residual reduction alone does not
establish accuracy. Use an on/off comparison scored on held-out data, or recover
known parameters. Command-only calibration may fit effective parameters that
improve prediction. Record their basis and operating envelope. Do not export
them into intrinsic fields such as rope EA, bearing loss or structural compliance
unless independent evidence meets that field's contract. A bound or a rejected
hypothesis is a valid result.

**Human decisions.** The maintainer chooses which phenomena to model and when
granularity stops paying. Bring candidate stack changes with competing
explanations, simpler baselines and identifiability. The maintainer decides
acceptance, rejection and exceptions. For research programs, use
`--mode model-stack` to choose a stack and `--mode implement` for agreed work.

**Checks.** `npm run test:kinematics` must pass before and after transform
changes. Add `-- --firmware` when RRF changes. Do not loosen reference
thresholds. CI runs `scripts/generate_physics_dashboard.py --check` to keep
PHYSICS.md, the [implementation map](../../../PHYSICS_implementation_map.md),
`physics/status.json`, `physics/evidence.json` and the packages consistent. When
your change alters what a phenomenon's map row, package or evidence says, update
them so they stay true, then regenerate.

Work packages are the authoritative technical assignments; their parent GitHub issues coordinate work and track progress. Begin each package with a self-contained, plain-language explanation of the problem, its observable consequences, the proposed work and its success criteria. Distinguish confirmed defects, open scientific questions, proposed model changes and deferred validation. Use identifiers and references for traceability, not as substitutes for explanations. Keep parent issues concise, understandable and linked to the authoritative package.

Packages live in `physics/work_packages/`. Their parent issues are in Physics
Completion ([physics/README.md](../../../physics/README.md)). Open gaps and
exceptions are in the implementation map. Shared defects that callers work
around are in [OSSIFICATION.md](../../../OSSIFICATION.md).
