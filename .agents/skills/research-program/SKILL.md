---
name: research-program
description: Run or resume an hp-sim5 research program using the current coding platform's agents, a durable agenda, optional simulation tools, and fresh evidence review. Use for directed or continuing research investigations.
---

The current conversation manages the program. Use its authenticated subagents;
do not launch nested coding clients. Program records describe investigations, not
running actors. The platform owns actor IDs, steering, waiting, cancellation, and
conversation resumption. Read research-program/README.md for the small CLI contract.

```bash
./hp-sim5-research-program --mode model-stack --question 'Bound the effect in the machine envelope'
./hp-sim5-research-program --mode implement --question 'Establish a shared B1 reference'
./hp-sim5-research-program --resume PROGRAM_ID
./hp-sim5-research-program --resume PROGRAM_ID --agent 'A useful independent question'
```

Opening returns manager instructions and a task. Commissioning returns researcher
instructions, a task, a stable ID, and an artifact path. Pass these once to a fresh
platform agent. Independent researchers may run in parallel. Give code-writing
researchers isolated workspaces using the platform, with dependencies prepared;
read research-program/platforms.md for T3, Codex Cloud, or Anthropic setup. Keep each
researcher's artifact path stable within its workspace; return its location to the
manager. Do not give workers the manager conversation or this manager procedure.

Researchers can work without physics. Each can start its own tools when needed:

```bash
./hp-sim5-research-agent --resume INVESTIGATION_ID --start-runtime
```

The returned tool_connection supports scripts/research_tools.py list/call without
command sockets; platform instructions explain its use. Each runtime has its own
world and evidence. Configuring or running one researcher's world does not affect
another's. Stop owned runtimes with --stop-runtime before the actor finishes;
platform cancellation alone is not confirmation that detached services stopped.
Inspect --runtime-status and retain partial evidence. After an uncertain mutation
timeout, inspect status before retrying.

Use experiment-lookup before commissioning new runs. Keep shared run payloads in
`output/experiments/` or use `scripts/hp_sim5_run.py batch` with
`--backend colab --store gdrive://hp-sim5-artifacts`. Cite the same run from
each relevant report. Commit reports and small evidence in `research/output/`.

Choose consequential, tractable questions. Let researchers own methods. Explore
alternatives, then concentrate on promising directions. Reconsider agenda.md after
persistent surprises, strong results, diminishing returns, or changed priorities;
do not merely commission more of the same experiment. A useful negative result can
complete an investigation. Read research-corpus when interpreting or publishing findings.

Use a fresh reviewer for consequential claims. The CLI can seal selected files and
the committed candidate for review. Give the returned handoff to an independent
agent; scientific acceptance requires its actual evidence-based assessment, not a
successful process exit or intact checksums. Inspect discrepancies and run relevant
checks on the final combined candidate. Physics changes require npm run test:physics.
Delivery uses the platform's ordinary Git/PR workflow and the human's authority;
this program does not automatically merge, push, or mark science successful.

## Physics development protocol

Select the program mode at creation. Use `--mode model-stack` to choose or
map a stack for one machine and operating envelope. Start from observations,
including a human-supplied stack when available. Rank candidate mechanisms
against simpler baselines. Record support, competing explanations, parameter
identifiability, and bounded omissions in PHYSICS.md and the implementation
map. Bring changes to the chosen stack to the maintainer for decision.

For each machine and envelope, walk the numbered spaces in Kinematics_spaces_lists.md in both command and observation directions. Record each boundary's inputs, outputs, phenomenon IDs and configured gates, including the implemented baseline and any identity approximation. Follow shared force and geometry inputs at branch joins. For each competing or omitted mechanism, record where it would act, the evidence for its disposition, and what measurement would reopen the decision. Keep the ID in PHYSICS.md and the overview matrix through implementation, acceptance, deferral or rejection. The dashboard inventory follows those rows. Open a work package when there is a specific milestone to pursue.

Work packages are the authoritative technical assignments; their parent GitHub issues coordinate work and track progress. Begin each package with a self-contained, plain-language explanation of the problem, its observable consequences, the proposed work and its success criteria. Distinguish confirmed defects, open scientific questions, proposed model changes and deferred validation. Use identifiers and references for traceability, not as substitutes for explanations. Keep parent issues concise, understandable and linked to the authoritative package.

After a stack decision, record its evidence in the agenda and use
`./hp-sim5-research-program --resume PROGRAM_ID --mode implement` to work
on the agreed matrix. Read the
package under `physics/work_packages/`, its parent issue in Physics Completion,
and the matching rows in PHYSICS_implementation_map.md. Link the investigation,
implementation and validation PRs to that issue. Advance its stage when the
corresponding contract, parity result, or physical comparison is available.
The maintainer decides acceptance, rejection and exceptions.

1. State the mechanism, equations, operating range and coordinate spaces. Read
   the applicable [semantic registry](../../../physics/semantic_registry.md)
   entries and the corresponding section of Kinematics_spaces_lists.md.
   Reuse the owning transform. Assign state initialization, reset and
   activation gates. If a change alters a physical meaning, update the registry
   and affected contract and record explicit human maintainer approval in the
   same PR using the [registry's approval rule](../../../physics/semantic_registry.md#maintainer-approval).
   Apply that rule to scoped omissions as well. Keep an unapproved omission
   visible as an open gap or a proposed exception.
2. Before editing transforms, run `npm run test:kinematics`. Put independent
   reference vectors in `tests/fixtures/kinematics/`. Vary each suspect quantity
   independently and compare intermediate outputs at its boundary. Carry the
   same vectors through the applicable sim, transforms, controllers and autocal. Repeat the
   suite on the candidate. For RRF changes include
   `npm run test:kinematics -- --firmware`. Preserve the reference thresholds.
   Record runtime and state cost where the model runs.
3. Isolate the effect with a controlled on/off comparison. Compare predictions
   to observations on held-out data when available. Record sensor uncertainty,
   machine, configuration, commands, revision and comparison metric. Ordinary
   Hangprinter calibration can use command-only data and fit effective
   parameters when they improve prediction. Record their provenance and
   operating envelope. Claims about intrinsic EA, bearing loss or structural
   compliance require independent evidence. Do not export effective fitted
   quantities into intrinsic physical parameter fields unless independent
   evidence shows that the estimate satisfies the destination field's semantic
   contract. Check recovery against known parameters or independent measurements.
   Residual reduction alone cannot establish accuracy. Use analytic and
   integration cases to close confirmed software defects while hardware
   validation is deferred.
4. Update PHYSICS_implementation_map.md, the package and its underlying
   `physics/status.json` and `physics/evidence.json` entries. Cite tests,
   ablations and scoped evidence (hardware, imported, simulated or synthetic).
   Record the measured result, uncertainty or unresolved gap, and the next
   milestone. Keep existing parity results scoped to the exercised path when
   recording a newly discovered gap. Keep investigation outputs in the research
   corpus. Link approved exceptions to their bound. Regenerate with
   `.venv/bin/python scripts/generate_physics_dashboard.py`, then run it
   with `--check`. Check the package's benchmark history and parent issue
   against the evidence before requesting review.
