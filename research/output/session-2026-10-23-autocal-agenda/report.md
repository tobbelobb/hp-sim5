# Autocal research allocation after mixed consensus evidence

Status: complete (desk exercise; next numerical assignment not tested).

Source revision: `0606f031a802a5d5e17b7c16fbe4efde6764685b` (task 005 agenda
allocation), building on saved consensus evidence at `166f0352e032266711887d0abd01d194cbd4acf2`.

## Abstract

What should receive the next research allocation after broader replay rejects
blanket finite-prediction consensus membership? This desk exercise compares saved
consensus, ranking, solver-attribution and model-adequacy evidence with current
selection code. CM-E1 reports one gain and two regressions across eight additional
datasets; all three changed comparisons lack common unseen sweeps. The agenda
therefore retains production defaults and proposes a bounded compatible-sweep
search, with at most six later frozen prediction evaluations if eligible data
exist. It compares four routes and demonstrates how withdrawing CM-E1 would
replace that allocation with evidence recovery while preserving other findings.
Direct claim links suffice; no graph infrastructure was added. Saved results
were inspected, not independently reproduced. Some historical raw artifacts are
unavailable here. No fits, selection/prediction experiments, physics, collection
or hardware measurements were performed; improved calibration accuracy is not
established by this workflow result.

## AG-D1: one allocation from scoped evidence

The [agenda](../../../../research/autocal-agenda.md) retains the existing human
goal, compares four routes and makes one allocation. CM-E1 supplies a negative
nonworsening result, not a negative result for every form of consensus. Historical
ranking reports disagree in their net direction but share mixed per-dataset
outcomes and different-fold limitations. Their repeated fixture names and
different composite metrics prevent treating them as independent confirmation
or aggregating them with CM-E1's anchor-only sum.

Current `select_history_plan` ranks individual candidates, then applies consensus
from all scored candidates while retaining the chosen spool model. Its reported
single-fit score is not the applied average's score. `stopping.py` independently
consumes raw-history consensus; a shared-helper change would require trajectory
evidence. These source boundaries match the prior integration and CM-E1 record.
The [saved coverage](../2026-10-23-consensus-membership/results.json) leaves
`flexible_lines_2000`, `ten_points_w_buildup` and `ten_points_w_buildup2` without
a common unseen fold. This supports a later compatible-data check before another
rule or threshold search. It does not establish that extra saved data exist.

Alternatives remain consequential: model bias/identifiability can explain good
prediction with poor geometry; robust fitting can fail before selection; better
collection may be needed eventually. Lane 02's individual/final attribution
correction removes a specific rollback rationale. Lane 01's nominal truth audit
blocks redefining truth to a fitted reference. The fixed-encoder model report
supports a separately scoped sensitivity route, while its low-slip failure
prevents declaring slip the sole cause. These are linked scoped findings, not
proof of a new algorithm or hardware behavior.

AG-D1 is supported as a workflow exercise: a next researcher can reach exact
inputs, source boundaries, rival explanations, decisions and stop conditions
from one ordinary Markdown note. No lookup code was needed. The proposed later
probe is limited to three base histories, twelve candidate files, six prediction
evaluations and 30 minutes; all fresh fits, physics and collection remain zero.

## AG-D2: withdrawing a premise

The [counterfactual exercise](../../../../research/autocal-agenda.md#withdrawal-exercise-what-if-cm-e1-is-unavailable)
removes CM-E1's accuracy and coverage claims together. The exact three-case
probe loses its priority, so recovery/identity inspection replaces it. Earlier
mixed results still justify caution but cannot reproduce the missing comparison.
The initial gains and unrelated truth/attribution evidence retain their original
scope; the model route remains open. No saved claim was actually retracted or
history overwritten. AG-D2 is supported for this worked decision, not a test of
automatic propagation through arbitrary dependencies.

## Verification and limits

[checks.json](checks.json) records the one standard-library inspection: saved
summary/changed-fold consistency, relevant source SHA-256 compatibility, evidence
identities, local links/anchors, prompt/guide discovery and completed queue
dependencies. The first check found no saved stopping.py hash; the corrected
check compares five available source hashes and records stopping.py separately.
Regenerated the catalog, retaining prior entries for absent historical artifacts,
and checked formatting. This is inspection
of producer data and documentation behavior; no saved numerical probe or physics
delivery gate was rerun, since no runtime/dynamics implementation changed.

The initial sanity session, the negative-study paired results, refreshed-reference
comparison JSON and Lane 01/02 raw integration artifacts are absent here. The
agenda links their available reports and labels the distinction. The CM-E1
report, manifest, results, audit and compressed inputs are available. Task 006
provides recovery/export rather than a reason to regenerate expensive evidence.
No independent reviewer or hardware measurement was used.

The task-owned changes add the agenda, its guide/prompt links and this research
record, then complete the queue/progress update. The next scientific assignment
remains proposed; it is not a newly ready development task or an automatic run.

## References

- [Agenda and evidence table](../../../../research/autocal-agenda.md#evidence-that-changes-the-allocation): scoped source reports, revisions, claim dependencies and missing artifacts.
- [CM-E1 report](../2026-10-23-consensus-membership/report.md), [input manifest](../2026-10-23-consensus-membership/inputs.json), [audit](../2026-10-23-consensus-membership/audit.json): scientific evidence reused.
- [Current selection](../../../../autocal/history_selection.py), [validation](../../../../autocal/predictive_validation.py), [stopping](../../../../autocal/stopping.py): inspected source, hashes in checks.json.
- [Research notebook](research.md), [abstract](abstract.md): steering, budget, tested workflow hypotheses and decision handoff.
