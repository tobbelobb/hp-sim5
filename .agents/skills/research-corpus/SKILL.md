---
name: research-corpus
description: Find prior hp-sim5 findings and preserve or revise reproducible research knowledge.
---

The [research catalog](../../../research/catalog.md) is the entry point. Topic notes explain current understanding; original reports and run artifacts supply evidence. Historical findings apply to their recorded revisions and conditions, not automatically to current code.

Search abstracts:

```sh
.venv/bin/python scripts/research_index.py --search friction --limit 10
```

Filters include `--machine`, `--status`, `--revision` and `--evidence-type`. Use experiment-lookup for raw runs. Read the underlying evidence when a claim matters.

## Preserve a finding

One investigation has a canonical `report.md`, a short `abstract.md` (title and one result sentence linking to the report), and supporting evidence. Explain the question, findings, scope, limitations, alternatives and what would change the conclusion. Retain negative results and distinguish code readiness, simulation, synthetic checks, inference and hardware evidence.

Preserve the revision, actual inputs (including dirty source or patch if relevant), settings, commands, seeds, environment and measurements needed to reproduce the result. New investigations can record structured `provenance.json` beside the abstract or in the existing manifest:

- `investigation_id`, `date` (YYYY-MM-DD), `source_revision` (Git SHA)
- `machine`, `evidence_type` (hardware, simulation, synthetic, theoretical, imported, replay)
- `status` (exploratory, reproduced, contradicted, superseded)

Use applicable fields; machine and evidence type may be lists. Keep IDs stable. Evidence copies of existing reports identify the original with `canonical_report` (relative path). Completing a run does not establish a finding status.

When understanding changes, update the relevant topic synthesis and link the original evidence rather than copying the report. Keep small reports, manifests and helpers in Git; store large recordings durably with portable URI, SHA-256, size, provenance and access requirements. Never commit live credentials or `.research-state/` logs. Preserve useful partial evidence and the only remaining copy of a recording.

## Tools

```sh
.venv/bin/python tests/python/test_research_corpus.py --investigation research/output/SESSION
.venv/bin/python scripts/research_index.py
```

The audit checks structure, catalog links, identities and selected investigation evidence. Remote accessibility requires separate verification. Without `--investigation`, the audit checks the whole corpus and reports completeness gaps as advisory. The generated index is disposable; the reports, topic syntheses and evidence are durable.
