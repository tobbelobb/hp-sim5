---
name: research-corpus
description: Find prior hp-sim5 findings and preserve or revise reproducible research knowledge.
---

Start with the [catalog](../../../research/catalog.md) and topic notes. Search abstracts with `.venv/bin/python scripts/research_index.py --search friction --limit 10`. Check the original report, revision and conditions before reusing a result. Use experiment-lookup for runs.

Keep one `report.md` per investigation and a short `abstract.md` linking to it. State the question, result, limits, alternatives and what would change the conclusion. Retain negative results. Distinguish hardware measurements, simulation, synthetic checks and inference. Record revision, patch, inputs, settings, commands, seeds and environment. Update topic notes when conclusions change.

Commit concise findings, `provenance.json`, small `summary-metrics.json` and the generated `raw-evidence.json`. Keep raw files beside the report. Follow [personal backups](../../../research/README.md#keep-the-evidence) before discarding a workspace. A receipt proves identity, not access. Keep secrets outside research.

Audit with `.venv/bin/python tests/python/test_research_corpus.py --investigation research/output/SESSION`.
