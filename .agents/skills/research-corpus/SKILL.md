---
name: research-corpus
description: Find prior hp-sim5 findings and publish or revise research reports, evidence references, and topic syntheses. Use when interpreting previous research or updating the research corpus.
---

Research has three useful levels:

- Runs preserve exact inputs, settings, commands, seeds when relevant, code revision,
  environment, measurements, and artifacts. Completing a run does not establish a claim.
- An investigation has one canonical report.md and evidence directory, reused across
  conversations. Keep abstract.md to a title and one result sentence linking to the
  report. Include informative negative results and unresolved contradictions.
- Topic notes under research/topics/ explain current understanding across investigations.
  Keep research/catalog.md as the curated entry point; link original reports rather
  than copying their narratives. Update an existing relevant note before creating one.

Before investigating, search the curated guide, relevant topic notes, and report
abstracts. Use the experiment-lookup skill to find raw runs in local storage and
Drive. Read evidence behind claims that affect your next decision. Historical
results have a source revision and scope; they do not automatically describe today's
solver. Do not load the entire corpus into the conversation.

Search the local abstracts from the repository root:

```bash
.venv/bin/python scripts/research_index.py --search friction --limit 10
```

Search and filter commands cover `research/output` and `research/archive` by
default and return up to 10 results. Text searches rank exact title
matches first, then title substrings, directory names, and abstract text. Combine
`--machine`, `--status`, `--revision` (Git SHA or prefix), and
`--evidence-type` to narrow the results. Each result includes an investigation
ID, date, revision, evidence type, finding status, and a one-sentence finding
with a report link relative to the catalog root (`research/output` by default).
An unknown field was unavailable to the index. Filters require a recorded match.

For new investigations, record structured metadata in a small `provenance.json`
beside the abstract or in the existing investigation manifest. Use
`investigation_id`, `date` (YYYY-MM-DD), `source_revision` (Git SHA),
`machine`, `evidence_type` (hardware, simulation, synthetic, theoretical, or
imported), and `status` (exploratory, reproduced, contradicted, or superseded)
as applicable. Machine and evidence type can be lists. Keep the ID stable when
moving or renaming an investigation. For older entries the index can use the
directory identity and date, plus labeled metadata near the top of the abstract
or report. A completed run alone does not establish a finding status.

If you retain a copy of an existing report as evidence, set `canonical_report`
in the copy's `provenance.json` to the relative path of the original report.
The index and audit use that link to recognize the copy as evidence.

Before publishing, explain the question, comparisons, observed result, strongest
alternative explanation, limitations, and what would change the conclusion. Make
simulation, synthetic, imported, and hardware evidence distinguishable. Separate an
interesting lead from an established improvement, and scientific value from code
readiness. Strengthen performance claims with appropriate baselines, repeated or
held-out comparisons, and uncertainty when the evidence warrants them. Exploratory
work may begin with an unexpected observation rather than a formal hypothesis.

When a finding changes understanding, update the relevant topic synthesis with its
conditions, supporting reports, contradictions or superseded conclusions, and useful
open questions. Update the program's agenda when the finding changes direction.
Fresh review should inspect evidence and reproduce a decisive comparison where feasible.

Keep small reports, synthesis, manifests, and reproducible helpers in Git. Large raw
recordings belong on durable storage available to future cloud runs; record their
portable URI, SHA-256, size, provenance, and access requirements. Moving a recording
is not permission to discard the only copy. Never commit connection credentials or
launcher logs from .research-state/. Retain useful partial and negative evidence;
absence of a final report alone is not grounds to delete an investigation.

Opening a client creates no corpus entry. Do not create placeholder abstracts or
duplicate a session just to resume. Use the assigned artifact path.

Before submitting a report, run the corpus audit from the repository root with
the directory assigned to your investigation:

```bash
.venv/bin/python tests/python/test_research_corpus.py --investigation research/output/<session-directory>
```

The command checks document names, catalog links and duplicate identities across
the corpus. It also checks your investigation for an abstract, a recorded source
revision and references to its evidence. Fix reported issues in your submission
before publishing. Evidence checks recognize local artifacts and supported
remote references. Verify that remote artifacts are accessible separately.

For corpus maintenance, run the same command without `--investigation` to list
all known gaps. The full audit and the pytest check fail on structural errors and
treat completeness gaps as advisory. Use the findings to recover missing
metadata or evidence. Review provenance and inbound links before considering
removal, and preserve useful partial and negative results.

Regenerate the local browsing index after publishing:

```bash
.venv/bin/python scripts/research_index.py
```

The generated index is disposable. Topic syntheses and original evidence are durable.
