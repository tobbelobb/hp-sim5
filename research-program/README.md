# Research programs

A research program is a question, a living agenda and a set of independent investigations. The manager adapts research direction as evidence arrives. The coding platform runs and manages the agents; the program CLI stores the agenda and investigation identities.

## Start or resume

```sh
./hp-sim5-research-program --question 'What causes the reversal error?'
./hp-sim5-research-program --resume PROGRAM_ID
```

The returned JSON includes the question, instructions, task, agenda path and investigation membership. For a terminal manager conversation, add `--codex` or `--claude`. The platform's conversation identity is separate from the program ID.

## Independent investigations

```sh
./hp-sim5-research-program --resume PROGRAM_ID --agent 'Test a competing explanation'
./hp-sim5-research-program --resume PROGRAM_ID --agent-id INVESTIGATION_ID
```

Each returns a handoff containing `instructions`, `task`, `id` and `session_dir`. Delegate through the current platform. For an isolated platform workspace, see [platform setup](platforms.md). Use [research tools](../research/README.md) if an investigation needs experiments.

Use the explicit ID when working concurrently: bare `--resume` follows the most recently opened program or investigation on this host.

The current CLI still supports `--mode model-stack` (the default) and `--mode implement`. They are legacy categories, not prerequisites for research; the question determines the work. Existing records retain their mode until the CLI is simplified.

## Storage

```text
research/output/program-ID/
  program.json      # question and membership, maintained by the CLI
  agenda.md         # current understanding and next questions
  session-ID/       # researcher reports and evidence, when created
  reviews/          # optional fixed-evidence reviews
.research-state/    # ignored local runtime and launcher metadata
```

Keep useful findings in the [research corpus](../.agents/skills/research-corpus/SKILL.md). Reopen a committed program by directory on another host; `--agent-id` reconstructs investigation metadata. Stopped worlds and platform conversations are not restored by program resume.

## Fixed evidence for review

When exact committed inputs matter, an optional bundle can preserve selected files and the candidate diff. Example selection JSON:

```json
{
  "claim": "The baseline explains the improvement",
  "scope": "Recorded HP3 measurements; no hardware validation",
  "base_revision": "COMMIT_BEFORE_CHANGE",
  "candidate_revision": "COMMIT_TO_REVIEW",
  "files": ["research/output/PROGRAM/session-ID/report.md"],
  "limitations": ["One configuration"]
}
```

```sh
./hp-sim5-research-program --resume PROGRAM_ID --review selection.json
./hp-sim5-research-program --resume PROGRAM_ID --verify REVIEW_DIRECTORY
```

The bundle reads committed Git blobs, not uncommitted edits (maximum 64 files and 32 MiB). Refer to larger recordings by durable URI and checksum. Verification establishes byte identity, not scientific validity. The returned handoff supports an independent assessment in `review.md`.

## Development reference

`cli.py` manages programs and handoffs, `roles/` contains role prompts, and `evidence.py` creates review bundles. Platform setup is in [platforms.md](platforms.md); [manual-tests.md](manual-tests.md) documents integration smoke tests. Automated tooling tests: `.venv/bin/python -m pytest -q research-program/tests` (no model calls).
