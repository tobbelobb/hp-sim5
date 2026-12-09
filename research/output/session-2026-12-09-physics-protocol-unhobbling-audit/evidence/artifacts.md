# Evidence access

The repository carries the [ordinary metrics](metrics.jsonl), [grading packets and scores](grades/),
[task prompts and planted patch](tasks/), [follow-up source references](explicit-read.md)
and two retained implementation patches.

The original 24 headless Opus 5.5 trials ran on 9 December 2026 on mighty-fox.
Their source archive is `evidence/transcripts.tar.gz` in the audit checkout on
that host. This is a local artifact and requires access to the originating
machine. The archive is 1,472,706 bytes. Its SHA-256 is
`193f3e1d79830adaf99a1c8599b6aa8606339ce6665688ec7a627300abe461ff`.
It contains the per-run transcript, result, exit status, revision and patch.
From an extracted archive, run `.venv/bin/python <audit>/evidence/scripts/metrics.py <archive-root>`.
The script counts Bash calls containing a direct test-runner invocation.
The count covers attempts and excludes commands that only search for test names.
Ad hoc test execution embedded inside Python code is outside that count.
An inspection of all 24 original tool-call streams found no direct read, shell
reference to the protocol file, or research-program skill invocation.

The follow-up activity is stored in T3 and requires access to the original
project threads. Local partial exports are under `~/unhobble-audit/runs/` on
mighty-fox. The ledger identifies which runs were interrupted and where the
activity records are incomplete.
