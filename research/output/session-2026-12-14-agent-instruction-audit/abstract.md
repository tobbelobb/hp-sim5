# Agent-facing instruction audit and blinded ablation (2026-12-14)

Audited all agent-facing instructions in hp-sim5, converted enforceable rules into code/lint/test guards, removed stale or redundant instruction surfaces, and ran a 12-trial single-replicate blinded ablation (`claude-sonnet-5-5`, 4 tasks × 3 arms on identical post-audit code) where the post-audit arm scored 34/40 (mean 8.50/10, $0.1302) vs 31/40 (7.75/10, $0.1244) pre-audit and 27/40 (6.75/10, $0.1740) with zero instructions ([report](report.md)).
