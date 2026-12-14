# Agent-facing instruction audit and blinded ablation (2026-12-14)

Auditing all agent-facing instructions in hp-sim5, converting enforceable rules into code/lint/test guards, and pruning 382 lines of stale or redundant prose raised blinded rubric performance across four representative tasks from 7.75/10 (pre-audit) and 6.75/10 (zero instructions) to 8.50/10 (post-audit) while cutting cost by 25% and context by 43% relative to zero instructions ([report](report.md)).
