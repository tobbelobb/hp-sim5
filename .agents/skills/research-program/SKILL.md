---
name: research-program
description: Run or resume an hp-sim5 research program using the current coding platform's agents, a durable agenda, optional simulation tools, and fresh evidence review. Use for directed or continuing research investigations.
disable-model-invocation: true
---

Coordinate independent researchers using the coding platform's native agent capabilities, while `hp-sim5-research-program` tracks the durable agenda and investigation identities (`research-program/README.md`). Manager, researcher, and reviewer responsibilities come from `research-program/roles/`.

When spawning agents for independent research, experiments, or adversarial review, prefer fresh context (`fork_turns="none"` where supported). Supply a self-contained task, relevant work package, and evidence paths; inherit conversation history only when the task benefits from it.

Preserve reproducible evidence and useful findings in the research corpus (`research-corpus` skill).
