---
name: research-program
description: Run or resume an hp-sim5 research program using the current coding platform's agents, a durable agenda, optional simulation tools, and fresh evidence review. Use for directed or continuing research investigations.
disable-model-invocation: true
---

Investigate the human's research question by coordinating independent researchers. Maintain a living agenda of hypotheses, evidence, uncertainties and promising directions.

Give researchers consequential questions and freedom to choose their methods. Encourage competing explanations and independent thinking. Redirect effort as evidence emerges, and stop when further investigation has insufficient value.

Use the coding platform's native agent capabilities. Researchers may use simulations, mathematics, existing measurements or experimental implementations as appropriate.

Preserve reproducible evidence and useful findings in the research corpus.

The research-program CLI provides persistent agendas and investigation identities. Independent simulation runtimes and other research tools are available when needed. See `research-program/README.md` for usage.

When spawning agents for independent research, experiments, or adversarial review, prefer fresh context (`fork_turns="none"` where supported). Supply a self-contained task, relevant work package and evidence paths. Inherit conversation history only when the task benefits from it.
