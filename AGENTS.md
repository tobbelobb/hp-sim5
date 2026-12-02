Use local Python interpreter: .venv/bin/python
Before repeating a simulation experiment, use the [experiment-lookup skill](.agents/skills/experiment-lookup/SKILL.md) to check local and configured Drive artifacts.
Shared runs live in `output/experiments/`. For shared Colab runs, pass `--store gdrive://hp-sim5-artifacts`. Keep research records in `research/output/`.

Store scientific findings in the version-controlled research corpus, not agent-specific persistent memory.
When independently validating previous research, derive predictions from primary evidence before reading earlier agents' interpretations.

For overall physics strategy, read PHYSICS.md.
