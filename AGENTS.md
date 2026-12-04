Use local Python interpreter: .venv/bin/python

Treat research/output/, research/archive/, research-program/archive/ and planning/done/ as historical evidence, not current implementations or standing instructions. Exclude them from ordinary production-code searches. Access them deliberately through the research catalog and experiment lookup tools.

Before repeating a simulation experiment, use the [experiment-lookup skill](.agents/skills/experiment-lookup/SKILL.md) to check local and configured Drive artifacts.

For fresh physics trials, simulated encoder collection, or full autocal, see
[research tools for your current conversation](research/README.md#start-in-your-current-conversation).
Use `./hp-sim5-research-agent --resume INVESTIGATION_ID --start-runtime` to start the private
runtime on demand, then call its MCP tools through `scripts/research_tools.py` using the
returned `tool_connection`.

Shared runs live in `output/experiments/`. For shared Colab runs, pass `--store gdrive://hp-sim5-artifacts`. Keep research records in `research/output/`.

Store scientific findings in the version-controlled research corpus, not agent-specific persistent memory.
When independently validating previous research, derive predictions from primary evidence before reading earlier agents' interpretations.

For overall physics strategy, read PHYSICS.md.

For kinematics, use the [physics development protocol](.agents/skills/research-program/SKILL.md#physics-development-protocol)
and the applicable package in `physics/work_packages/`. Run `npm run test:kinematics`
before and after transform changes. Record implementation, parity and physical evidence
separately, with links to the checks and measurements behind each change.
