# Research platform setup

The research tools work in an authenticated coding conversation with a checkout and Python. Agent delegation and conversation lifecycle belong to the platform, not hp-sim5.

## Isolated workspaces (including T3)

When a platform gives a researcher a separate checkout, bind the prepared investigation there before starting its runtime:

```sh
./hp-sim5-research-agent --resume INVESTIGATION_ID --workspace
```

This reserves the same relative artifact path in the child's checkout without moving existing evidence. Use the actual returned artifact path. A worktree needs the relevant committed source and dependencies. `--worktree` on the standalone launcher is an alternative for terminal use, not a second worktree inside a platform-managed workspace.

## Cloud simulation dependencies

Saved-evidence research and program management need only standard Python. Simulation needs the project's Python, Node, Rust and firmware dependencies. Optional Linux x86_64 setup:

```sh
bash research-program/cloud/install.sh
source research-program/cloud/env.sh
.venv/bin/python scripts/research_runtime_check.py
```

Source `env.sh` in each shell that starts or uses the installed toolchain, including a worker's runtime supervisor. Setup needs network access; browser work additionally needs Chromium.

The file transport lets a socket-restricted worker call a supervisor launched in a socket-capable context. It cannot grant socket access to the supervisor itself. See [runtime diagnostics](../research/README.md#diagnose-runtime-problems).

Before a disposable workspace disappears, preserve useful evidence in Git or durable storage. Live connections and credentials cannot be resumed on another host.

## Anthropic hosted infrastructure

The same filesystem and shell interfaces can be used by Claude Managed Agents or the Agent SDK if the checkout, skills, dependencies and required tools are available. The repository does not provision these services. Managed Anthropic execution has not been validated by the local fixture tests.

References: [Managed Agents](https://platform.claude.com/docs/en/managed-agents/overview), [Agent SDK skills](https://platform.claude.com/docs/en/agent-sdk/skills).
