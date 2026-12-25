# Hangprinter research tools

Run experiments from your current coding conversation. For previous findings, see the [research catalog](catalog.md) and [experiment lookup](../.agents/skills/experiment-lookup/SKILL.md). For multiple independent investigations, see [research programs](../research-program/README.md).

## Start in your current conversation

Prepare an investigation if you do not already have one:

```sh
./hp-sim5-research-agent --prompt 'Investigate the observed failure'
```

This returns a question, investigation ID, artifact path and role instructions. It starts no simulator. Use the existing ID if resuming. In a platform-provided worktree, bind the ID with `--workspace` first (see [platform setup](../research-program/platforms.md)).

Start a private runtime when you need live tools. Use the returned `tool_connection` path for `TOOL_CONNECTION`:

```sh
./hp-sim5-research-agent --resume INVESTIGATION_ID --start-runtime
.venv/bin/python scripts/research_tools.py list TOOL_CONNECTION
.venv/bin/python scripts/research_tools.py schema TOOL_CONNECTION configure_session
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION runtime_status --summary
```

The supervisor starts without a world. For continuing RRF collection:

```sh
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION configure_session --params '{"configuration":{"machine":"hp3"}}'
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION research_preflight
```

The CLI supports `list`, `list --full`, `schema`, and `call`. A call prints the full response; `--summary` and `--output PATH` reduce stdout or save results. File calls default to 120 seconds; use `--timeout` for longer calls (up to 14500 seconds). After an uncertain mutation timeout, inspect status before retrying.

## Choose an experiment tool

| Need | Tool or guide |
| --- | --- |
| Find previous runs; run local or Colab batches | [Portable simulation runner](../human_docs/simulation-infrastructure.md) |
| Compare motor sequences in a fresh world | `run_experiment`, `read_experiment`, `compare_experiments` |
| Collect encoder sweeps in a continuing world | [Continuing collection](native-collection.md) |
| Run the production autocal workflow | `start_autocal`, `autocal_status`, `cancel_autocal` |
| Inspect the shared browser simulator | `start_browser_service`, `browser_status`, `browser_action` |
| Run socket-dependent integration tests | `start_test`, `test_status`, `cancel_test` |

See the [architecture map](architecture.md) for world ownership, physical configuration versus fit inputs, evidence identity and lifecycle. Tool schemas describe current arguments and units.

### Run a fresh physics trial

`run_experiment` takes a repository USD scene (e.g. `public/usd_scenes/hp3.usda`), 1–10,000 steps and at most one command record per step. A `Move` supplies absolute motor angles in radians; `{}` holds the previous targets. Example:

```json
[{"type":"Move","A":0.0003},{},{"type":"Move","A":0.0006}]
```

Use `commands_file` or inline `commands`. Targets persist after the last command. Telemetry includes step zero. `record=false` skips the RRD but preserves numerical evidence. For raw throughput use the [physics benchmark](../tests/benchmark/README.md).

### Run full autocal

`start_autocal` uses a separate world with its own RRF and collector. Jobs use the [joint procedure](../autocal/README.md#start-a-calibration) with four positions per direction and up to eight profiled attempts. Use `budgets.sweep_points` to set the count. The research preset `sweep_strategy="dense"` requests 20 positions per direction and keeps joint validation. The fit uses the configured radius and buildup. A validated stop alone cannot establish absolute accuracy.

| `recording_mode` | Additional Rerun evidence |
| --- | --- |
| `none` | None |
| `events` (default) | Control and calibration events |
| `sampled` | Events and snapshots every 100 steps |
| `full` | Events and snapshots every 10 steps |

Use only the recording detail the question requires. A [historical benchmark](archive/autocal-recording-performance.md) compares their costs. For standalone autocal, see [headless full-auto collection](../autocal/data/references/extended-reference.md#headless-full-auto-collection).

### Inspect a shared browser page

Open the exact URL from `start_browser_service(record=True)` and use the page ID from `browser_status`. Pause the page and finish active workers before direct motor commands or stepping. `capture_context` (or **Capture for research**) saves a page observation; `capture_native_context` refers to a run and step. Rerun playback does not control a live world.

Hardware movement requires an explicit user request.

## Stop or resume

```sh
./hp-sim5-research-agent --resume INVESTIGATION_ID --runtime-status
./hp-sim5-research-agent --resume INVESTIGATION_ID --stop-runtime
```

Cancelling the chat or agent does not necessarily stop detached jobs. Cancel the specific job to stop its work, then stop and check the owned runtime. A stopped runtime can restart against the same investigation with a fresh world and retained evidence. `--wall-deadline UNIX_SECONDS` can bound detached runtime lifetime.

## Diagnose runtime problems

`research_preflight` checks the configured services without moving the world. The launcher's `--preflight` checks a fresh runtime; `--doctor` additionally checks client access and real simulated collection. If sockets are blocked, run `.venv/bin/python scripts/research_socket_probe.py` in the relevant command context. A socket-capable supervisor can serve restricted workers through the file connection. Fixed supervised test suites are `headless-autocal` and `research-services`.

## Setup and interactive use

Use [platform setup](../research-program/platforms.md) for cloud dependencies. Local simulation needs the Python requirements and [native addon](../src/wasm/cable_solver/README.md).

For an ordinary terminal conversation:

```sh
./hp-sim5-research-agent --codex --prompt 'Investigate calibration reliability'
./hp-sim5-research-agent --claude --prompt-file research/prompts/autocal.txt
./hp-sim5-research-agent --resume INVESTIGATION_ID
```

Options include `--worktree`, `--batch`, `--dry-run`, `--model`, Codex-only `--model-provider`, and client flags after `--`. Viewer defaults to `none`; `--viewer headless` or `--viewer window` enables it. `--session-dir PATH` selects a new artifact path. Resume accepts an ID or existing directory; use explicit IDs for parallel work. `--conversation CLIENT_ID` binds a standalone client conversation.

Each worktree has its own `RRF/build`; see [architecture and build notes](architecture.md) for build isolation and retention.

## Keep the evidence

Commit the report, abstract, provenance, small summary metrics and generated `raw-evidence.json`. Keep raw files in the investigation directory. Use [portable handoffs](handoffs.md) to share selected evidence.

For automatic backups, [sign in to your own Drive](../human_docs/simulation-infrastructure.md#google-colab--drive-authentication) and enable once per clone. CI and other contributors need no access.

```sh
.venv/bin/python scripts/research_evidence.py enable
.venv/bin/python scripts/research_evidence.py list research/output/SESSION
.venv/bin/python scripts/research_evidence.py save research/output/SESSION
.venv/bin/python scripts/research_evidence.py restore research/output/SESSION
```

The launcher backs up on session close. A pre-commit hook retries when you stage a report, abstract, provenance or summary and stages only the receipt. A failed upload keeps local files and stops that commit. Use `save` to retry or back up manual work, `disable` to opt out. Check `list` before storing sensitive data. Hidden files, symlinks, launcher state, scratch and nested investigations are skipped. Keep credentials outside research.

The receipt pins the archive in `My Drive/hp-sim5-research/experiments/research-<sha256>/evidence.tar.gz`. It grants no access. Restore checks the hash and preserves local changes. For older reports without receipts, see the [legacy archive](../assets/README.md).
