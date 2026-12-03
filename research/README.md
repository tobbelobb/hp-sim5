# Hangprinter research tools

Use your current Codex, Claude Code, or T3 Code conversation for research.
hp-sim5 supplies experiment tools and durable evidence. For multi-investigation
work, the coding platform manages researchers and reviewers, and
`hp-sim5-research-program` keeps the agenda, handoffs, and review bundles.
See the [research program guide](../research-program/README.md) for that workflow.

Looking for previous results? Start at the [research catalog](catalog.md) and
use [experiment lookup](../.agents/skills/experiment-lookup/SKILL.md) before
repeating a run. The [architecture map](architecture.md) explains what runs
where. The [October 2026 investigation](investigation.md) records the historical
rationale for these tools. Its proposals and implementation notes describe
the project at the time.

## Start in your current conversation

If the investigation already has an ID, reuse it. Otherwise prepare one:

```bash
./hp-sim5-research-agent --prompt 'Investigate the observed failure'
```

This returns a task, role instructions, an investigation ID and an artifact path.
You can inspect saved data and source before starting simulation. For new
experiments, start the private runtime and use the returned `tool_connection`
file path as `TOOL_CONNECTION`:

```bash
./hp-sim5-research-agent --resume INVESTIGATION_ID --start-runtime
.venv/bin/python scripts/research_tools.py list TOOL_CONNECTION
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION capabilities
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION runtime_status
```

The runtime starts without a physics world. For continuing RRF collection, use
`configure_session` to build one and then check it with `research_preflight`:

```bash
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION configure_session --params '{"configuration":{"machine":"hp3"}}'
.venv/bin/python scripts/research_tools.py call TOOL_CONNECTION research_preflight
```

Use `--runtime-status` to check the detached service and `--stop-runtime` with
the same investigation ID to retire it and finalize partial evidence. A chat
interrupt leaves supervised jobs running. Cancel the specific job to stop
motion, and verify runtime shutdown when the investigation ends. For a child in a
platform-created worktree, use `--resume INVESTIGATION_ID --workspace` to bind
its handoff before starting tools. See the [platform guide](../research-program/platforms.md)
for dependency setup and socket restrictions.

## Choose an experiment tool

| Need | Use |
| --- | --- |
| Find or reproduce a saved run, run a batch locally or on Colab | [Experiment lookup and portable runner](../human_docs/simulation-infrastructure.md) |
| Compare bounded motor command sequences | [Fresh physics trials](#run-a-fresh-physics-trial) with `run_experiment`, `read_experiment`, and `compare_experiments` |
| Collect encoder sweeps in a continuing world with simulated RRF | [Continuing collection](native-collection.md) with `configure_session`, `start_collection`, `collection_status`, and `cancel_collection` |
| Exercise the production one-click calibration workflow | [Full-autocal jobs](#run-full-autocal) with `start_autocal`, `autocal_status`, and `cancel_autocal` |
| Inspect or control the page you and the user share | [Shared browser controls](#inspect-a-shared-browser-page) |
| Check services or run socket-dependent tests | [Preflight and integration tests](#diagnose-runtime-problems) |

Start with the tool schemas returned by `list`. For spool settings, see the
[configuration contract](architecture.md#world-configuration).

### Run a fresh physics trial

`run_experiment` requires a repository USD scene, for example
`public/usd_scenes/hp3.usda`. It accepts 1–10,000 fixed steps and up to one
command record per step. A `Move` sets absolute motor angles in radians.
`{}` holds the previous targets for one step. The same targets persist after
the last supplied command. For example:

```json
[{"type":"Move","A":0.0003},{},{"type":"Move","A":0.0006}]
```

Use `commands_file` for a long JSON array or `commands` for inline records.
`read_experiment` returns the manifest or pages of telemetry, including step
zero. Compare matching scenes, timesteps, and command schedules unless one of
those inputs is part of the hypothesis. Use the
[physics benchmark](../tests/benchmark/README.md) for throughput measurements
that need to exclude experiment telemetry and recording costs.

Open the returned RRD in Rerun when visual inspection matters, and use numerical
telemetry for measurements. Fresh trials accept `record=false` to retain
the numerical evidence without an RRD. Fresh trials also work with
[standalone MCP](../scripts/hp_sim5_mcp.py).

### Run full autocal

`start_autocal` runs the production CLI in a separate world with its own RRF,
collector and optional recorder. Supply a machine or inherit the machine name
from the continuing world. Radii and buildup are settings for the calibration
model. See the [architecture map](architecture.md#world-configuration) for the
distinction between physical settings and fit inputs.

Choose `recording_mode` based on what you need to inspect:

| Mode | Evidence added to the numerical artifacts and command/encoder traces |
| --- | --- |
| `none` | No RRD |
| `events` (default) | Control and calibration events |
| `sampled` | Events and physics snapshots every 100 steps |
| `full` | Events and physics snapshots every 10 steps |

Use `none` or `events` for large experimental matrices. In the
[historical 200,000-step HP3 replay benchmark](archive/autocal-recording-performance.md),
replay and recorder finalization took about 4.8 s with `none`, 5.0 s with
`events`, 5.5 s with `sampled`, and 15.2 s with `full`. RRD sizes were
0, 3.4, 11, and 54 MB respectively. These measurements cover the fixed replay
workload. End-to-end autocal jobs also collect and fit data.

Use `autocal_status` for progress, stop reason and artifact paths.
An `accepted` job reached the CLI's automatic stop and applied parameters.
Measure calibration accuracy separately. Budget stops and cancellations
can leave useful partial evidence. For the standalone CLI and extended RRDs,
see the [headless autocal guide](../autocal/data/references/extended-reference.md#headless-full-auto-collection).

### Plan an autocal investigation

Use [the autocal guide](../autocal/README.md) to choose which stage to reproduce.
Compare selection scores with known geometry on synthetic data and with
prediction errors on whole held-out sweeps or configurations. Track parameter
error, failures, movement count, and runtime separately. Start with saved runs
and a matched baseline before collecting more data. Hardware movement requires
an explicit user request.

### Inspect a shared browser page

Use headless runs for numerical comparisons and the browser for interactive
inspection or browser-specific behavior. Call `start_browser_service(record=True)`
if recording is needed and open its exact returned URL. Get the page ID from
`browser_status` and pass it to `browser_action`. Pause the page and finish
active workers before sending direct motor commands or stepping it.

Use the page's **Capture for research** action or `capture_context` to save a
user observation with the exact page, scene generation, step and numerical
state. Use `capture_native_context` with the run and selected step for native
recordings. Rerun playback controls only the displayed recording. The page and
the supervised collection world have separate physics state.

## Diagnose runtime problems

When a supervised world is active, `research_preflight` checks settings,
firmware/collector connectivity and recorder finalization without moving the
world. The launcher's `--preflight` checks a fresh runtime without opening
a coding client or configuring a world. `--doctor` is an explicit diagnostic
that checks client access and runs a real simulated collection.

If local command sockets are blocked, run
`.venv/bin/python scripts/research_socket_probe.py` from the agent's command
context. A supervisor with socket access can handle collection, autocal and
test jobs via the file connection. Use `start_test` with `headless-autocal`
or `research-services` for the fixed, non-slow integration suites, and
`test_status` and `cancel_test` for their lifecycle.

## Setup and interactive use

The [platform guide](../research-program/platforms.md) covers runtime dependencies.
For local simulation, install the Python requirements in `.venv` and build
the [native addon](../src/wasm/cable_solver/README.md). For a standalone terminal
conversation with a private tool attachment, use:

```bash
./hp-sim5-research-agent --codex --prompt 'Investigate calibration reliability'
./hp-sim5-research-agent --claude --prompt-file research/prompts/autocal.txt
./hp-sim5-research-agent --resume INVESTIGATION_ID
```

Standalone mode uses your existing client credentials. Add `--worktree` for
a launcher-created checkout, `--batch` with a backend and prompt for a
noninteractive run, or `--dry-run` to inspect the command. `--model` works with
either client. `--model-provider` is Codex-only. Pass client flags after `--`.
The Viewer defaults to `none`. Use `--viewer headless` or `--viewer window`
when you need it.

Each worktree builds RRF in its own `RRF/build` directory. The first build
initializes any missing firmware submodules at the checkout's recorded revisions.
For an older worktree with a shared `RRF/build` symlink, move the link aside and
retry. Use `HP_SIM5_RRF_BINARY` to select an archived executable deliberately.

Native builds automatically reclaim unused generations from the default and
portable build stores, even when the build is already current. The collector
checks the current addon, linked worktrees, active native processes, local
artifact stores, and registered research sessions and archives. Older records
can retain a generation by its binary SHA-256. A generation must pass a
24-hour grace period before a subsequent build can remove it. Cleanup has a
15-second budget covering archive scans and binary hashing. The reference
index reuses unchanged records and resumes partial reads across builds.
Explicit output directories outside the default and portable stores keep their
own generations.

Resuming an investigation restores its artifact path. The coding conversation
has its own resume identity, and a stopped physics world starts fresh. Add
`--conversation CLIENT_ID` to bind an existing standalone conversation.

## Keep the evidence

Commit the report and selected small evidence under the assigned
`research/output/` path. Reuse shared run IDs from `output/experiments/` or
`gdrive://hp-sim5-artifacts`. For Colab batches pass
`--store gdrive://hp-sim5-artifacts` to `scripts/hp_sim5_run.py batch`.
Launcher metadata and live connections stay in ignored `.research-state/`.
Use the [corpus skill](../.agents/skills/research-corpus/SKILL.md) to publish or
update findings and the [handoff guide](handoffs.md) to package saved evidence.
