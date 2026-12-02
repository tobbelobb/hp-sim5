# Research execution architecture

For commands, start with the [research tools guide](README.md). For results, use
the [catalog](catalog.md). The [October 2026 integration investigation](investigation.md)
records the rationale and early design.

## Ownership

- **Coding platform.** The current conversation manages the research and
  uses its platform's subagents for independent investigations and review.
  The platform owns conversations, worktrees, steering, waiting, and cancellation.
- **Research program.** `hp-sim5-research-program` manages the durable question,
  agenda, investigation IDs, and review bundles. Its `--agent QUESTION` returns
  a handoff for a platform agent. The [program guide](../research-program/README.md)
  covers roles and resume.
- **Individual investigation.** `hp-sim5-research-agent` returns the researcher
  handoff and can start a private supervisor on demand. Standalone `--codex` and
  `--claude` modes also open a terminal conversation with an attachment. The
  supervisor owns its simulation services and jobs and starts without a world.
  See the [launcher](../scripts/research_agent.py) and [runtime](../scripts/research_runtime.py).

## Execution paths

| Workflow | World and execution owner | Evidence |
| --- | --- | --- |
| [Fresh trial](../src/python/hp_sim5_research/experiments.py) | One synchronous call starts a native Rust worker in Node with the supplied scene, timestep, and motor commands. | `output/experiments/<run_id>/` contains frozen inputs, per-step telemetry including step zero, a final observation, and optional RRD. |
| [Continuing collection](native-collection.md) | The supervisor owns an RRF instance, production collector, and persistent native Rust world in Node. Python supervises and mirrors observations for telemetry and recording. | `<session>/native/<world_id>/<job_id>/` contains the production dataset, events, manifest, and optional collection RRD. World inputs live in the parent directory. |
| [Full autocal](../src/python/hp_sim5_research/autocal_jobs.py) | A supervised job runs the production CLI in a separate headless world with its own RRF and collector. | `<session>/native/autocal/<job_id>/` by default, with logs, datasets, stage artifacts, manifests, traces, and optionally an RRD. |
| [Shared browser](../hp-sim-3d/app/researchControls.js) | The exact open page owns its Rust/Wasm world and application workers. The supervisor can run Vite, page RPC, and a recorder receiver. | `<session>/native/browser-recordings/` holds recordings indexed by page session and scene generation. Read the actual paths from `browser_status`. |
| [Integration tests](../src/python/hp_sim5_research/test_jobs.py) | A supervised pytest process runs a fixed suite with isolated fixture services. | `<session>/native/tests/<job_id>/` holds the manifest, logs, JUnit, and fixture artifacts. |

The browser and headless paths use the same Rust physics core and the production
JS scene pipeline. Each world has its own clock and state. [Rerun](../hp-sim-3d/FLIGHT_RECORDER.md)
displays recordings. Numerical evidence comes from telemetry, backend observations,
and collector outputs. Use the [portable simulation runner](../human_docs/simulation-infrastructure.md)
for reproducible standalone runs and batches.

## World configuration

`configure_session` selects a machine from the [catalogue](../machines/catalog.json),
which supplies the USD scene, RRF configuration, and layering. Give a machine on
the first call. Later calls without one keep the current machine and apply the
specified settings with defaults for omitted spool settings.

- **Physical radii.** On an unlayered machine, give a single radius for all
  spools or one per configured anchor, in millimetres. Radii are 1–200 mm,
  default to 30 mm, and use zero buildup. Layered worlds use the stock
  30 mm radii and buildup of `2/pi`. For example, HP5 and HP5r accept five
  unlayered radii. Custom anchor layouts are outside this API.
- **Fit radii.** `start_autocal` builds a separate stock world. The job's
  radius and buildup arguments set known or initial values for the fit.
  The machine selects physical layering. If omitted, the job inherits the
  configured machine's name. It requires a machine when no world is configured.

The [configuration preparer](../src/python/hp_sim5_research/configuration.py)
freezes the authored, edited and baked scenes and the matching firmware
configuration. Layering is applied before the bake. A successful configuration
restarts physics, firmware, the bridge, and encoder references together.
`reset_session` does the same using the last accepted settings and reloads scene,
JS, and firmware sources. Restart the supervisor for Python changes.

## Jobs, stops, and recovery

A supervisor can run one continuing collection, one isolated full-autocal job,
and one isolated test job concurrently. Cancel active collection and autocal
jobs before reconfiguring or resetting. Reconfiguration also closes the
supervisor's browser services. Reopen the URL from a fresh `start_browser_service`
call for browser work.

Use the matching `cancel_*` tool when work must stop. Continuing collection
returns the stopped physics boundary, preserves completed points, retires
the firmware and bridge queues, and requires a reset before further motion.
Full-autocal cancellation finalizes partial artifacts without applying the current
best parameters. A cancelled test is an unfinished check. Interrupting a chat
or pausing Rerun playback leaves jobs running.

Validation and preparation failures preserve the previous world. If firmware
startup fails after retirement, the supervisor reports `reset_required`.
A reset retries the last accepted settings. A supervisor that has shut down
can be restarted against the same investigation with a fresh world.

## Evidence identity

Use the paths returned by the tools. Match the backend, run/world/job ID,
scene generation, recording ID, and simulation step or time when comparing
observations. Continuing collection records at 10 simulated Hz and at encoder
reads. Full autocal records according to the job's [recording mode](README.md#run-full-autocal).
Snapshot files and RRDs preserve observations. Restarting a stopped supervisor
creates a fresh world. Resuming the investigation can reattach to a supervisor
that is still running.

Before comparing fresh-trial telemetry, check the manifest's `schema_version`.
In v2, `encoder_angle_rad` is the raw, unwrapped observation.
`diagnostic_encoder_angle_rad` subtracts `diagnostic_encoder_offset_rad`, the
missed-step diagnostic offset. In position mode, `tracking_error_rad` is the
diagnostic angle minus the target. A v1 manifest marks runs that stored the
diagnostic angle under `encoder_angle_rad`. Use the v2 diagnostic field for
comparisons against that historical field.

The session directory defaults to `research/output/session-<name>/`. Programs
assign subdirectories in `research/output/program-*/`. Launch metadata and
connections stay in ignored `.research-state/`. Cite reusable simulation runs
by ID rather than copying their payloads into every investigation. See the
[corpus skill](../.agents/skills/research-corpus/SKILL.md) for what to retain.
