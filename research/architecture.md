# Research execution architecture

For usage see [research tools](README.md) and [research programs](../research-program/README.md). This page describes what runs where and how to interpret state and evidence. The [October 2026 investigation](investigation.md) records the historical design rationale.

## Execution paths

| Workflow | World and execution owner | Evidence |
| --- | --- | --- |
| [Fresh trial](../src/python/hp_sim5_research/experiments.py) | A synchronous call starts a native Rust worker in Node with its scene, timestep and commands. | `output/experiments/<run_id>/`: frozen inputs, telemetry including step zero, final observation, optional RRD. |
| [Continuing collection](native-collection.md) | Private supervisor owns RRF, production collector and persistent native Rust world in Node. Python supervises and mirrors observations. | `<session>/native/<world_id>/<job_id>/`: dataset, events, manifest, optional RRD; world inputs in parent directory. |
| [Full autocal](../src/python/hp_sim5_research/autocal_jobs.py) | Supervised production CLI in an isolated headless world with its own RRF and collector. | `<session>/native/autocal/<job_id>/`: logs, datasets, stage artifacts, manifests, traces, optional RRD. |
| [Shared browser](../hp-sim-3d/app/researchControls.js) | The open page owns its Rust/Wasm world and workers; the supervisor can run Vite, RPC and a recorder receiver. | `<session>/native/browser-recordings/`, indexed by page session and scene generation; actual paths from `browser_status`. |
| [Integration tests](../src/python/hp_sim5_research/test_jobs.py) | Supervised pytest process with isolated fixture services. | `<session>/native/tests/<job_id>/`: manifest, logs, JUnit and artifacts. |

Browser and headless simulation share the Rust physics core and JS scene pipeline, but not world state or clocks. [Rerun](../hp-sim-3d/FLIGHT_RECORDER.md) displays recordings. Numerical evidence comes from telemetry, observations and collector outputs.

## World configuration

`configure_session` selects a machine from the [catalogue](../machines/catalog.json), which supplies the USD scene, RRF configuration and layering. Give a machine on the first call. Later calls without one keep the machine and apply specified settings, defaulting omitted spool settings.

- **Physical radii:** unlayered machines accept one radius or one per configured anchor, 1–200 mm (default 30 mm), with zero buildup. Layered worlds use stock 30 mm radii and `2/pi` buildup. HP5 and HP5r accept five unlayered radii. Custom layouts are outside this API.
- **Motors:** closed loop on the scenes' ODrive servo drives, the default of every collection path. `servo_speedup` accepts `"odrive"`, `"perfect"` or a speed-up s ≥ 1, and `open_loop_motors: true` selects open-loop steppers. Omitted settings return to these defaults. `start_autocal` takes `servo_speedup` in `collection`. See [Servo Tracking](../hp-sim-3d/README.md).
- **Fit radii:** `start_autocal` creates a separate stock world. Its radius and buildup arguments are known or initial fit values, not physical scene overrides. It inherits the current machine name if omitted; otherwise it requires a machine.

The [configuration preparer](../src/python/hp_sim5_research/configuration.py) freezes authored, edited and baked scenes and matching firmware settings. Layering precedes baking. Configuration restarts physics, firmware, bridge and encoder references together. `reset_session` repeats the last accepted settings and reloads scene, JS and firmware. Restart the supervisor for Python changes.

## Jobs, stops and recovery

A supervisor can run one continuing collection, one isolated full-autocal job and one isolated test job concurrently. Cancel active collection and autocal before reconfiguration or reset. Reconfiguration closes browser services; reopen the returned URL for a new browser session.

Cancelling collection preserves completed points at the stopped physics boundary, retires firmware and bridge queues, and requires reset before motion. Cancelling full autocal finalizes partial artifacts without applying the current best parameters. A cancelled test is unfinished. Chat interruption and Rerun pause leave jobs running.

Validation/preparation failures preserve the previous world. Firmware startup failure after retirement reports `reset_required`; reset retries accepted settings. Restarting a stopped supervisor creates a fresh world without overwriting prior evidence.

## Evidence identity

Match backend, run/world/job ID, scene generation, recording ID and simulation step or time. Continuing collection records at 10 simulated Hz and at encoder reads; full autocal uses its [recording mode](README.md#run-full-autocal).

Fresh-trial telemetry schema v2 defines `encoder_angle_rad` as the raw unwrapped observation. `diagnostic_encoder_angle_rad` subtracts `diagnostic_encoder_offset_rad`; in position mode `tracking_error_rad` is the diagnostic angle minus target. V1 used `encoder_angle_rad` for the diagnostic angle; use the v2 diagnostic field for comparisons against that historical value.

## Builds and retention

Worktrees build RRF in their own `RRF/build`; missing firmware submodules initialize at recorded revisions. An old shared build symlink may need to be moved aside. `HP_SIM5_RRF_BINARY` explicitly selects an archived executable.

Native builds reclaim unused generations in the default and portable build stores, including when the build is current. References from the current addon, linked worktrees, active processes, local artifact stores and registered research sessions/archives protect a generation, including older records identified by binary SHA-256. Cleanup has a 24-hour grace period and a 15-second scan/hash budget; the reference index resumes partial scans and reuses unchanged records. Explicit build directories outside these stores retain their own generations.
