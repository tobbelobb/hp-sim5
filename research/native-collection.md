# Continuing RRF collection

Use this workflow for encoder sweeps in a continuing simulated machine. RRF
plans G-code, the native Rust world in Node executes it, and the production
[collector](../autocal/control/behaviors/sweep_data_collection.mjs) measures
encoder motion. The transport is named `headless-js`, and the engine is
reported as `rust-native`. Python supervises the services and mirrors
observations for telemetry and Rerun.

Start a runtime using the [research tools guide](README.md), then call
`configure_session` with a machine from the [catalogue](../machines/catalog.json).
This selects a matching scene, firmware, machine type, and layering. HP3, HP4,
HP5, and HP5r have continuing-world configuration coverage. The supervisor
uses the selected machine to generate sweep roles and validate the resulting
dataset. See [world configuration](architecture.md#world-configuration) for
spool settings.

The world's motors are closed loop and run the scenes' ODrive servo drives,
the same default as every collection path ([Servo Tracking](../hp-sim-3d/README.md)).
`configure_session` accepts `servo_speedup`: `"odrive"`, `"perfect"` or a
speed-up s ≥ 1. `open_loop_motors: true` selects open-loop steppers. The world
manifest and each collection manifest record the applied `simulation_settings`.
The trace starts every world with a `service_settings` event, and the replay
applies it. A trace without that event predates closed-loop native worlds, so
its replay uses open-loop motors.

## Collect sweeps

After `research_preflight` passes, call `start_collection`. This HP3 example
collects six points in each drive direction:

```json
{"configs":[{"fixed":[2,3],"drive":0,"sensor":1}],"options":{"sweepPoints":6,"noiseSamples":16}}
```

Omit `configs` to use the generated default for the configured machine.
Explicit configs use zero-based anchor indices. The fixed, drive, and sensor
indices must be distinct, and the fixed set must contain the carrying anchors
required by that machine. The tool accepts 1–12 configurations, 3–100 points
per direction, and a `settling_timeout_s` of 1–120 simulation seconds
(default 30). Inspect the tool schema for force, feed, noise, and fixed-target
options. Fixed targets are in millimetres and forces are in newtons.

Keep the job ID and check `collection_status(job_id)`. The completed
version-2 dataset records both physical drive directions in canonical
drive/sensor orientation. Use `cancel_collection(job_id)` to stop an active
job and `reset_session` before moving again after a failed or cancelled run.

## Clock and encoder reads

The bridge runs fixed 2 ms physics steps. The collector advances simulation
when it waits, and the world stays available for later calls. Wall time
depends on runtime throughput.

A `send_gcode` reply acknowledges firmware planning. An `M569.3` request for
the configured drives drains queued motor motion before returning encoders.
The collector separately checks its stability and vibration windows before
measuring. The WebSocket adapter reports raw, unwrapped encoder angles in
degrees. The collector's `raw_angles_deg` retain the production bridge's
reference-relative convention. Dataset lengths are in millimetres, while
physics lengths are in metres.

## Evidence and lifecycle

A completed job returns paths to the dataset, frozen world inputs, command and
sensor events, manifest, and an RRD when enabled. The manifest includes step
bounds, hashes, effective options, and evidence paths. The trace may include
earlier actions in the same world, and its byte offsets locate the job.

The recorder samples at 10 simulated Hz and at encoder observations. It
finalizes each collection's RRD while the world stays available. Use
`--no-record` on runtime startup to retain numerical evidence without Rerun.
The [recording cost report](archive/autocal-recording-performance.md) records
the trade-offs for historical full-autocal workloads.

On cancellation, the worker finishes the current batch of at most 50 steps
and submits no further batch. The supervisor retires the firmware and bridge
queues and returns the stopped boundary, partial RRD and events when available,
and a `partial-points.jsonl` journal of completed measurements with their
physical roles. A partial journal can explain a failure while a full dataset
requires a completed collection.

The production collector writes a force-tuning sidecar with the selected forces
and tuning diagnostics when it reaches that stage. Later slip recovery can
change the forces. Check the current run's effective options and events when
interpreting the sidecar.

## Replay a frozen collection

Keep the recorded `scene.usda` and `events.jsonl` together in the repository.
Use a trace from the start of one world generation and choose a new output
directory. The replay uses the recorded initial line layering setting when present.

```bash
.venv/bin/python scripts/replay_collection.py PATH/scene.usda PATH/events.jsonl \
  --output output/collection-replay --no-record
```

The replay advances the physics to the recorded steps and compares encoder
reads and sampled effector and cable state. `replay.json` includes the input
hashes and the encoder parity result. Omit `--no-record` to also write a new
RRD. This procedure uses the original schedule without rerunning the RRF
planner or collecting new sweeps.

## Verification

For one simulated HP3 sweep pair, run `./hp-sim5-research-agent --collector-smoke output/collector-smoke`.

`./hp-sim5-research-agent --doctor` runs an explicit simulated collection and
checks the version-2 schema, encoder response, angle-to-length conversion, and
autocal residual loading. A short proof establishes that the collection path
works. Accuracy requires comparisons across independent sweeps or configurations
and appropriate ground truth. Firmware anchor guesses and authored simulator
geometry are different inputs.

```bash
.venv/bin/python -m pytest -q tests/python/test_world_configuration.py
.venv/bin/python -m pytest -q -m slow tests/python/test_native_collector.py
```

See the [original collection verification](archive/native-collection-verification.md)
and [throughput measurements](archive/collection-performance.md) for historical
results. For the isolated full-auto workflow, see [full-autocal jobs](README.md#run-full-autocal).
