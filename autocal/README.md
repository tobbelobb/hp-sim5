# Autocal

Autocal estimates anchor coordinates from motor encoders and commanded loads.
Hangprinter 3, Hangprinter 4, Hangprinter 5, pulley-reduced Hangprinter 5 and
Slideprinter recordings use the same joint closure estimator. It assumes
translation with fixed effector orientation, in three dimensions for the
Hangprinters and two for Slideprinter.

## Start a calibration

Use a fresh dataset path and a known encoder origin. Live collection requires
RRF motor-space moves, encoder and force-mode G-code, and firmware readback for
the encoder scale and positive rope stiffness. The current Klipper shim
supports replay of compatible recordings with a saved encoder scale. Writing
and saving accepted parameters is supported on RRF.

```sh
.venv/bin/python autocal/autocal.py --machine-type hangprinter_3 --headless-sim \
  --dataset output/joint/sweeps.json
```

For RRF hardware, omit `--headless-sim` and pass the server with
`--collector-args --server http://printer-address`. Put `--collector-args`
last. The same collector and acceptance checks run on hardware and in
simulation. On simulation builds, `--collector-args --line-layering` selects
a [catalogued layered configuration](../machines/README.md) where one exists,
including HP5 and pulley-reduced HP5 (`hp5r`).

Stopping a collection early, with Ctrl-C, a termination signal or after an error,
switches the motors back to position mode before the collector exits. This needs a
working connection to the printer and can take 10 s. Autocal prints
`MOTORS MAY STILL BE PULLING` unless the firmware reports position mode for every
motor and has answered every earlier command. Keep the printer's emergency stop within
reach: a lost connection or a killed collector leaves the motors in their last mode.

The collector uses JavaScript to choose force trials and spool coupling
probes by default. For development, `HP_KINEMATICS_CALIBRATION=native`
selects the [portable calibration controllers](../hp_kinematics/calibration/)
with the same G-code transport. It requires a C compiler, Make and Node
headers. This option is independent of the Python winding replay backend.

Simulated closed-loop motors run the scenes' ODrive servo drives, like every
collection world. `--servo-speedup perfect` selects perfect tracking, and
`--servo-speedup S` selects an ODrive sped up S ≥ 1 times. See
[Servo Tracking](../hp-sim-3d/README.md). The headless manifest's `settings`
record the servos that ran.

For `--machine-type slideprinter --headless-sim`, Autocal uses the
[table-supported calibration scene](../public/usd_scenes/calibration/slideprinter.usda)
with the stock Slideprinter RRF configuration. The browser demo scene uses
onboard motors and has timed out in headless force tuning.

Joint acquisition begins by tuning force and checking a geometry estimate from
constant-force sweeps. It then plans new paths with feasible sensor force
profiles and estimates anchors from both sets of observations. Each pose has
one or more spare cable ranges to check the fit. Four settled points per
direction are collected by default. Choose a count of at least three with
`--sweep-points` or use `--dense-sweeps` for ten. The estimator and validation
are the same at every density.

After a rejected sweep with a failed coupling probe, the planner estimates
travel and information from the middle half of each candidate arc. This
heuristic discounts endpoints the geometric model can reach but the sensor
may not follow. It favors paths with room to rewind the sensor spool half a
turn in the first measurement bin in both directions. The collector still
checks the actual encoder motion over the full sweep.

After at least three profiled paths, Autocal checks range consistency and
estimates the effect of omitting each whole path. `--precision` sets the
geometry uncertainty limit in millimetres. Omitting a path must keep estimated
uncertainty within three times that limit and coordinate shift within twice
that limit. The omitted path median cable error must also be at most 0.15 mm.
If only the geometry uncertainty check fails, the planner ranks the next
paths by the largest predicted anchor coordinate variance. Acceptance still
uses the full fit to the measured paths.
`--max-steps` sets the profiled path attempt budget (eight by default).
An interrupted run or a run that exhausts this budget without a validated fit
keeps the measurements and exits before application. Successful RRF application
verifies the fitted settings by readback before sending `M500`.

### Keeping the calibration after an RRF restart

`M500` stores the active calibration in `config-override.g`. If RRF reports
that `config.g` did not execute `M501`, the anchors are active now but will
not load at restart. On a real printer, add `M501` at the end of `config.g`
to load the override file, or paste the printed `M669` and any `M666` or
`M666.1` lines after the existing geometry settings in `config.g`.
Simulator configs intentionally start each run from the configured anchors.

The hardware JSONL `firmware_save` event and headless manifest use
`saved_parameters_permanent` for a successful save. `m501_missing` records
whether RRF warned about missing `M501`. A silent reply does not verify a restart.

## What the fit can identify

| Quantity | Treatment |
| --- | --- |
| Anchor coordinates | Estimated and checked across paths, then written with `M669` on accepted RRF runs. |
| Home range intercepts and effective extension | Estimated inside the fit. Firmware receives no home offset or effective stiffness from these terms. |
| Spool radius `M666 R`, buildup `M666 Q`, gearing and reeving | Configured inputs for converting encoder angles into cable travel. Autocal has no radius or buildup identification, including the former global/per-axis radius searches. Measure or establish these settings independently before calibration. A common length scale error can pass all path checks. |
| Configured positive buildup | Uses the continuous firmware curve with positive per-axis radii and mechanical advantages, one line per spool (`O1` per axis), and `K0 V0`. Accepted fits write anchors while preserving spool and line settings. Real or simulated layer transitions can differ from the curve, in which case validation can reject the run. |
| Intrinsic rope EA and structural compliance | With `Q0`, optional `--compliance-probe` measures fixed-pose responses after the geometry check. Only supported independent evidence and a successful corrective fit can permit `M666 S` or `M666.1 C` writes. `--known-rope-ea` declares a separately established configured EA. Continued-loading runs are report-only. |
| Sheave reversal loss | Optional `--matched-pairs` estimates reversal loss on pulley-reduced HP5 with `Q0`. The fitted loss informs geometry. |

Use the [hardware observation contract](../physics/autocal_observation.md)
for the allowed G-code observations. Instrumented measurements are available
for separate research and verification. They cannot enter ordinary fitting,
planning, stopping or firmware application.

## Where to change the observation model

[JointTravel](joint_travel.py) converts recorded encoder travel to cable mm,
including configured buildup. The geometry seed uses the same conversion and
the saved `mm_per_degree`. It cannot infer scale from historical radius fields.
[Winding replay](spool_replay.py) resolves the command history at a fixed
winding geometry. Replay it again when the candidate material changes.

[SpanLaw](flex.py) relates material and geometric range at fixed load. It
subtracts the extension already present at home, including support flex.
[load_response](range_model.py) evaluates the law at trial poses. Its
`predict_encoder(offsets_mm)` returns cable travel conditional on the replay.
The fitted range intercept appears once. The joint fit, force uncertainty
and rough planner use the same local load response. The point solver uses
the algebraic inverse. Geometry derivatives hold the loads fixed.

[Probe geometry](probes/mechanics.py) sends replayed material directly to
that point solver. Each level uses its sensor command and any constant
force commands. Older probes without sufficient load information retain
a geometric approximation only for unloaded home. The diagnostic
`loaded_pose_probes` counts probes with a load solution. The separate
legacy measurement-strain approximation is limited to eligible HP3 and
HP4 equal-strain point fits.

## Replay and diagnostics

Keep `sweeps.json`, `sweeps.rough_bootstrap.json` and
`sweeps.bootstrap_state.json` together. The marker binds the recorded fit
options and the paired observations. Replay processes the recording as a unit.
Live collection on an existing dataset path is refused. After an interrupted
run, reestablish the encoder origin and use a fresh path.

```sh
.venv/bin/python autocal/autocal.py --machine-type hangprinter_3 \
  --dataset output/joint/sweeps.json --research-replay --report \
  --residuals-csv output/joint/residuals.csv
```

`--research-replay` uses the ordinary hardware observation allowlist and leaves
the firmware alone. `--no-collect` alone can still send settings to RRF.
Replay infers the machine type from the recording if omitted. An explicit
type must match the recording (aliases accepted) for application. Autocal
does not identify the connected printer. Keep
the original machine setup, encoder origin and spool parameters when applying
a recording. Older profiled recordings can be replayed if they contain the
required motor angles, commanded forces, encoder scale and stiffness inputs.
Retired projected-angle and ellipse-only datasets may lack those observations.

The default winding replay uses Python. Set `HP_KINEMATICS_REPLAY=native`
to run the same encoder history through the [portable drum stack](../hp_kinematics/bindings/).
The first call builds a host library with Make and a C99 compiler. The
estimator still chooses the force station, prewind and candidate rope
stiffness. The backend has no access to the printer or simulator. Leave the
variable unset for the independent Python reference.

The JSONL log records fit checks, path omissions, and the proposed commands.
Headless simulation also writes `<dataset-stem>.headless/manifest.json`.
Check its applied commands and final firmware readbacks to verify a run.

Use `--stage-artifacts output/stages` to capture planning and fit inputs.
Snapshots embed the observations and options and can be evaluated without
starting firmware.

```sh
.venv/bin/python -m autocal.tools.replay_stage plan \
  output/stages/joint_001.plan.json --output output/trial-plan.json
.venv/bin/python -m autocal.tools.replay_stage fit \
  output/stages/joint_003.fit.json --output output/trial-fit.json
```

The [extended reference guide](data/references/extended-reference.md) covers
recording options. The [headless benchmark tests](tests/test_autocal_benchmark.py)
exercise all five supported machine types with verified application.
The [calibration-to-first-print benchmark](FIRST_PRINT.md) carries the same
machine state through a firmware restart, homing, a simulated bed survey
on the Hangprinters and a measured print.
The [joint estimator tests](tests/test_joint_sweeps.py) include
Slideprinter planning and replay and the configured-buildup fit and write.

### Where fixed-pose compliance is estimated

Use [compliance.py](compliance.py) for the public estimators, material
stiffness iteration, adaptive stopping and export decisions. Each iteration
uses the same recorded probes with a new trial stiffness.

- [material.py](probes/material.py) reads probe levels, keeps their acquisition
  indices and replays winding history for both endpoints and settling samples.
- [mechanics.py](probes/mechanics.py) evaluates elastic compatibility and its
  derivative with respect to the rope scale, holding structural compliance fixed.
- [steps.py](probes/steps.py) selects force steps and groups verified antiphase
  pairs. [transients.py](probes/transients.py) fits individual settling traces.
- [scale.py](probes/scale.py) fits rope stiffness with configured frame
  compliance. [joint.py](probes/joint.py) estimates both and checks whether
  the measurements distinguish them.

[System identification](compliance_sysid.py) uses the same steps and material
coordinates for diagnostic reports. The [hardware observation contract](../physics/autocal_observation.md)
applies to every stage, including offline replay.

## Simulation verification

These headless trials used the default acquisition and fit settings. RRF
readback confirmed the applied anchors. The path error is the largest median
cable error when predicting one omitted path.

| Scene and spool configuration | Result | Path error |
| --- | --- | --- |
| Stock HP3, Q0 | Anchors saved | 0.021 mm |
| Stock HP4, Q0 | Anchors saved | 0.061 mm |
| Stock HP5, Q0 | Anchors saved | 0.037 mm |
| Stock pulley-reduced HP5, Q0 | Anchors saved | 0.039 mm |
| Table-supported Slideprinter, Q0 | Anchors saved | 0.045 mm |
| HP3 with 0.04 mm line diameter, R30.22 and Q0.0127324 | Anchors saved, M666 readback unchanged | 0.021 mm |

The Slideprinter Colab run `slideprinter-default-224` at `def52bc3` used the
default table-supported fixture with stationary winches and a 150 g carriage.
The initial firmware coordinates were up to 137 mm from the fixture coordinates.
After three rough and three profiled paths, the saved anchors were within 0.17 mm
of the fixture. The benchmark uses scene coordinates only to score the firmware
readback. The fine-line HP3 trial used a copy of the HP3 scene with
`cablePath:halfWidth = 0.00002` m and an HP3 firmware preset with R30.22 on
each axis, Q0.0127324 and K0 V0. The stock layered HP3 and HP4 trials exhausted
their path budgets without applying settings. An independent synthetic payout
replay with Q0.6366 also wrote and verified anchors against the RRF simulator
with unchanged M666 readback. See the [prior geometry trials](../research/output/session-2026-12-13-joint-default/report.md)
for earlier evidence. Hardware accuracy and repeatability remain unverified.
