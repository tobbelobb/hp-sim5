# Autocal

![Autocal's own logo](autocal_logo_shine.jpeg)

hp-sim5 autocal finds anchor positions and other unknown configuration parameters for overconstrained 3DOF CDPRs.
The basic idea is that a Hangprinter or other CDPR with

 - motor encoders, line odometers or similar line-length-like data, and
 - A torque mode or a force mode that lets motors pull out each others' line via the end effector,

... should be able to "wiggle around a little bit" and through that learn, optimize, or calculate its own calibration parameters.
The user experience is meant to be one-click.
The user should be able to push a button, the machine "wiggles", and is ready to be used once the wiggling is done.
During a sweep, a drive move that leaves measurement preload unchanged uses its
completed encoder quiet check for the next point. The collector keeps fixed-motor
drift checks and all noise samples, and settles again whenever measurement force
changes. This removes a repeated wait without reducing the number of points.
Encoder sampling averages deviations from the first reading, preserving constant
readings exactly and avoiding accumulation error at large unwrapped angles.
The current interface is a terminal call to a Python script. Autocal can reject
inconsistent observations, but smooth mechanical biases can survive with small
fit residuals. The validation report below records measured accuracy and its limits.

Autocal can enable flex with independently known or identified intrinsic rope
EA. Constant-radius drums can use strained storage with that same EA. Autocal
replays recorded winding during the fit and applies the firmware settings only
after selecting the calibration. The existing `--known-rope-ea` option declares
independent knowledge of a physical machine's configured EA when needed.
A legacy approximation or an effective span stiffness can inform a fit.
Neither authorizes automatic firmware compensation. The winding model starts
with 0 N of prewind unless the machine has a separate prewind value.
An uncertain winding history still allows calibration and normal motion.

It does not retract to the anchors in order to find a stable reference point, as this is often highly impractical with huge CDPRs and heavy, expensive effectors.
The wiggling happens inside the machine's comfortably reachable volume.
Calibration starts by tuning forces and measuring encoder noise. Current
joint trials cover simulated four- and five-anchor machines, including
reeved lines. Real machines and a wider range of sizes still need testing.

It's been architected to fit well as a tool for an automated research agent who needs to run autocal experiments on something resembling a physical CDPR.

The code assumes the effector doesn't rotate, so we're talking 3DOF poses, not 6DOF ones.

## Sparse joint calibration

New HP3, HP4, HP5 and reeved HP5 anchor calibrations check the firmware
settings before the first sweep. With zero buildup (`M666 Q0`) and positive
rope stiffness (`M666 S`), standard RRF runs use the joint procedure.
Layered spools keep remeasurement so validated settings can be applied.
Both procedures need a known encoder scale. Start with a new dataset.

```sh
.venv/bin/python autocal/autocal.py --machine-type hangprinter_3 --headless-sim \
  --dataset output/joint/sweeps.json
```

Joint RRF collection requests 6,000 mm/min for drive moves and coordinated
returns, including the return after successful force tuning. It limits initial
positioning to 1,400 mm/min on four-line machines and 2,400 mm/min on
five-line machines. Corrections and recovery stay at or below 1,400 mm/min.
Other procedures still default to 1,400 mm/min. The single collector option
`--feed` sets the drive and return speed and also limits the slower moves.
For example, append `--collector-args --feed 1200` to cap all of these
moves at 1,200 mm/min. For coordinated returns the speed refers to the fastest
motor, in the firmware's configured distance units.

Even before homing, RRF applies each drive's `M203` speed and `M201`
acceleration limits to `G1 H2`. A slower drive can limit the whole return.
The collector waits for `M400` before reading encoders or changing modes.
These raw moves bypass Cartesian workspace checks. The limits depend on
correct gearing and reeving, and do not bound torque-mode pullout or prove
safe cable loads. See the [firmware checks and fresh geometry trials](../research/output/session-2026-12-14-autocal-holdout/report.md)
and the [original timing study](../research/output/session-2026-12-13-autocal-tempo/report.md).

Choose acquisition density with `--sweep-points N` (at least three for joint
collection). The `--dense-sweeps` preset means ten positions per direction.
An explicit count takes precedence. Neither changes the estimator, validation
or default path budget. Use `--joint-sweeps` to require joint validation.
A failed joint fit stops without switching procedures.

Spool searches and overrides, constant-force collection, ellipse reference
fits, disabled home offsets, zero precision, multiple fit variants and the
Slideprinter still use specialized procedures. Solver and filter options for
the ellipse fit cannot tune joint validation.

The mode retains the constant-force paths and adds new paths with varying
sensor force. It uses four settled positions per direction on HP3, HP4,
HP5 and reeved HP5. This gives each half of an alternating-point
repeatability check at least two readings in each direction.
Use `--sweep-points 3` for the sparser design.
Every proposed path needs a feasible force table. The fitter accounts for
the way a force error on one motor changes extension on several cables.
It also estimates a common extension multiplier and home range offsets.
With a timed command history and configured force limits, the fit tracks how
much stretch may remain as a line pays out and winds in. It evaluates that
stretch at each measurement's sampling time, which can come after the last
stored encoder read. Without a measurement time on the history clock, the
term is left out. With motor step
counts it can also estimate periodic force errors from the encoder angles.
The fit drops unsupported corrections before checking paths. Standard
calibration saves the validated anchors and can enable supported firmware
compensation. The shared multiplier, motor phase, slow recovery and
estimated pulley loss stay in the fit.

After at least three profiled paths, Autocal estimates how much the anchors
would move if it lost each path in turn. It also checks the omitted cable
readings and the remaining geometry. The omission checks are local linear
estimates. `--precision` sets the local uncertainty limit in mm. The limit
after removing a path is three times as large, and the shift limit is twice
as large. A path's median predicted cable mismatch must stay within 0.15 mm.
An isolated point more than ten robust scales from the fit loses its weight
after three iterations. The fit keeps every observation in the winding history
and in the validation statistics. It never removes half or more of a path this way.
The [dense replay and disturbance results](../research/output/session-2026-12-13-joint-consolidation/report.md)
show where the new estimates improved or regressed.
The [new default trials](../research/output/session-2026-12-13-joint-default/report.md)
cover four new geometries, the benchmark machines and optional measurements.
The [initial comparison](../research/output/session-2026-12-12-autocal-design/report.md)
and [load history tests](../research/output/session-2026-12-13-joint-history/report.md)
measure accuracy and collection time in simulation. The errors vary by machine.
These results have yet to be verified on hardware.

`--max-steps` counts attempted profiled paths after startup (default 8).
If the fit fails to converge or losing one path leaves the geometry
underdetermined, Autocal keeps the measurements and plans another path
within that budget. If an attempted upper line length beyond the measured
range fails, the next search stays closer to a length that worked. After
three such failures the planner searches inside the measured range. Failed
moves remain in the winding history. The profiled grid starts at seven values,
plus the observed bounds. The planning flags `--candidate-count`, `--delta-min`,
`--delta-max` and `--min-fixed-delta-spacing-mm` apply after the rough pass.
Invalid inputs and gaps in the encoder history stop
collection. Interruption or exhaustion without a validated fit leaves
the settings unchanged.

Keep the dataset, its `.rough_bootstrap.json` recording and its
`.bootstrap_state.json` marker together. To inspect the example above offline
without writing settings, run

```sh
.venv/bin/python autocal/autocal.py --machine-type hangprinter_3 \
  --dataset output/joint/sweeps.json --research-replay --report \
  --residuals-csv output/joint/residuals.csv
```

`--no-collect` alone can still send settings to a configured firmware server.
The marker binds both files to the recorded precision, reading choice and probe
settings. A complete joint dataset is replayed as one unit and cannot be extended.

With zero buildup, `--compliance-probe` requests separate fixed-pose measurements
after the geometry check. The adaptive schedule and probe limit also work here.
Only independent probe evidence can enable material writes. A successful refit
and the usual path checks are required. Effective stiffness stays internal.
`--known-rope-ea` preserves S when an independent measurement supports that choice.
`--matched-pairs` estimates reversal loss on the reeved HP5. `--force-contrast`
alternates nominal and higher feasible pulls, subject to the same force limits.

An explicit `--joint-sweeps` run with known nonzero buildup is **report-only**. The angle
conversion uses firmware R, U, O and Q, with one line per spool and K0 V0.
This mode excludes probes and reversals. The ideal payout test passes, but
a layered HP3 simulator run stopped before validation. Check the
[trial limits](../research/output/session-2026-12-13-joint-default/report.md)
before using estimates from a layered machine.

A coherent scale error can pass every path check. Verify the spool radii,
reeving and gear ratios independently before relying on absolute dimensions.

## Measurement and planning

Autocal collects sweeps and fits anchor positions to every point's line lengths.
Each point has more lines than the effector has coordinates, so the spare lengths
check that point on its own, and disturbed points are rejected.
It ranks new sweeps by information gain. In the remeasurement procedure on profiled four-line machines, a held
pair already two sweeps ahead of another candidate pair gets lower priority.
Every proposed move still needs a feasible force profile. Spool radius and
buildup fitting use a separate history selection policy.

On HP3, HP4 and both HP5 variants, new default runs use a per-point sensor force
profile computed from rough anchors, mover weight, strand counts and reeving. Before using
those anchors to set forces, a two-start point fit must pass a local geometry
check: full rank, at least 80% inliers, and at most 25 mm estimated parameter
standard deviation using a 0.5 mm minimum line-error assumption. Weak geometry
triggers additional constant-force sweeps, up to nine; failure stops collection
and preserves `*.rough_bootstrap.json` and `*.rough_bootstrap_checks.json`.
An atomic `*.bootstrap_state.json` marker prevents a restarted command from
using incomplete rough or remeasured data. After interruption or rejection, use
a fresh dataset path after reestablishing the encoder origin; partial evidence
is retained. A remeasurement run can continue only with valid force inputs
and the same force-profile policy; older profiles remain replayable offline.
These are observability checks, not bounds on systematic mechanical errors.

### Dense remeasurement

When a specialized run requires remeasurement, it repeats the rough paths. Only
the profiled observations enter the refinement fit. Autocal checks each eligible
anchor estimate against the original constant-force paths. Two successive fits
that predict those paths worse can stop collection and retain a previous fit.
When at least half the refined points have an accepted extra range, Autocal
uses its existing redundant-range stops. The rough paths still produce diagnostics.
The comparison accounts for variation between paths and the 0.02 mm range
noise floor. Among earlier fits with comparable predictions, the fit least
sensitive to omitting a sweep wins. A numerical failure leaves that fit
unscored and normal stopping rules continue. Malformed recording data raises
an error. The log records the path errors and
selected iteration. `--precision 0` disables this stopping check.
Resuming constant-force data
keeps constant-force collection so the two measurement models are never mixed.

Joint startup uses the largest encoder excursion from force tuning to size
the first moves. It uses half that distance with four anchors and 55% with
five. Without a usable excursion it still measures one separately. On HP3
and HP4 the first path takes in half a step on the carrying line to vary the
measurement height. The profiled planner keeps at least 50% of that line's
estimated home span to leave room for the lower lines to move.

Automatic HP3/HP4 planning expands each successfully measured fixed-target range
by one initial excursion. The initial `max_travel_mm` no longer imposes a
permanent travel ceiling or a sum-of-fixed-deltas budget. Planning uses measured
sweeps and fitted geometry. Carrying D remains fixed, and force feasibility,
position tracking, slip and stability checks still apply. Explicit delta bounds
remain available. Planning keeps every predicted position at least 10% of each
anchor's home distance away from that anchor.

The first three nonempty sweeps require measured sensor rewind of half a spindle
turn before taking data. Later points may use a smaller reserve only after a
reversible local encoder-coupling test at their intended measurement force.
Both raw readings and noise means must satisfy the reserve or the tested interval.
On later joint sweeps, if the first point is near the payout limit, the
collector tries half a bin farther in and measures again under the new force.
It maintains tension as the requested force rises and reapplies preload when
the force drops. Ordinary joint sweeps reverse directly from the last point
and check the fixed lines again. Retries, matched pairs and compliance probes
still reposition.
Unmeasurable later sweeps return to origin and record boundary evidence so planning
can try another configuration without refitting unchanged data. Rejections consume
the overall budget, not convergence patience. Failed movement or recovery stops
collection; each commanded return is checked before another motor enters force mode.
Coupling tests establish local transmission, not absolute spool occupancy.

Force tables preserve the reeving-aware strain target rather than clamping it to
a minimum force. Infeasible tails are removed, and measurements stay within the
table's support. Commanded profiles do not guarantee actual equal strain: friction,
force tracking and unequal compliance can still bias the observations.

Fresh HP5 and HP5 pulley-reduced runs measure the remaining free low line from
**the first sweep**. Pullout and travel keep the low compliant force, so a line
can visibly sag during those phases. Before recording a measurement, both sensor
lines are preloaded. The spare sensor holds five times the tuned start force,
capped at the tuned maximum. The collector checks its encoder during ordinary
sweep motion. After two consecutive steps with a same-direction response above
the measured noise, the current fifth range enters the fit. A frozen encoder,
a change of direction or a gap in the samples breaks that sequence. Rejected
ranges still contribute their commanded force to the static load model.

HP5 fits use every accepted range with its physical anchor identity, home offset,
reeving and per-pose stretch correction. The bootstrap uses the rough
anchors to compute the equal-strain force profiles. Candidate
ranking includes future fifth ranges, and uncertainty uses the force-aware
residual. Dense HP5 applies the newest admissible anchor and offset estimate that passes
the sweep-jackknife check. Historical datasets retain their collection policy.
`--no-extra-sensors` on the collector retains the legacy compliant-line policy.

### Dense HP5 stopping rules

HP5 can stop after two successive well-constrained fits with range RMS at most
0.05 mm, estimated maximum anchor standard deviation at most 1 mm, at least four
sweeps and extra ranges accepted on at least half the points. The fits must use
new measurements and agree within 2 mm in every anchor coordinate. The stop reason
is `good-fit`. HP5 and HP5r can also stop with `stable-estimate` when two
successive new sweeps meet the same coverage and rank checks, range RMS is at
most 0.12 mm, sweep jackknife is at most 2 mm, and every anchor coordinate moves
by at most `--precision` (default `medium` = 1 mm; `low` = 5 mm, `high` = 0.5 mm, or a numeric distance in mm) on each update. These checks measure consistency
and observability. `--precision 0` disables both early stops.

`--fit-home-offsets` is enabled by default. It estimates the non-translational
home-length offsets with the point fit before the anchor fit. Offsets are only
fitted once the data determines them (posterior standard deviation below half the
5 mm prior), and are dropped if they land beyond two prior sigmas or push an
anchor onto its bound. With the first three HP3/HP4 sweeps, which all hold D,
D's offset trades against D's height and is skipped.
Use `--no-fit-home-offsets` and `--no-equal-strain` for ablation comparisons.

On HP3, `--fit-force-ripple` tries a periodic sensor-force correction when the
point fit has enough equal-strain sweeps with fitted home offsets and encoder
angles. It uses a single frequency shared by the sensor motors, with a separate
amplitude and phase per motor. If the period or improvement fails validation
across sweeps, autocal uses the ordinary home-offset fit. The correction applies
to the fit's ranges and leaves the recorded forces and configured stiffness intact.

The specialized point fit (`pose_fit.py`) supports all Hangprinters. It uses all
ranges, including HP5's extra ones, and the force-aware stretch model, and it
does not need sweeps of any particular shape. It tolerates disturbed data: a
bounded loss limits each point's pull, and points whose misfit exceeds
`REJECT_SCALES` robust scales are dropped and the fit repeated. Each point has
n - d spare ranges, so a line pushed aside or a glitch shows in that point alone.

### Changing a range or load model

The point fit and sweep planner use the same physical parameters. Start at the boundary that owns the quantity.

| Change | Implementation |
| --- | --- |
| A recorded range, setpoint or encoder reference | [pose_observations.py](pose_observations.py) maps sweeps to point rows, including missing ranges and reversed sensor roles. [spool_replay.py](spool_replay.py) resolves winding forces and the order of reads across collection sessions. |
| A force transmission or material law | [range_model.py](range_model.py) solves static equilibrium at each trial pose. [flex.py](flex.py) owns the material-to-loaded-distance law and its rope and support compliances. |
| An estimated parameter or its prior | [pose_fit.py](pose_fit.py) fits anchors, offsets and optional spool parameters. [stretch_varpro.py](stretch_varpro.py) fits the linear stretch and force terms using the same observations. |
| The information a sweep would add | [range_information.py](range_information.py) eliminates the unknown point positions from the derivatives. [pose_planning.py](pose_planning.py) supplies candidate geometry and commands and ranks the sweeps. |

One fit prepares its winding correction at the current intrinsic rope stiffness. Offset trials and radius searches reuse it. A new stiffness estimate requires a new material replay. Geometry, force balance and span extension are evaluated together at each trial pose. The choice to apply a fitted parameter to firmware belongs to the fit stage and its export checks.

`--ellipse-fit` fits the anchors with `ellipse_fit.py` instead: each
point's distance in mm to its sweep's predicted drive/sensor ellipse and, on HP5,
to one drive/extra-range ellipse per accepted extra range, after the same stretch
correction, robust loss and point rejection. It needs sweeps with two held lines,
takes held lines at their commanded lengths, and is a reference: the point fit
runs beside it and their difference is logged. Accuracy is within about 0.5 mm of
the point fit on recorded benchmark sweeps, but worse with encoder noise on held
lines, which the ellipse model cannot attribute.

Spool searches (`--find-radii`, `--find-buildup-factor`) on Hangprinters use the
point fit too (`spool_fit.py`): every length is recomputed from the recorded motor
angle with the firmware spool formula, a global radius is profiled on a grid with
the anchors refitted at each value, then radii and anchors are refined jointly.

Slideprinter uses the shared joint calibration on RRF with zero spool buildup
and positive configured rope stiffness. Older 2D recordings and Slideprinter
spool searches can use the legacy ellipse calibration in `autocal/slideprinter_2d/`. Each 2D
sweep holds one line, so its circle in the plane constrains the geometry more than
a 3D sweep's circle does; the point fit was clearly worse on the six recorded
slideprinter spool datasets (28-64 vs 5-27 mm summed anchor and radius error on
the same full data), so that package is kept for them only.
`tools/disturb_dataset.py` injects disturbances: the `disturbed_benchmark_*`
regression datasets hold two pushed lines and 3% outliers, and the
`noisy_*mm_benchmark_*` ones Gaussian encoder noise of 0.05, 0.2 and 0.5 mm.
Joint spool/offset fitting is not implemented: spool searches turn offset fitting
off (an explicit `--fit-home-offsets` is an error) and retain constant-force collection. Historical projected
datasets remain replayable, but `--project-zero-tension` collection is retired.

Sweep lengths alone cannot locate physical home under a change of tension.
For HP4 equal-strain collections with free anchor height, the fitter estimates
the change from slack ABC lines at encoder zero to the recorded strand target.
It adds `(strand_tension_n / S) * (home_distance_mm + Y/U)` to each ABC
range and fits the remaining D offset. The home distances come from the fitted
geometry. This approximation assumes negligible initial ABC tension and uses
the configured line stiffness. Collections without a common recorded target
or usable M666 S, Y and U retain the existing offset fit.

Fixed-pose compliance probes are off by default. Use `--compliance-probe` on either backend to request probes after a checked encoder bootstrap. Autocal uses those fitted anchors to cap probe forces.
The [hardware observation contract](../physics/autocal_observation.md) lists the available inputs and firmware parameter assumptions. Each force step records an encoder
time-series trace throughout the transition and settling window (`level.trace`)
and reuses quiet tail samples when sufficient. Production calibration defaults
to the settled-endpoint estimator (`--compliance-estimator settled`). Pass
`--compliance-estimator transient` to opt in to the experimental step-transient
decomposition (`autocal/compliance_sysid.py`), which separates apparent
instantaneous stiffness from exponential step transients and filters
friction-reversed baseline steps when companions show >15% reversal deadband.
Because single load steps confound cable viscoelastic creep with pulley bearing
friction, motor dynamics, held-motor motion, and prior loading history,
`compliance_diagnostics.system_identification` reports apparent transient
compliance and keeps cable hysteresis and slow recovery marked unidentified.

Acquisition cadence is configured orthogonally from estimator selection: use
`--compliance-bootstrap-sweeps N` for a fixed bootstrap probe count,
`--compliance-probe-schedule adaptive` (default `all`) to stop probing once
between-cycle and between-sensor stiffness uncertainty and coverage pass
sufficiency checks, or `--compliance-probe-placement sweep-end` (default
`subsweep`) to probe only after the final sub-sweep. `compliance_sysid.py`
also reports an experimental `force_dependent_stiffness` (`EA(F)`) diagnostic comparing `[1x->2x]` and
`[2x->3x]` loading increments.

For full simulation sanity checks, run `python -m autocal.tools.sanity_battery
OUTPUT --machine hangprinter_3` with `.venv/bin/python`. Use `--stiffness 12000`
or `--scene public/usd_scenes/hp4_worn_bearings.usda` for controlled variants.
It retains provenance and both absolute and translation-aligned anchor errors,
and fails unless normal completion meets `--max-error-mm` (default 1 mm).
The default scorer uses the catalog firmware geometry as the simulated reference. When the scene or initial firmware coordinates differ, supply an independently verified scene reference.

The [workspace validation report](../research/output/program-2026-11-15-review-and-harden-stretch-insensitive-autocal-robust-bootstrap-h-3fa9855a/validation/workspace-expansion/report.md)
preserves the current full-path trials, actual sampled coverage, recorded-data
ablations and negative results. Passing the coordinate gate in one simulated case
does not establish a hardware accuracy guarantee.

For fast same-data comparisons, use `python -m autocal.tools.compare_fit_replays
FIT_STAGE OUTPUT OPTIONS.json... --reference-m669 REFERENCE.txt --joint`.
Each options file is an explicit JSON override such as
`{"fit_home_offsets":false}` or `{"fit_home_offsets":true}`. Results include
the ellipse fit and production point fit; `--joint` additionally fits raw data
with its own offsets and explicit position variables. It shares neither the
ellipse's length-offset estimates nor its filtering, and is an offline baseline,
not a replacement for production sweep rejection. Frozen historical log
regressions remain in `tools/regress_calibration_logs.py` with their original
no-offset model; matching those references alone does not establish accuracy.

The archived terminal-validation pilot is replayable with
`tools/replay_stage.py terminal`. Its live collection/application option was
removed after mixed accuracy results and review findings about output overrides,
firmware state and interruptions. Offline comparison does not prove physical
accuracy or the freshness of a supplied recording.

## Everyday and research options

Start with ordinary help for routine calibration:

```bash
.venv/bin/python autocal/autocal.py --help
```

It groups machine/model settings, collection and simulator options, and output.
The usage line stays short. Solver budgets, robust filtering, experimental
objectives, movement scoring, run comparisons and diagnostic exports appear in
extended help:

```bash
.venv/bin/python autocal/autocal.py --help-research
```

Both views describe the same parser and defaults. Research options remain directly
usable in normal commands; no extra switch is needed to enable them. The existing
machine aliases and collector forwarding are unchanged. Put `--collector-args`
last because it consumes the remaining arguments.

For replay without new measurements:

```bash
.venv/bin/python autocal/autocal.py --machine-type slideprinter \
  --dataset PATH_TO_SAVED_SWEEPS.json --no-collect
```

Use `--research-replay` for a report-only fit of a historical archive. It
accepts stale legacy bootstrap hashes, uses the hardware observation allowlist,
and issues no firmware commands. Live restart verifies the original legacy
hashes before updating the bootstrap marker.

Recovery orchestration lives in `fit_recovery.py`: restore filtered sweeps/points,
then optionally seed from an endpoint-preserving sparse subset and refine on the
full data. `stopping.py` owns stable-estimate stopping, uncertainty patience and the
stop-file check. The main loop handles collection and applies the newest fit.

## Python dependencies

The root `requirements.txt` covers the Python dependencies in `autocal/`.

JAX is optional. The default `--optimizer-mode fast` uses it on the CPU.
Autocal falls back to numerical gradients when JAX is unavailable.
Use `--optimizer-mode legacy` to disable the JAX objective.

JAX saves compiled CPU objectives in `output/autocal-jax-cache` for reuse across
launches. Set `JAX_COMPILATION_CACHE_DIR` to choose another directory, or
`JAX_ENABLE_COMPILATION_CACHE=false` to disable disk caching. Explicit user
settings are preserved; in-process JIT reuse also remains active.

JAX 0.9.2 prints a spurious native PJRT compatibility warning on disk-cache hits
([upstream issue](https://github.com/jax-ml/jax/issues/36294)). Autocal defaults
`TF_CPP_MIN_LOG_LEVEL` to `2`, suppressing native C++ INFO and WARNING messages
while retaining errors and Python warnings. Set `TF_CPP_MIN_LOG_LEVEL=1` to
restore native warnings, or `0` for INFO too.

Within each spool/filter pass, repeated exact radius/buildup models reuse up to
16 transformed datasets and their existing residual evaluations. This bounded
cache is discarded after the pass and needs no setting.
Model transformations inside fitting copy length records and configuration,
while borrowing read-only encoder/noise metadata. The public transformation
helper still deep-copies metadata by default.

From the root of the hp-sim5 repo, run:

```bash
.venv/bin/python -m pip install -r autocal/requirements-jax-cpu.txt
```

Check the installed JAX version:

```bash
.venv/bin/python - <<'PYCODE'
import jax
print(jax.__version__)
PYCODE
```


## Quick start (simulation)

Run complete simulated full-auto calibration without a browser:

```bash
.venv/bin/python autocal/autocal.py \
  --headless-sim --machine-type hangprinter_3 \
  --dataset output/headless-trial/sweeps.json
```

`--headless-sim` implies `--sim` and requires the built RRF simulator and Node
dependencies. It starts RRF and the production JavaScript physics/collector in
Node. `hangprinter_3`/`hp3` select the HP3 scene and firmware configuration;
`hangprinter_4`/`hp4` select HP4; `hangprinter_5` and
`hangprinter_5_pulley_reduced` select HP5. Cubecorners and Skycam also have
scene/config pairs. `slideprinter` uses the
[table-supported calibration scene](../public/usd_scenes/calibration/slideprinter.usda)
with the stock Slideprinter RRF configuration. The browser demo has onboard
motors and unsupported out-of-plane motion. It timed out waiting for stable
encoders during force tuning in the same headless procedure. There is no
headless preset for Klipper.

Bootstrap, force autotuning, default point counts/noise sampling, fitting,
adaptive sweep selection and automatic stopping use the existing full-auto
loop. At acceptance, the headless backend applies both M669 and M666. One world
continues across collections and fitting passes. Collector waits advance fixed
physics steps; settling/noise timestamps use simulation time. `--speedup` retains
its collector timing semantics and is independent of Node's wall throughput.

Dataset/replay, fitting, logging, `--no-collect`, `--hp-sim-reset`, configuration
overrides and raw `--collector-args` work as usual. `--hp-sim-reset` resets once
before the first collection. Owned services stop at exit; `--keep-sim-alive`
retains them after a successful run. Explicit `--server` or
`--no-spawn-rrf-simulator` uses an existing RRF service, which autocal does not
stop. Its reported initial/final firmware parameters are captured separately
from the requested configuration file.

The printed `<dataset-stem>.headless/manifest.json` records backend, scene,
baked scene, configuration, RRF and source hashes, service ownership, simulated
and wall time, stopping reason and applied parameters. Repeated invocations
retain numbered artifact directories. Each collector output has an adjacent
`<output>.partial-points.jsonl` with completed measurements and their sweep
configuration/service identity, including on failure or interruption. Partial
journals are evidence; they are not complete datasets or resumable worlds.

Add `--extended-reference` to record physics, Python logs and stage artifacts,
collector commands/replies and measurements in one `.rrd`, without a browser
or live Viewer. Autocal starts and finalizes its own recorder in the headless
artifact directory. An existing recorder can instead be selected with
`--extended-reference-ws URL`. See the
[extended reference guide](data/references/extended-reference.md#headless-full-auto-collection)
for sampling, clocks and ownership.

Verification includes a fresh HP3 global-radius run through normal automatic
acceptance and independent three-sweep Chromium/Node collection with identical
forces/span and the default 10 points per direction (60 points total):

```bash
.venv/bin/python -m pytest autocal/tests/test_headless_sim.py -q -m slow
```

The matched-input comparison allows three RRF reporting quanta (0.03 degrees)
for raw encoders and noise means/deviations, 0.01 mm for collected
lengths/setpoints, and one 2 ms fixed step for sample durations. Timestamps must
be finite and monotonic; absolute timestamp differences are reported separately
because independent settling can cross a quiet-window boundary later.
Force/span selection is held
fixed for parity; independent adaptive autotuning can choose different spans.
The fresh full-auto test separately exercises default autotuning, later sweep
selection, patience stopping, final firmware application and process cleanup.
Automatic completion does not guarantee calibration accuracy: inspect the
solver's reported fit quality and uncertainty.
See [measured verification results](../research/archive/headless-autocal-verification.md).

### Slideprinter firmware-in-the-loop result

The calibration scene has a 150 g carriage, three stationary winches and
elastic cables with 20,000 N axial rigidity and 528.3 mm of cable upstream of
each guide. The table supports the carriage weight. The firmware starts with
its stock anchor coordinates, up to 137 mm from the fixture coordinates.
The benchmark uses the scene coordinates only to score the final firmware
readback.

Run the default procedure with a fresh dataset path.

```bash
.venv/bin/python autocal/autocal.py --headless-sim --machine-type slideprinter \
  --dataset output/slideprinter/sweeps.json
```

In the 2026-12-15 Colab run `slideprinter-default-224` at `def52bc3`, the default joint procedure collected 24 encoder
points on three rough paths and 24 on three profiled paths. The maximum
leave-one-path-out prediction error was 0.045 mm and the largest anchor
coordinate shift under path omission was 0.56 mm. RRF accepted the fitted
`M669`, returned the same coordinates on readback, and wrote the persistent
override with `M500`. The fitted extension scale was 0.980 and the readback
reported the configured `M666 S20000`.

| Anchor | Fixture XY (mm) | RRF readback XY (mm) | Signed XY error (mm) | Position error (mm) |
| --- | ---: | ---: | ---: | ---: |
| A | (0, −2037) | (0, −2036.83) | (0.00, +0.17) | 0.17 |
| B | (1719, 982) | (1719.00, 982.16) | (0.00, +0.16) | 0.16 |
| C | (−1588, 1073) | (−1588.13, 1073.09) | (−0.13, +0.09) | 0.16 |

The calibration took 979.34 s on the simulated clock, from acquisition through
parameter application. The Colab run spent 34.35 s in the automatic calibration
loop and 127.89 s including the firmware build and simulator startup. An earlier
run selecting the same fixture explicitly produced identical readback coordinates
and simulated time.

The `Autocal Slideprinter` CI lane runs the same shared benchmark harness as
the other machines.

For continuing headless RRF research, use
[`hp-sim5-research-agent`](../research/README.md) and its `start_collection` MCP
operation. Poll the returned job with `collection_status`.
The launcher supervises firmware and a continuing physics world.
Collection defaults to the production native Rust engine in headless Node.
Collector waits advance simulation time. `--doctor` checks collection and
autocal measurement ingestion. See the [native collection guide](../research/native-collection.md)
for encoder references, force settings and calibration limits.

Follow the root README to start Vite, then open
<http://localhost:5173/hp-sim5/hp-sim-3d/>.

Browser simulation requires a WebSocket connection to the open simulator. Add
`?gcode_ws=ws://localhost:8790` to the simulator URL; for example:
<http://localhost:5173/hp-sim5/hp-sim-3d/?gcode_ws=ws://localhost:8790>.
If the page is missing that parameter, collection waits for the connection and
prints the URL to open.

If you see this, you're good to go:
![Image of hp-sim app](doc/hp-sim-startscreen.png)

Initiate simulated full-auto calibration with:

```bash
.venv/bin/python autocal/autocal.py \
  --sim \
  --machine-type slideprinter \
  --speedup 25
```

For a complete recorded browser or headless collection, follow
[extended autocal reference data](data/references/extended-reference.md).
`--extended-reference-ws ws://127.0.0.1:9877` sends timestamped Python and collector
events to the extended flight recorder, alongside physics in one `.rrd`.

`--speedup` is forwarded to the collector.
Use `--collector-args` for other raw collector flags.

Replace `slideprinter` with your machine type: `slideprinter`, `hangprinter_4`,
`hangprinter_5`, `cubecorners`, or `skycam`. The aliases `hp3`, `hp4`, and
`hangprinter_3` currently normalize to `hangprinter_4`.
Keep the hp-sim page visible during calibration.
The browser may pause the simulation when the page is hidden.

If everything went well you should see something like this:
![Image of autocal step1 finished](doc/hp-sim-after-autocal.png)

The default working dataset is `autocal/data/default_dataset.json`.
Missing datasets are bootstrapped. Joint recordings replay both files in full.
Older equal-strain Hangprinter recordings with zero buildup, positive
configured stiffness, encoder readings and sensor commands also use the
joint estimator during offline replay. It includes the checked rough paths
only when the completion marker binds them. A standalone file supplies its
own geometry seed and each point enters the fit once. A nearby rough file
alone is insufficient. Use `--research-replay` to prevent firmware writes.

Resuming collection on an earlier remeasurement session preserves its
original acquisition sequence and prefix checks. Specialized fits can
still stop at a selected prefix.

To fit stored data without starting firmware or collecting new sweeps, use an
existing dataset:

```bash
.venv/bin/python autocal/autocal.py \
  --sim --no-collect \
  --machine-type slideprinter \
  --dataset autocal/data/default_dataset.json
```

`--no-collect` requires an existing dataset.

To inspect residuals from the default anchor-only fit, add:

```bash
--residuals-csv autocal/data/default_dataset.residuals.csv
```

For a joint fit the CSV gives the range residual norm in mm and the normalized
error for each position in collection order. `--report` writes
`<dataset>_report.png` showing the shift and prediction error for each omitted path.

Render a histogram with

```bash
.venv/bin/python autocal/plot_residual_hist.py \
  autocal/data/default_dataset.residuals.csv \
  --output autocal/data/default_dataset.residuals.png
```

The default spool-fit schedule currently skips residual CSV and report output.
See [the detailed guide](README_elliptical_feature_calibration.md#residuals-and-logs)
for this limitation.

Here's a demo of the autocal loop on a simulated Slideprinter: https://youtu.be/XLmpuAQYbG4


## Independent stage experiments

Use `--stage-artifacts output/stages` to save versioned JSON snapshots of
the measurements, settings and source hashes. Existing directories get a
numbered sibling. Joint runs save a plan before each attempt and a fit when
there are at least three measured profiles. Plan numbers count attempts, while
fit numbers count retained profiles. Replay uses the embedded observations
and never starts firmware or applies a calibration.

```bash
.venv/bin/python -m autocal.tools.replay_stage plan \
  output/stages/joint_001.plan.json --output output/trial-plan.json
.venv/bin/python -m autocal.tools.replay_stage fit \
  output/stages/joint_003.fit.json --output output/trial-fit.json
```

For joint runs the entry points are `design.design_profile` and
`design.joint_fit`. The plan output includes the force profile and writes a
`.force.json` table beside the result. Fit output includes home offsets,
material evidence and all validation checks. Use `--options options.json`
to override saved settings, for example `{"candidate_count": 21}` when planning.

Dense runs use `fit_stage.fit_ellipse_dataset` and
`planning_pass.plan_ellipse_sweep`. Both replay operations take a fit
snapshot such as `fit-001-default.json`. The remeasurement planner writes a suggested
configuration beside the result. Stage timings exclude interpreter startup
and artifact I/O.

For an inexpensive fixture check, use:

```bash
.venv/bin/python autocal/tools/regress_calibration_logs.py \
  --jobs 2 --dataset-name ten_points_bigger_deltas
```

Then run the full matrix with `--jobs 2`. This bounds concurrency for reproducible
research; the default concurrency and regression acceptance rules are unchanged.
Compare returned parameters and each intermediate fit, not only the aggregate
score. Lower prediction or history scores can still choose worse physical
parameters. These stage boundaries preserve the existing selection policy.

## Typical workflow (real machine)

Remove `--sim` and `--speedup` to use a real machine:

```bash
.venv/bin/python autocal/autocal.py \
  --machine-type slideprinter
```

The remeasurement loop checks whether the estimate has stopped moving. For this stop, two consecutive sweeps, each the
planner's most informative candidate, must each move every anchor coordinate by
at most `--precision` (`low` = 5 mm, `medium` = 1 mm default, `high` = 0.5 mm,
or a numeric distance in mm; `0` disables). Fit cost is not a progress
measure here, because it rises as sweeps reach harder poses, and expected
information gain shrinks like 1/n without ever reaching a plateau. Stability is
not accuracy: a systematic bias moves no estimate. Three iterations
(`--patience`) without a new lowest anchor uncertainty remain a fallback.
Ctrl-C during the loop accepts the newest fit.

The loop applies the newest admissible fit, which uses all the data. Variants of
one iteration fit the same data, so the lowest cost picks among them (`--shotgun`
specs with different sigma sources do not share an objective); costs of
fits to different data are not compared. The reported quality is the anchor
uncertainty in mm: the largest coordinate standard deviation of point fits that
each leave out one sweep. Up to 1 mm is good, up to 3 mm usable, above that poor.
It misses bias that every sweep shares, such as unmodelled line stretch or wrong
reeving geometry; on HP4 the true error is about 2.7 times the reported value.
For spool fits it also holds the fitted radii fixed, so it misses radius uncertainty.
See `anchor_uncertainty.py` for the evidence.
With `--find-radii` or `--find-buildup-factor`, adding sweeps does not reliably improve the fit, so those runs instead score every saved fit, frozen, on the sweeps that arrived after it, and apply the consensus of the best-predicting fits (`history_selection.py`). A failed or diverged jackknife (above 3 mm and 10 times the lowest so far) is never applied.

Collection checks the latest second of encoder readings for quiet settling,
with a range limit scaled to the longer 5-second vibration window's drift allowance.
It retains that longer history for the existing vibration check. This reduces
waiting after transients while keeping point counts and automatic stopping.
Sweep pullout searches for an endpoint for up to 600 seconds. Joint collection
can end the search early after more than 60 mm of travel if drive speed stays
below 16% of its sustained peak for three polls. The collector then holds the
drive and applies sensor preload. The endpoint and every measurement still
require ordinary settling. Fixed-anchor slip, stalled clocks and transport
errors remain failures.

On acceptance, RRF receives M669 for the selected anchors.
Fitted M666 spool settings are printed but are not sent automatically.
Klipper skips the M669 send.
In the remeasurement loop, reaching `--max-steps` can apply the best available calibration.
The headless manifest records a budget stop. Joint runs require validation
before any write, even on the last attempt.

Useful options:

- `--dataset` chooses the working dataset.
- RRF is the supported live calibration backend. The checked-in Klipper shim needs firmware encoder and scale readback for live calibration. Existing Klipper recordings can be replayed.
- `--solve-optimizer` accepts `lbfgsb` (default), `lm`, or `trf`.
- `--trf-solver-fallback` optionally retries an unsuccessful or invalid `lbfgsb`
  restart with bounded `trf`. It is off by default: changing the candidate fits
  can worsen the final consensus. `--no-trf-solver-fallback` explicitly disables it.
- `--find-radii` and `--find-buildup-factor` enable spool fitting.
  Each accepts `global` or `per-anchor`. Both default to `off`, turn off home-offset
  fitting and need a constant-force dataset.
- `--sparse-recovery` adds a sparse seed fit during underconstrained recovery.
- `--shotgun` adds solver variants from `shotgun.conf`.


For full details and log interpretation, see
[`README_elliptical_feature_calibration.md`](README_elliptical_feature_calibration.md).
The [algorithm overview](optimization_algorithm_overview) describes the loops.
The [objective overview](objective_functions_overview) explains optimization,
patience, prediction ranking, and displayed quality.

### Anchor solver budgets and diagnostics

`--solve-restarts` sets the multistart budget (default 4). With pointwise filtering,
only the first GNC stage uses that many starts; subsequent stages use one warm
start. `--solve-iterations` defaults to 400, with GNC iteration factors 1, 0.6
and 0.4. Seed and spool-refinement solves apply their own smaller caps. Reducing
these budgets can change the fitted basin; a lower objective does not guarantee
more accurate physical anchors.

Calibration results and frozen fit artifacts retain `solver` and `optimizer_runs`.
L-BFGS-B skips compilation and optimization when the retained point counts make
the minimum sweep count impossible for every anchor geometry. It returns the
same initial anchors and underconstrained sentinel, so recovery and collection
continue through the normal automatic loop.
Full-auto JSONL run entries retain `optimizer_runs` too. Each entry identifies its
GNC stage and zero-based restart, selected restart, resolved method, actual budget, cost, success,
iterations/evaluations, termination message and TRF fallback attempt/use. Costs
across filtering stages or restart-specific masks need not be comparable. The
trace describes the reported anchor calibration, not every nested spool objective
evaluation. Least-squares `nit` uses the backend's Jacobian-evaluation count.

TRF fallback remains disabled by default. When enabled, it retries unsuccessful,
non-finite or geometrically invalid primary results, including a reported
convergence with no valid sweeps. An attempted retry is recorded even if its
result is not chosen. A disabled fallback having zero triggers is not evidence
that the retry capability is unnecessary.

### Noise and filtering controls

`--pointwise-filtering` (enabled by default) uses staged pseudo-Huber loss and a
final 3-MAD hard trim. `--no-pointwise-filtering` uses squared residuals. This
changes both loss shape and trimming; it is not a switch that simply deletes bad
points. The default sweep rejection metric, `outlier_ratio`, needs the pointwise
inlier mask and cannot reject sweeps when pointwise filtering is disabled.

`--sigma-floor-mm` sets a minimum noise-model sigma. Changing it rescales
normalized costs, so compare physical errors and predictions rather than costs
across different floors. Filtering defaults remain unchanged pending validation.

The unused anchor-fit `--threshold` and misleading `--sigma-used-mm` override
have been removed from autocal (including full-auto variants). The unused
threshold in `calibrate.py ellipse` is removed too. Remove these options from
commands and Python fit calls. Old fit-stage artifacts remain replayable: their
saved obsolete options and sigma override metadata are ignored, while explicitly
requesting a removed replay override is rejected. Computed `sigma_used_mm`
diagnostics remain available. The standalone ellipse-fitting API still accepts
a validity threshold.

See [Lane 02 integration evidence](../research/archive/autocal-filtering-lane02-integration.md)
for the bounded checks and remaining model/normalization questions.

### Spool refinement policy

Uniform anchor/radius scale polish runs after every spool filter pass when radii
are fitted, within the configured radius bounds and rank acceptance checks.
The former `--scale-fix` choices have been removed; this is the former default
level 3. The inner spool solve retains its cap of 30 and its tolerance/stall
stopping, so `--spool-inner-iters` has also been removed from the CLI, full-auto
variants and supervisor settings. Remove both flags from existing commands.

Default-valued old stage snapshots (`scale_fix=[3]`, `spool_inner_iters=30`) remain
replayable. Snapshots requesting removed nondefault policies are rejected rather
than replayed with changed semantics. Outer budgets and priors remain available. Spool refinement uses the pointwise
objective throughout. Remove `--objective-schedule` from old commands.
See [validation and integration evidence](../research/archive/autocal-spool-lane03-integration.md).

### Planning controls

Use `--candidate-count` (default 41) and `--delta-min`/`--delta-max` for the
candidate grid. A single bound replaces only that side of the machine's default
range. Invalid ranges fail rather than silently changing the requested bounds.
Duplicate exclusion stays enabled, including after the spacing fallback.
`--min-fixed-delta-spacing-mm` still controls novelty spacing.

The information finite-difference step is fixed at 1 mm in the CLI workflow;
the duplicate-key tolerance is 10 mm and the diagnostic shortlist is ten entries.
`--candidate-deltas`, `--fd-eps-mm`, `--no-exclude-existing`, `--existing-tol-mm`
and `--top-k` are removed from the CLI. Independent fit/plan stage APIs retain
research overrides. `--regularization` keeps its 1e-6 default and requires a
finite positive value; the resulting covariance is not calibrated uncertainty.

`--stop-cost` and `--stop-std-mm` are removed. Patience stays at 3 as a fallback
to the `--precision` stop.

### Ellipsoid autocal (sphere meshes)

`--ellipsoid-shape` runs a separate Hangprinter autocal, `ellipsoid_autocal.py`.
It fits with `--ellipsoid-fit` by default; `--point-fit` (or `--no-ellipsoid-fit`)
fits the same data with the point fit. The default `--ellipse-shape` collects
planned flat sweeps and fits them with `--point-fit` or `--ellipse-fit`. An
ellipsoid fit needs ellipsoid data; the ellipse fit of ellipsoid data is not
implemented.

An ellipsoid sweep holds one line (D, or the top line on HP5) at one length, so
the effector stays on a sphere around that anchor. It has one row per free line;
a row also holds that free line, the level line, and is an ordinary force sweep
with five points per direction. The heights:

1. the bootstrap rows, with the held line at home (the lowest sphere);
2. half way up to the highest feasible sphere whose rows all keep a usable
   coupled arc (bisected with `predict_sweep_positions` and backed off by 10%
   for anchor-estimate margin), by the fit of the first;
3. that highest feasible sphere, by the fit of the first two;
4. further ellipsoids split the largest gap between the held lengths so far,
   tried ones included, up to six.

From the second on, each level line first settles with every free line idling
(the effector hangs below the held anchor), then shortens half way to the
shortest it can be on that sphere (`fixed=n-184,-850` in the sweep config). Left
at its idle length a level line is nearly slack, which biased HP5 by 3 mm;
shortened all the way, a row's circle shrinks to a point and the row is
unmeasurable.

The collector checks every positioning move against the encoders. A relative
move lands on the firmware's command, and a saturated motor leaves its command
ahead of its encoder, so one correction from the encoders follows each move and
each return to origin. A held motor still short after it is saturated: its
command is backed off past the reached length (three times the miss, at most a
quarter of the move) and the length it holds is recorded. A row whose drive then
finds no measurable interval is rejected and the run goes on.

The fit estimates home offsets, corrects line stretch at the recorded constant
forces (also on HP3/HP4) and starts from the blind seed at 1x, 2x and 4x scale.
From the third ellipsoid on, the run stops when the last ellipsoid moved no
anchor coordinate by more than `--precision` (default 1 mm) and leaving out any one row
moves none by more than twice that. The reported uncertainty is that row
jackknife. `--no-collect` replays a dataset ellipsoid by ellipsoid.

Live headless runs, 2026-11-20, one per machine. Each machine scores max anchor
coordinate error x simulated time: twice the time costs as much as twice the
accuracy gains. The disturbed score uses the geometric mean of the clean error
and the mean error under pulls with outliers, 0.05 mm and 0.2 mm encoder noise, and
both together (offline refits, `autocal/tools/disturb_dataset.py`). The last row is
the geometric mean over the machines.

| Machine | Sweeps, point fit (default) | Earlier fixed schedule | Planned heights |
| --- | --- | --- | --- |
| HP3 | 0.97 mm, 4587 s | 0.29 mm, 5177 s | 2.60 mm, 6068 s |
| HP4 | 0.74 mm, 4924 s | 0.31 mm, 6491 s | 0.46 mm, 4622 s |
| HP5 | 1.04 mm, 3778 s | 0.56 mm, 8326 s | 1.27 mm, 6094 s |
| HP5 pulley-reduced | 0.93 mm, 4686 s | 1.16 mm, 8347 s | 2.90 mm, 6495 s |
| Clean / disturbed score | 4077 / 7623 | 3421 / 8910 | 8350 / 12105 |

Sweeps with the point fit win once disturbances count, and stay the default.
The earlier fixed schedule wins on clean data only, with the old open-loop
collector. On the closed-loop collector the same schedule scores 7447 / 12892:
data that differs by at most 0.12 mm in three held lengths moves HP3 from 0.29
to 1.11 mm.

That sensitivity has one cause. The held anchor's height trades exactly against
the scale of the free lines' stretch correction. Scaling it by 10% moves that
height about 0.85 mm, and the fit rms does not change. The errors above vanish
at about 0.9x on HP4 and 1.2x on HP5, so the stretch correction's tensions or
compliance are off, not the plan. See
`research/output/session-2026-11-20-ellipsoid-autocal/report.md`.

Until 2026-11-20 a sweep recorded each held line's length from an encoder read
after the sweep, while each point's fixed error angle refers to the positioning
target. The fit adds the two, which counted the line's drift twice (up to 0.05 mm
in the sweep benchmark, 0.35 mm in some ellipsoid runs). Datasets now record the
target. The sweep and planned-height columns are live runs of this code; the
fixed schedule column is its own commit, `140dcbf4`.

## Headless benchmark history

CI runs fast tests, slow integration tests, and the autocal benchmarks in
parallel. A benchmark job skips simulator setup when its inputs match its
parent and CI already has a successful run under the same settings, scorer,
and benchmark harness. Changes to the benchmark test, package scripts, or CI
workflow also trigger a fresh run.
Local backfills and CI use a 4.5 million physics step cap by default.

Default-branch CI publishes `results.jsonl`, `summary.md`, and `by-fingerprint.md`
at the root of the `benchmark-history` branch. The JSONL file retains individual measurements,
wall times where available, run IDs, and failures. Wall time depends on runner
load and hardware. `summary.md` groups repeats by tested commit
so it shows reversions. `by-fingerprint.md` groups runs on identical inputs across
commits. Both show medians and counts. CI flags a simulated-time increase above
5%, loss of convergence, an anchor coordinate error increase above the greater
of 0.2 mm and 10%, or a maximum error crossing above 1 mm. CI compares with the
nearest comparable measured first-parent revision. Each branch gets a job
summary. When the only available baseline used a different or unknown benchmark
protocol, the summary labels the comparison exploratory. The artifact retains
the simulator and calibration logs and the headless manifest, including for failed
runs that reached the simulator. A calibration crash, timeout,
or failure to apply parameters still fails the benchmark job.

Use matched repeats to investigate a flag. Run the same machine three times
on each revision under the same local environment and scorer, then compare
their medians. Increase the sample count if the result is still ambiguous.

```bash
.venv/bin/python scripts/autocal_benchmark_backfill.py \
  --revs OLD_SHA NEW_SHA --machines hangprinter_4 --repeat 3
git add output/autocal-benchmark-backfill/results.jsonl
```

The backfill runs one simulation per four CPU cores by default: the RRF host,
headless physics and Python fit together use about four. More at once can fail
on wall-clock G-code timeouts that are not code regressions. `--threads` and
`--threads-per-run` override this.

Commit the results file directly. CI reads it when the commit reaches the
default branch, verifies the recorded fingerprints, and adds the observations
to the history branch. The default output directory also allows committing
`retry.jsonl` if a legacy backfill produced it. Logs, caches, and generated
summaries stay ignored. Reprocessing the same data keeps each observation once.

Each result also scores every parameter autocal applies. `anchor_errors_mm` holds each
anchor's signed fitted-minus-true coordinates in the frame of `accuracy_mm`.
`line_stiffness` holds the applied `M666 S` against the scene's elastic EA when autocal
changed it. `scripts/backfill_autocal_parameters.py` adds both to earlier CI rows from
their artifacts. The [Physics Completion dashboard](https://tobbelobb.github.io/hp-sim5/physics/)
plots this history under Autocal accuracy, robustness and speed.

Version 1 fingerprints from existing backfills remain valid for import. New runs
use version 2, which includes the machine catalog, referenced scenes and
firmware configs, the legacy transform, and dependency declarations. The
runner selects new work using version 2, so a historical scan can remeasure
inputs covered only by version 1. Each new measurement records the installed
Python and Node environments and hashes the scorer with its local Python
dependencies.
