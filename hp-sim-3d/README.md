# 3D Hangprinter simulator

hp-sim-3d is the 3D Hangprinter application built on the shared Rust physics
engine in `src/wasm/cable_solver/`. The browser loads its WebAssembly build;
headless tools load the native Node addon. Machine geometry and physics
properties come from USDA scenes; JavaScript controllers turn print commands
into motor input and render the resulting ECS world with Three.js.

The simulation is intentionally specialized for Hangprinter cable paths,
rigid assemblies, and driven spools. It is not a general-purpose rigid-body
joint engine.

The [Rerun flight recorder](FLIGHT_RECORDER.md) records geometry, line lengths,
and cable forces at every physics timestep, with live viewing and saved `.rrd`
files for replay.

## Start here

Follow the [quick start](../README.md#running-demos-locally) to install dependencies
and restore print presets. From the repository root, run `npx vite` and open
<http://localhost:5173/hp-sim5/hp-sim-3d/>. The default is Hangprinter v4.
**Print** starts Squares. Its arrow opens **Squares**, **Logo** and **Benchy**.
Choosing a print starts it immediately. Use **Upload File** for
firmware output (`.can`, `.serial`, `.csv`, `.txt`) or an authored USDA, and
**Machines** to add/remove presets. The app does not plan G-code itself: uploading
`.gcode` or `.stl` opens a guide to compiling it with
`scripts/compile_gcode.py`, which runs ReprapFirmware (`.can`) or Klipper
(`.serial`) on your computer. The uploaded G-code stays loaded as a reference
path until the page reloads: a later `.can` or `.serial` whose name contains the
G-code's name (`benchy.can`, `benchy_klipper.serial` for `benchy.gcode`) uses it,
so **Show Reference Path** in Settings compares the print with the original
G-code. The guide's **Draw it now** button draws the G-code path right away.

If an older Klipper print skips a wait or extrudes during travel, recompile the
original G-code. A motor idle for 85.899 seconds or more at 50 MHz can lose
whole clock wraps. Older raw `.serial` files play as before. Their intervals
cannot distinguish a short wait from one with extra wraps, so playback cannot
reliably detect or repair the loss.

For affected jobs the compiler prefixes the unchanged Klipper packets with
one ASCII line per wrapped gap, `HPWRAP <oid> <command> <ticks>`, ending in
a newline. The command number counts `queue_step` messages for that motor
starting at 1. Ticks is the full interval. This header is for simulator files
only. Jobs without wraps still contain just the raw packets.

**Controls** holds **Pause**, **Reset**, **Finish ASAP**, speed and view tools.
**Finish ASAP** draws up to ten pictures a second, so you can watch the print
grow, and gives nearly all other time to the solver. When the print has
a reference path, the progress bar estimates completion from the least advanced
machine's extrusion. **Cancel ASAP** keeps the print and restores its previous
speed and pause state. **Reset** stops the print on all machines and clears it.
It leaves the camera alone.
**0.5x**/**2x** halve or double the target speed. When the machine cannot reach
the target, the readout shows **Max** and the simulator runs as fast as it can.
**Show Forces** is a rendering overlay; the recorder logs forces independently.
**Line Layering** changes the winding model and rebuilds cable initialization.
**Closed Loop Motors** changes position-drive behavior. Keep these settings the
same when comparing runs; quality checks and reference paths aid inspection.

## Inspect a print

**Settings → Visual Style** switches between **Simple** (default) and
**Realistic** during a print, while paused, or during replay. The simulator
embedded on hangprinter.org starts in Realistic. A style you choose is kept
in this browser and overrides either default. The workshop loads on demand.
In Realistic, lines go over and round what is printed, and slack ones rest on the print, the bed and
the floor. A
[loose line](../src/js/cable_joints_3d/loose_line.js) has weight, stiffness and friction, so it stays
where it lies until it is lifted, dragged or wound in. Its shape depends on what happened before: a
replay or a seek can lay it differently from the live run. A [tight or nearly tight line](../src/js/cable_joints_3d/line_sway.js)
sags softly and swings a few millimetres when its ends jerk, at the pitch given by its length, its tension
and an estimated 0.62 g/m: about 10 Hz for 2 m at 1 N.
That is drawing, whatever the settings are. The print counts as solid from its top down to the bed, on
[a grid of 1 mm](../src/js/cable_joints_3d/print_relief.js), so a line never passes below a bridge. A replay shows
each moment with the print of that moment. Whether the bed and the print also pull on the machine is up to
[Collisions](#bed-and-material-contact). With Collisions on, Simple too shows lines resting on the print, the bed
and the floor, with a thin outline of the bed. With it off, Simple draws each span where the solver has it,
and a [taut line](../src/js/cable_joints_3d/cable_drape.js) that Realistic draws bent still pulls straight.
If motion is uneven on a display with a high pixel density, the simulator lowers
the resolution while things move, and restores it for still pictures.

The camera starts on the whole machine. Printing, resetting and finishing never
move it. It frames the machine again when you choose **Installation** or change
machines, and when the window changes shape before you have moved it. Double-click a part to centre it.
Camera moves become cuts if your system asks for reduced motion.
Use **View** at the bottom left to frame the installation, carriage, print,
nozzle, pulley or winch. The carriage, nozzle and pulley views follow their
subject. Selecting **Follow nozzle** before starting a job keeps the camera
on the nozzle as the machine resets for printing. Reset clears the selection.
Choose Print or Installation to return to a fixed target. The presets
use the first matching part in a multi-machine scene. Drag to orbit and scroll
to zoom.

Point at a line to see which axis it belongs to and its tension. The number is
smoothed over about ten frames. Dragging a part of the tool frame pulls it, and
the label shows the force. If a motor skips, a label at its winch counts the
steps. Point at the winch to see the total. Settings still controls the reference path, force labels and slack
highlighting.

### Hear the motors

Turn up **Settings → Motor Volume** to hear every winch motor. It starts at Off,
and the browser remembers your choice.

- Pitch follows the speed the motor is commanded to run at. A rising pitch is a
  motor speeding up. Pitch stays true at any playback speed, also in replay.
- Direction and loudness come from the camera. A motor at the left edge of the
  picture is mostly in the left ear, and moving closer brings it forward.
- Load makes the tone brighter.
- A voice says "skipped step" when a motor misses steps, from the direction of
  that motor. It speaks at normal pace at any playback speed, also during Finish
  ASAP, and the motors step back while it does. Further slips stay unannounced
  until 2 seconds after it finishes. The coils of a stalled motor keep whining at
  the commanded speed.

The sound is synthesized from the simulated motors, as a softer version of the
one in the [films](../scripts/video/hp5r/drives.py), without its bearing noise.
Mount resonances are illustrative. The voice is [synthetic](../scripts/make_skipped_step_voice.py). A flutter along a curve is real:
the firmware changes speed at each short segment. It trails the picture by about 40 ms plus the delay of your
audio device. Motors are silent during Finish ASAP. Sound
continues while the tab is hidden. Browsers only allow it on
https pages and localhost.

**Settings → Keep Print Replay** captures a preset or uploaded command job
in this tab. Enable it before starting the job. A connected **Rerun Recorder**
also enables the local capture when the job starts. The local option on its
own requires no receiver. On completion, press **Replay**, drag the timeline
or focus it and use the arrow keys to step through samples. Choose a speed
from ¼× to 24×. During replay, dragging over the machine controls the
camera. Live pause, reset, speed and physics controls are disabled.
**Exit replay** restores the live view and prior pause state.
Quality and missed-step summaries represent the finished job. Reset, a new
job, changing machines or reloading the page discards the replay.

The replay samples simulated time at up to 25 Hz, including during Finish
ASAP. Dragging a machine part during printing records the resulting motion,
including its return after release. Replay uses a separate display copy of poses, tool locations, cable contacts,
forces and stored lengths. A count selects the visible prefix of the original
extrusion events. To keep the whole duration, sample density halves when the
pose buffer reaches its approximate budget (112 MiB, 32 MiB for coarse
pointers). The extrusion log and rendering buffers are separate. For saved flights, see
[Open a recorded print](FLIGHT_RECORDER.md#open-a-recorded-print).

### What the picture represents

The mounts, workshop, finishes and bead cross sections are illustrative.
Line endpoints, wraps, slack and tool motion use the simulator's display
data. Ink marks advance with material along free spans and intermediate
wraps. Wound turns show occupancy without tracking individual ink marks.
At a distance, lines have a minimum screen width and strands are drawn flat.
Consecutive samples share one straight strand while they stay within 3% of its
width from it. Replay cuts the last strand to length, so the tip can be off by
a sample's spacing along the strand. Explicit millimetre widths and heights
in a matching PrusaSlicer reference set the nominal strand dimensions.
When a standalone CAN file lacks these dimensions, the contact model estimates
the height from the first positive feed at 0.1–1.5 mm above the bed, rounded
to 0.05 mm, and assumes a width of 3.5 times that height. Tool deflection can
bias this estimate. Otherwise it uses 0.8 mm wide by 0.4 mm high. Software
rasterizers skip the dynamic shadow map.

### Bed and material contact

**Settings → Simulation → Collisions** is on by default for interactive
rigid effectors, including manual grabs before printing. Switch it off in
either visual style to disable bed contact, material pushback and sliding
friction. New strands then follow the unconstrained tool path. Switching
back on preserves the deposition history.

The bed is a horizontal plane at Z = 0. Each machine has its own print surface.
The solver handles contact at the rigid tool tip alongside the cable constraints.
Small spheres at wheels, guides and attachments also support a tilted frame
against the bed. A Slideprinter carriage rests on such spheres at the spools
of its motors (half a spool radius, the lower face of the drawn spool) or at
its attachments, with the nozzle 0.05 mm above the bed. Only the tip probes
printed material. Contact loads affect
both translation and rotation. The normal force is the position multiplier
magnitude divided by the squared substep duration. After velocity reconstruction,
each loaded contact receives a Coulomb friction impulse (coefficient 0.2)
limited to the impulse needed to arrest slip. Its change in velocity also
corrects the position and orientation reached during the substep. This lets
a loaded tip hold still below the friction limit. See
[Müller et al. on rigid body XPBD](https://matthias-research.github.io/pages/publications/PBDBodies.pdf).

A line that meets the edge of the bed or a printed part [bends round it](../src/wasm/cable_solver/README.md#lines-that-touch-things):
it gets longer, pulls on the carriage from there, and grips it with friction (coefficient 0.45, an
estimate). The bed is as wide as it is drawn: the loaded part plus 75 mm on each side, or 1 m without a
part, which the lines of every machine in the menu clear at home. The print is the same grid of 1 mm that
Realistic draws lines on, solid from its top down to the bed. It does not give way, and new material reaches the lines
within 128 steps. Slack lines have no weight in the solver, so one that only rests on something is drawn there and
pulls on nothing. The floor lies below everything that lines run over, so tight lines clear it as long as the bed
holds up the carriage.

Positive extrusion deposits a circular footprint on a sparse grid. Each
cell stores solid vertical intervals, leaving air gaps below bridges.
An overhanging wall can rest on the edge of the previous course. A continuous
strand can carry that support across gaps. After a travel move, an unsupported
strand drops onto the surface below. The nozzle gap limits the retained
thickness. Repeated samples on the same pass and crossings at the same height
share a layer. A rise of at least half a nominal layer from deposition height
ends the same-pass check even where two courses meet. The rendered centre
is stored as `landedPos`. The original tool observation stays in `pos`.

Fresh material compresses against the tip. Effective stiffness increases from
1,000 to 50,000 N/m over three simulated seconds, following a smooth cubic.
A second contact adds the older layer's extra stiffness below the new course.
The values are illustrative. Time-dependent stiffness is a simplification
inspired by [early-age extrusion experiments](https://link.springer.com/article/10.1617/s11527-021-01800-z).
There is no calibrated thermal or rheological model.

The point tip sweeps a straight segment each substep using its linear and
angular velocity. It checks the exposed tops, sides and undersides of the
cells it crosses. A wall resists sideways penetration at the entry face.
The bed can support the tip at the same time. Each surface applies friction
in its own tangent plane. Within half a cell of a lip, the smaller indentation
selects the face. Only the exposed step above a compressed course counts
toward the lip height. Sliding along a wall preserves the load as it cures,
and the contact ends when the tip passes through to air.

If the tip is already inside material and changes faces without crossing
an exposed boundary, the new normal starts unloaded. Further compression
then meets the usual stiffness. This prevents a sideways slide between
cells from storing the full wall height as spring compression.

One material face is active at a time. The grid approximates curved walls
with aligned faces. A cable impulse can change the predicted path. The next
substep checks actual entry if the tip ends inside material, but a deflection
through an entire feature can still escape detection. Landing is immediate
and vertical. The model omits nozzle body geometry, sag, volume conservation
and lateral flow.

Headless JS callers opt in with `createHeadlessWorld(scene, { printContact: true })`
or supply `printContact: { bead: { width, height, firstWidth, firstHeight },
material: { hot, solid, setTime } }` in metres, N/m and seconds. Use a single
rigid body per tool with authored centre sources. Kinematic reference playback
and ordinary calibration runs omit this model.

To replay the complete HP3 Benchy with browser Wasm, run
`node tests/benchmark/hp3_benchy_contact.mjs` from the repository root.
Add `--drop-d` to interrupt D holding torque for 70 ms as the tip travels
across the hull. The check requires missed D steps and loaded side
contact at the original wall strike. Both runs monitor mover rise on
every tick. The 1 mm per tick limit is a regression bound for
this recording and installation. The normal run also checks that no motor
misses steps and that the final tip height is within one layer of 291.6 mm.

## Simulation settings

Physics defaults come from each scene in `machines/catalog.json`. Catalogued
machines run one substep per 2 ms firmware tick. Authored roots
identify their catalogue entry with `machine:catalog`.

The cable solver has no tuning setting. Each physics step keeps correcting the
cables until they balance and then stops, so ordinary steps finish early. An
internal limit stops a step that cannot balance; the step is then rejected
rather than accepted half-solved.

**Physics Substeps** selects 1, 2, 4, 8 or 16 integrations per tick. Smaller
time steps change the physics, so they can change accuracy; they also cost more
CPU. Command and recorder cadence stay unchanged. Autocal accepts
`--physics-substeps 4`, for both browser `--sim` and `--headless-sim`
collection. Without it, collection preserves the simulator's setting. Rope
stiffness comes from the scene material.

Remote `simulation_settings` messages accept `physicsSubsteps` (1–16), and
encoder replies acknowledge the effective count. Programmatic world creation
accepts `createHeadlessWorld(source, { physicsSubsteps: 1 })`.

**Servo Tracking** sets how closely closed-loop motors follow their targets:
the scene's ODrive drives, an ODrive sped up 1.8× to 1800×, or **Perfect**, the
app's default. Collections use the ODrive instead. Autocal's headless
simulator, the native collector and browser collections all start on it
(`COLLECTION_SERVO_SPEEDUP` in [servo-tracking.js](app/servo-tracking.js)). Each
takes `odrive`, `perfect` or a speed-up s ≥ 1:

| Collection path | Option |
|---|---|
| `autocal.py --sim` or `--headless-sim` | `--servo-speedup S` |
| `collect_sweep_data.mjs --sim` | `--servo-speedup S` |
| Research runtime `start_autocal` | `collection: {"servo_speedup": S}` |
| Research runtime native world | `configure_session` `servo_speedup`; `open_loop_motors: true` selects open-loop steppers |

A browser collection sends its choice in `simulation_settings`
(`closedLoopServoSpeedup`, a number or `"perfect"`), and the encoder reply
acknowledges it. The page applies it without changing the slider setting that
is saved for the next visit.

To record a browser print, run
`.venv/bin/python scripts/hangprinter_flight_recorder.py`, open its printed viewer
URL, then switch on **Settings → Rerun Recorder** before starting the print. This records
the browser's WebAssembly physics. For headless native Rust physics, use the
research API below. Both read the same authored machine data, but the headless
worker consumes timestep-scheduled motor JSON rather than G-code and has no
browser print/upload UI.

The [recording guide](FLIGHT_RECORDER.md) has complete copy-and-run recipes for
browser logo recording, native settling, two-second motion/extrusion, torque
transitions, live connections and replay. It also explains the effector marker,
plot units, output-file naming and common connection problems. Opening an RRD
replays saved state; it does not run or record another simulation.

### Authored machine presets

[`machines/catalog.json`](../machines/catalog.json) lists the scenes and, for each
scene with and without line layering, the machine that pairs it with its RRF and
Klipper configs and the commands compiled for it. The browser lists the
catalogue's scenes by name. Each built-in print uses the active machine's
compiled commands and reads its motor map from the matching RRF config.
Scenes with identical firmware settings share a stream. COPacabana's PlaneA
drums have zero winding width in the scene and use flattening and strained
storage. Both toggle positions therefore use its single zero-buildup compilation.
Hangprinter version 4 (`public/usd_scenes/hp4.usda`) loads by default. The
scene's default root is used automatically; `--scene-prim` overrides it.

Benchy uses the [original slicer file](../RRF/run/vsd/gcodes/3DBenchy_364x188x291_mm.gcode)
for the reference overlay, bead dimensions, progress and quality scoring.
It spans 486 layers and takes about four hours of simulated time. Slideprinters
are planar, so expect vertical error against the 3D reference. The quality
score measures tool tracking. It cannot certify [cable clearance](CABLE_CLEARANCE.md).

To rebuild a machine's presets, run
`.venv/bin/python scripts/compile_machine_commands.py --machine hp4_w_line_layers`.
Like `scripts/compile_gcode.py`, it preheats the temporary RRF host's virtual
tool because the example jobs assume a hot nozzle. The hangprinter.org build compresses
CAN streams for hosting. Local development uses the original `.can` files.

Initial-construction differentials cover these catalog scenes. The complete
machine timestep suite specifically covers HP3, HP4, single-pinhole Slideprinter
and a minimal fixture; do not infer equal trajectory coverage for every preset.

### Manual acceptance checklist

Work through these checks one run at a time. Keep the machine, settings,
command source and RRD path with any result you report.

- [ ] **Browser baseline:** print the HP4 logo; pause/resume and reset. Confirm
  the effector/toolpath behaves as expected, and note any quality/missed-step report.
- [ ] **Browser recording:** start the receiver, connect Rerun, print again,
  disconnect, then open the printed RRD path. Check consecutive simulation steps,
  cable forces and length traces. Repeat with **Finish ASAP**; recording can slow
  execution, but it retains every physics step.
- [ ] **Native construction/settling:** record 200 steps of the same HP4. Find
  `world/machines/default/effector` (orange point/axes), body/member frames and
  nine cable paths. Select `sim_step` 0–200 / `sim_time` 0–0.4 seconds.
- [ ] **Native movement/extrusion:** run the guide's 1,000-command ramp. Compare
  first/last effector positions, zoom to see about 29 mm travel, and inspect ten
  deposition points totaling 0.01 m, encoder tracking and zero missed steps.
- [ ] **Torque/position:** run the guide's D-axis example. Check motor mode/torque
  traces, force response, loss of commanded-length/error traces in torque mode,
  and their return when position mode resumes.
- [ ] **Another machine and lifecycle:** record HP3 or single-pinhole Slideprinter
  into a separate file. In the browser, add/remove machines and reset while
  recording; check file boundaries and names.
- [ ] **Numerical confirmation:** run the focused differential commands below;
  shape/plot similarity alone cannot establish ordering/frame/constraint parity.

```bash
npm run test:physics
node --expose-gc --test tests/benchmark/native_physics_engine.test.mjs \
  tests/benchmark/physics_engine_ui.test.mjs tests/benchmark/profile_headless.test.mjs
```

These run the production browser and native pipelines without a browser. The
[harness README](../tests/parity3d/README.md) explains the Wasm/native
comparisons. The [main README](../README.md#tests) lists the full JS, Python and
autocal suites.

## Runtime and Scene Construction

For firmware-driven logo runs, repeatable performance measurements and CPU
profiles, see the [native HP4 logo benchmark](../tests/benchmark/README.md).

The headless entry point uses the same native Rust world as the browser:

```bash
PYTHONPATH=src/python .venv/bin/python - <<'PY'
from hp_sim5_research.experiments import read_run, run_experiment

manifest = run_experiment('.', steps=200, record=False)
print(manifest['physics_engine'], manifest['metrics'])
print(read_run('.', manifest['run_id'], 0, 1)['samples'][0]['effectors'])
PY
```

See the [recording guide](FLIGHT_RECORDER.md) for headless recordings and
[`README_adv.md`](../README_adv.md) for the advanced workflow. `app/hp-sim-3d.js` boots the application assembled by `app/appBootstrap.js`.
The bootstrap is a composition root for controllers that own machine loading,
print jobs, workers, feature flags, quality checks, inspection tools, and view
state.

`app/setupScene.js` is a small scene-loading coordinator. Scene construction is
split into these phases:

1. `app/scene/machineSceneSpec.js` reads the selected scene root from the
   supplied stage and validates the machine specification. A scene with any
   joint other than `CableJoint` under its root is rejected, because the
   simulator would otherwise ignore that joint without saying so.
2. `app/scene/machineScenePipeline.js` discovers scene prims and builds an
   entity plan using the feature-specific builders in `app/scene/`.
3. `app/scene/entityPlanApplier.js` applies resources, entities, and post-apply
   hooks to the ECS world.
4. `app/sceneSystems.js` registers the input and simulation systems once, in
   execution order.

`app/machineSceneController.js` owns catalog and uploaded machines, bakes cable
scene data before loading, and can append multiple namespaced machines to the
same world. The first machine supplies global physics resources such as gravity
and the fixed timestep derived from USDA `timeCodesPerSecond`.

Machine USDA scenes can author `metersPerUnit` in the stage metadata. The
simulator converts scene distances, linear velocity and gravity to metre-based
units and scales inertia by the square of the length factor. Scenes without
this metadata use metres. Bakes write converted scenes with `metersPerUnit = 1`.
Mass is in kilograms, and cable axial stiffness, cable axial damping, and
stepper and bearing parameters use their usual SI units at every scene scale.

The renderer is stored as the `renderSystem` world resource rather than as a
simulation system. In a visible tab, normal playback steps physics inside each
animation frame, so every drawn frame shows an even amount of motion. Hidden
tabs get no animation frames, so a dedicated worker clock steps physics there
instead; ASAP playback uses time-budgeted message batches in both cases.
Switching tabs or covering/minimizing the window stops drawing without stopping
physics, command playback, recording or the position trace, and returning to the
tab shows the current state.
On cross-origin-isolated hosts, the worker sleeps with `Atomics.wait` to avoid
timer throttling; other hosts fall back to browser-dependent worker timers.

Browser execution is still subject to browser freezing, memory-saving tab
discarding, tab closure and computer sleep; a worker cannot guarantee continuous
execution through those events. The app remains a static browser application
that can be hosted on GitHub Pages, with no persistent server or native process
required.

## Simulation Step Order

`World.update(dt)` runs systems in the order registered by
`app/sceneSystems.js`. For an active local simulation step, the order is:

1. Process pointer/input state.
2. Consume queued spool commands and update motor targets.
3. Run the Rust physics system: position motors, integration, rigid-body
   member poses, attachment geometry and topology, friction, cable
   constraints, rope hysteresis, velocity updates, torque motors, encoders and
   missed-step counters.
4. Update extrusion, and record the step when a flight recorder is connected.
5. Render when the runner requests a frame.

The Rust core keeps the usual PBD/XPBD shape:

```txt
save previous pose -> integrate pose -> solve constraints -> update velocities
```

Torque mode updates velocity after the cable solve. Each `world.update(dt)`
dispatches commands once, runs the configured number of Rust physics substeps,
and updates extrusion and recording once. The runner uses the fixed scene
timestep, either from a real-time accumulator or in time-budgeted ASAP batches.
A step whose cables cannot balance, or whose arithmetic overflows, is rejected:
the Rust world returns to its state before the step and JavaScript receives a
`RangeError`.

## Cable Paths

A `CablePathComponent` joins ordered cable segments and stores link types,
winding direction, stored length, axial stiffness and damping, and cable width.

A slack span carries no force, including no damping force. A span that becomes
taut during a step damps only the length it newly stretched.

`cablePath:stiffnessPerUnitLength` is the cable's axial stiffness EA (N) and
`cablePath:dampingPerUnitLength` its axial damping B (N·s). A free span of
length L has spring constant EA / L and damping B / L, as in the firmware's
`springKPerUnitLength / distance`, so a line's stiffness depends on its length
and not on how many guides it passes.

Each step classifies the links inside a path. Material crosses a frictionless
pinhole or roller, or a free-spinning wheel, at equal tension; it crosses a
frictional guide once the tension ratio reaches the capstan limit exp(μθ),
where θ is the turn from incoming to outgoing span, and then keeps slipping
until its flow would reverse. Segments joined by such links share one XPBD row
whose constraint is their total length minus their total material, so the
tension is equal (or at the capstan ratio) along the row within the implicit
solve. After the solve the row's material is shared out to match. Sticking
guides, attachments and motorized spools separate rows. Slack
spans share their slack in proportion to length, so slack slides over guides.
Free wheels inside a row turn with the material that passes them. Attachment
updating also handles rolling geometry, hybrid link state and optional line
layering.

The cable solver maps ordinary rigid-body-member endpoints to the parent body,
applies translational and tensor-based angular corrections, and treats supported
spool endpoints as a special one-axis rotational degree of freedom. For
torque-mode spools it also records cable load torque and, where available,
effective stiffness and damping for the motor update in the Rust engine.

## Rigid Bodies and Members

The rigid assembly model uses:

```txt
RigidBodyComponent
RigidBodyMemberComponent
```

`app/scene/rigidBodyBuilder.js` turns an authored rigid-body group into one
simulated parent entity. It computes aggregate mass, center of mass, linear
velocity, and inertia tensor from the members. Member inertia tensors are
rotated into the aggregate frame and combined with parallel-axis terms.

The original entities become zero-mass, non-gravity-affected members with
authored local positions and orientations. The Rust step (`sync_bodies` in
`engine.rs`) derives their world transforms and velocities from the parent
pose. The cable solver redirects a member endpoint's reaction to that parent
body.

This is equivalent to a rigid body with attachment frames, not a collection of
independent bodies connected by XPBD fixed joints. Member attachment is
therefore hard and kinematic; it has no per-joint compliance.

## Spools and Motors

A physical motor housing is fixed to its Hangprinter body, while its spool rotor
has one rotational degree of freedom. hp-sim-3d represents that behavior with a
specialized member model:

- `SpoolStateComponent` stores the spool axis and reference orientation.
- The Rust engine handles position-commanded motors. Open-loop mode uses
  holding and damping torque. Closed-loop mode projects to the target twist.
- The same engine updates torque-commanded motors after the cable solve with
  the solver's cable load.
- Rigid-body-member spools integrate their free twist in member-local space.
- The Rust step recomposes the world orientation from the parent body and
  local member orientation.
- `project_spool()` in `engine.rs` keeps only the twist about the spool axis
  and discards swing.
- Motor paths apply a custom equal-and-opposite rotation or angular impulse to
  the parent body when a spool is a rigid-body member.
- Each shaft turns once per step, by the sum of all its cable impulses. A
  position motor whose drive then exceeds its limit is saturated and the step
  is re-run.

The spool is therefore not a generic XPBD hinge. Direct projection is cheap and
stable, but removing off-axis motion is not the same as solving a bearing
constraint and can discard angular energy without exposing the corresponding
bearing reaction.

## Inertia Tensors

The 3D ECS uses a full 3x3 inertia tensor. `MomentOfInertiaComponent` stores the
local tensor and its inverse; scalar constructor input remains supported as an
isotropic tensor. `src/js/cable_joints_3d/inertia_tensor.js` supplies world-space
tensor transforms, inverse-inertia application, axis-effective inertia, and
parallel-axis aggregation.

The Rust cable constraints and motor/body reaction paths use the same tensor
logic. Spool drive and
spool-axis constraints intentionally reduce it to effective inertia about the
allowed axis, because the current rotor model exposes only that one degree of
freedom.

## Remaining Hinge-Joint Gap

If bearing reactions or off-axis rotor dynamics become important, the next
model should be:

```txt
body <-> motor housing: fixed attachment
motor housing/body <-> spool rotor: hinge joint + angular motor
```

That requires a rotor entity independent of the body, fixed/hinge constraints
between bodies, and a motor constraint that shares corrections through the
existing inverse-inertia tensors. Compliance, damping, and stored constraint
multipliers could then model bearing softness and losses and expose bearing
reaction forces or torques. Whole-step substeps may also be needed for a
stiff hinge. The current one-axis projection remains a
useful simple mode.
