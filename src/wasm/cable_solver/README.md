# Rust physics core

The browser uses a continuing Rust/Wasm world. Local headless worlds, collection
workers, fresh research trials and the profiling CLI default to native Rust. One Rust step owns body integration, position and torque motors,
spool projection and reaction torque, cable attachment geometry, winding and layer
ramps, split/merge topology, hybrid transitions, friction, XPBD cable constraints,
velocity reconstruction, encoders and missed-step counters.
The same dependency-free crate builds as native Rust libraries (`rlib`, `staticlib`
and `cdylib`); neither host implements separate physics.

JavaScript parses and bakes scenes, prepares the world, dispatches commands and
handles transport, interactive edits, rendering, extrusion observations and
recorders. Numeric ECS vectors and scalars view Rust memory directly. Physics
steps pass resource settings and call Rust once; they do not repack entities or
copy poses back. Structural ECS edits rebuild the prepared world. Numeric edits
write the shared records, and topology changes reconcile cable entities and views.
Each world has its own instance and state. Views refresh when Wasm memory grows;
native path buffers detach before topology changes return to JavaScript. Native
allocations remain alive until their views are collected, including escaped views.

```bash
npm run build:native
npm run build:wasm
cargo build --manifest-path src/wasm/cable_solver/Cargo.toml --release
cargo test --manifest-path src/wasm/cable_solver/Cargo.toml
node --test tests/benchmark/native_physics_engine.test.mjs
```

The checked-in `public/wasm/cable_solver.wasm` runs without a Rust toolchain.
Rebuild it after changing Rust. When a merge conflicts in it, take either side,
merge the sources, then rebuild and add it. `wasm32-unknown-unknown` is the Wasm target.
Arithmetic remains f64 with strict floating-point operations. Trigonometry and
exponentials execute in Rust on both targets; the Wasm module has no JavaScript
imports. Small rounding differences are expected. No timestep, compliance,
layering or settling simplification is made.

Build native execution once with `npm run build:native` (Rust and a C compiler
are required; Linux/macOS build recipe). The four Node-API C headers are
[bundled with the bridge](native/node-api/README.md), so no Node development
package, header download or shell initialization is needed for headers.
`NODE_INCLUDE_DIR` can explicitly select a different complete set of headers.
Release and profiling builds use PGO by default: install the matching LLVM tools
with `rustup component add llvm-tools-preview`. The build trains five worlds
(HP3 and HP4 with and without line layering, and HP5) for 50,000 fixed updates
in total, then recompiles using their profile. It targets
the host CPU unless `RUSTFLAGS` already specifies `target-cpu`.
Use `npm run build:native -- --no-pgo` for an untrained portable build, or set
`RUSTFLAGS='-C target-cpu=x86-64'` for PGO with a portable x86-64 target.
Dev builds default to untrained. Explicit `profile-generate`/`profile-use` flags
require `--no-pgo`; instrumentation links Rust's profiling runtime into the addon.
The generated `target/native/physics.node` uses Node-API 8 and statically links
this crate. Its adjacent JSON records the artifact hash, source hashes, compiler
and build profile, plus the PGO profile/trainer hashes and training settings.
Generated host artifacts are ignored by Git. Missing or stale
default builds fail with a rebuild instruction; there is no automatic Wasm fallback.

In Node, `createHeadlessWorld(sceneText)` loads that native addon synchronously,
then creates a full engine per world. The common `rust_physics_engine.js` prepares
and binds the same records for both `NativePhysicsEngine` and `WasmPhysicsEngine`.
Native views use external Float64Array buffers; steps do not copy entity state.
In a browser, await `loadDefaultCableSolverBackend()` before scene registration,
as appBootstrap does. Browser rendering, edits and connections remain JavaScript.

Pass `new WasmPhysicsEngine(module)` for a Wasm world in Node. The profiler
offers `--solver native|wasm`, plus `--native-addon PATH` to select an exact
native build. `HP_SIM5_NATIVE_ENGINE=PATH` selects a custom native artifact
for local services. These explicit artifacts may come from other revisions; their
actual artifact hashes and build metadata are recorded.

For native symbol profiling, build a separate optimized artifact with DWARF:

```bash
npm run build:native -- --profile profiling --output output/native-profile/physics.node
perf record -g --call-graph dwarf -- node scripts/profile_headless.mjs \
  --solver native --native-addon output/native-profile/physics.node \
  --commands INPUT.json --output output/native-profile/run.json
```

`--profile release` is the default; `--profile dev` builds without optimization.
The profiler never builds an artifact. V8 CPU/heap profiles describe the JS host;
use a native profiler to inspect Rust frames. Record plain timings separately.

## Native boundary and prepared records

Native callers use `hp_sim5_cable_solver::engine::PhysicsWorld::new(entities,
paths)`, set `options`, then call `step(dt)`. The core retains state and exposes
entity records and `path_data(index)` for observations or edits. A failed step restores the
starting entity, cable and spool state. Rust distinguishes a non-finite starting
position (with its entity row), non-finite arithmetic, and failure to converge.
Native and Wasm JavaScript callers receive a `RangeError` and can correct the input
or retry from the same state. The signed C ABI status in `abi.rs` is zero on
success, a positive one-based entity row for an invalid starting position, −1
for non-finite arithmetic, and −2 for nonconvergence.
The Node-API adapter in `native/node_bridge.c` supplies the same prepared scene
and motor records through this ABI, and owns only validation, views and lifetime.
Native Rust tests and native/Wasm fixture tests exercise continuing integration,
cables/forces, both motor modes, scene edits and topology changes.

Records use f64 slots, including flags and indices. Entity references in prepared
paths and parents are indices into the entity array; public entity IDs remain in
slot 128. The JavaScript preparation/binding code in `rust_physics_engine.js` is the
complete schema implementation. Entity fields are:

| Slots | Fields |
| --- | --- |
| 0–13 | Position, quaternion, previous position, previous quaternion |
| 14–24 | Member local position, local quaternion, previous local quaternion (Rust) |
| 25–43 | Inertia tensor, inverse inertia tensor, inverse mass |
| 44–46 | Local cable-plane normal |
| 47–48 | Motor stiffness and stiffness·dt² for the cable solve (Rust) |
| 49–57 | Local member flags, parent body index, presence flags for position, quaternion, previous position, previous quaternion, angular update, spin, torque mode |
| 58–68 | Cable damping, torque and stiffness on the spool; 61 `CONTACT_FRICTION` (Coulomb sliding friction μ, dimensionless, ≤ 0 disables); spin and dirty flags; encoder angle and presence; load mask (Rust) |
| 69–74 | Linear velocity, angular velocity |
| 75 | Flags: velocity 1, angular velocity 2, gravity 4, spool 8, motor 16, body 32, inertia 64, mass 128, cable link 256, local cable axis 512, radius 1024, bearing friction 2048, swivel pulley 4096 |
| 76–89 | Spool local axis/reference quaternion, body synced position/quaternion |
| 90–103 | Attachment history position/world quaternion/local quaternion, plane normal |
| 104–106 | Radius, friction coefficient, member physical mass (NaN means absent) |
| 107–120 | Motor command, reference delta, holding torque, pole pairs, damping, speed limit, closed loop, torque target, windage, Coulomb friction, stiction torque/speed, cogging torque/frequency |
| 121–127 | Encoder axis, mass, missed-step maximum/current/reference offset |
| 128–136 | Public ID, machine index, servo integral torque, member order, servo error, knot presence, drive torque, count of path-specific knots, servo engaged |
| 137–143 | Bearing friction torque, swivel entry point and axis |
| 144–147 | Swivel feed entity, motor passive damping, drive stiffness and start speed (Rust) |
| 148–159 | Optional tool/frame contact: 148 `NOZZLE_ACTIVE` (0 disables, ±1 for ±Z, ±2 for ±X, ±3 for ±Y), 149–151 `TIP_LOCAL` (tip offset in carrier frame, m), 152 `MATERIAL_TOP` (effective plane offset along the outward material normal, m), 153 `MATERIAL_COMPLIANCE` (bead normal compliance, m/N), 154 `BED_FORCE` (output normal bed load, N), 155 `MATERIAL_FORCE` (output normal bead load, N), 156 `BACKING_TOP` (underlying course effective top height, world m), 157 `BACKING_COMPLIANCE` (backing incremental normal compliance, m/N), 158 `BED_RADIUS` (spherical bed-probe radius on a rigid member, m; 0 disables), 159 `CONTACT_LOAD` (output rigid bed load at this probe alone, N) |

Optional motor friction parameters and absent missed-step reference offsets use
NaN sentinels internally; these are not non-finite physical observations.

A path has a nine-slot header (joint count, public path ID, axial stiffness
EA, compliance per unit length 1/EA, damping per unit length B, −1 for a path that
touches nothing and otherwise 0, half width, total rest length, machine index), then `count + 1`
five-slot links (kind, clockwise, stored length, knot angle, knot
initialization marker), then `count` sixteen-slot joints (public ID, endpoint
indices, rest length, two attachment vectors, lambda, force magnitude,
transferred magnitude, force vector). Kinds are attachment 0, rolling 1, pinhole 2,
hybrid 3, hybrid-attachment 4. Missing knot angles use NaN. Joint/link views must
refresh after a topology version change. Native records are valid prepared data;
constructors do not parse or validate arbitrary scene documents.

Options 0–2 hold gravity; 3 enables layering; 4 attachment updates; 5 rest-length
clamping; 6 merging; 7 splitting; 8 hybrid transitions; 9 reserved;
10 next public ID; 11 rope hysteresis fraction; 12 hysteresis recovery time;
13 open-loop holding torque scale; 14 global closed-loop mode;
15 constraint timestep (NaN selects the `step` argument); 16–18 default encoder
axis. Slot 19 sets nozzle friction on the bed (NaN uses the tool coefficient). Merge and split remain disabled by default.

## Where to change a physical model

[engine.rs](src/engine.rs) keeps the world and cable records, the rollback
boundary in `step` and the order of updates in `advance`. A trial can be
retried or discarded. Keep all persistent state in the world and include it
in the relevant retry and checkpoint paths. Child modules share those records
and compile into both the native engine and Wasm.

| Calculation | Source |
| --- | --- |
| Rigid body integration, inertia and mounted components | [body](src/engine/body.rs) |
| Motor control, friction, servo drive and encoder observations | [motor](src/engine/motor.rs) |
| Open-loop windings and chopper | [stepper](src/engine/stepper.rs) |
| Wound material, drum frame and layering | [spool](src/engine/spool.rs) |
| Swivels, tangents and attachments | [routing](src/engine/routing.rs) |
| Merge, split and changes at hybrid ends | [topology](src/engine/topology.rs) |
| Slip, bearings and material transfer | [sheave](src/engine/sheave.rs) |
| Force estimates, rows and retries | [constraints](src/engine/constraints.rs), [solver](src/solver.rs) |
| Retained and recovering strain | [hysteresis](src/engine/hysteresis.rs) |
| Bed and print contact | [world interface](src/engine/contact.rs), [line contact](src/engine/line_contact.rs), [print relief](src/engine/print_relief.rs) |
| Serialized cable state | [checkpoint](src/engine/checkpoint.rs) |

## Cable model

`engine/sheave.rs` classifies each interior link every step. Frictionless
guides and free-spinning wheels pass material at equal tension, frictional
guides stick until the span strains leave the capstan cone exp(μθ) and then
slip at that ratio until their flow would reverse. Segments joined by passing
links form one XPBD `Row` (`lib.rs`) whose constraint is total length minus
total material, with compliance Σ ρᵢ dᵢ / EA (ρᵢ is each segment's share of the
row tension) and Kelvin–Voigt damping B / EA. Its force direction is
Σ ρᵢ ∇dᵢ, so material moves within the implicit solve instead of lagging a
step behind it; `transport` then shares the row's material out to match.
Spools and wheels at a row boundary keep their spin coupling; a free wheel
inside a row turns with the material passing it. Open-loop holding springs of
spools on the fixed frame use a linearly implicit step consistent with the
cable solve.

`tests/cable_physics.rs` checks these against closed-form results: EA / L line
stiffness independent of guide count, Atwood capstan friction over pinholes and
rollers, energy behaviour, slack sliding and vanishing spans. Its ignored `replay_prepared_world` test replays records
dumped from a production world (`HP_SIM5_REPLAY`, `HP_SIM5_STEPS`) for
profiling, for example under callgrind with the `profiling` cargo profile.

### Lines that touch things

`PhysicsWorld::set_line_contact` (`engine_set_line_contact`) gives the lines a bed to
touch: an upright block with a friction coefficient. Without one, nothing below runs.
`raise_print` adds what is printed on it, as the height of each 1 mm cell that got higher
(`print_relief.rs`), solid from there down to the bed. `lines_inside` tells whether a line is in a
given block. hp-sim-3d raises the print only once a line is less than 10 cm beside it and 3 cm
above it, and until then a print costs about 0.1 µs per step.

`line_contact.rs` splits a free span where it meets an edge of these, for the length
of a step. The new link acts as a guide with friction, so the solver needs no new
constraint: the pieces share tension along the line, and the edge pushes on it. It slides
along the edge when the pull along it exceeds the friction cone, and lets go when the line
no longer presses on both faces. A line in the print's way takes the shortest way out, over
the top or round a side, and stays on that way as long as it presses on it. There it holds on
to a point, slides up and down a wall or sideways over a top, and steps of up to 1 mm do not
stop it. The pieces are joined again before the step returns, so hosts never see the extra
links. `line_contacts` reads the points where lines bend.

Clear spans stay cheap. After one distance calculation, each knows how far its ends can
move before it can touch, and until then costs one comparison per end and step. In recorded
prints with every span clear, this adds less than 0.1% to the instruction count.
A step with every low line of an HP4 bent costs up to a half more, as the solver gets more segments.

A straight line between ends above the bed's surface, at height 0, cannot meet the bed, so it is
left out there. This matters for machines with their lines at the height of the bed, like the
Slideprinters: a line that lies on the bed is counted as its radius, 0.78 mm, higher, and theirs
would else catch on its edge. A line can so be up to that deep when an end of it gets below the
surface, and is then laid over the edge as described below.

There is no floor here. A tight line is straight between the parts and edges it runs over, so
it gets no lower than the lowest of them, and hp-sim-3d has its floor 2 cm below the lowest
fixed part. Only a carriage that is forced through the bed can take a line end down there, and
then it is the carriage that lacks a contact: a line has no edge to bend over. A loose line
does lie on the floor, but could pull with no more than its friction there, 3 mN per metre
(0.45 times the weight at 0.62 g/m), which the solver leaves out with the weight.

A line found cutting through something, after an edit or when the print grows into it, is laid
round it at its present tension. The length that this takes is called in over 0.25 s, so the
tension rises without a jerk. If a step with contacts fails to converge, it is tried once
more without friction on the edges. A failed step takes back all it did to the contacts.
An exported spool state carries them, so a restored run continues exactly. A span with
contacts reports its largest tension to the host. `line_contacts` has the tension on each
side of every bend. While the engine may merge or split spans itself (options 6 and 7, which
hp-sim-3d leaves off), lines touch nothing. `tests/line_contact.rs` checks this, except the
frictionless retry, which its cases never need. It also checks the tension against capstan
friction, sliding, release and material conservation. `tests/print_contact.rs` compares a
printed block with a bed of that size, and swings 1 kg weights over random prints: no step
fails, and the energy never rises by more than 0.07 J. There the retry does run, about once
in 8000 steps with contact.

Pictures can show lines bent over things that they do not touch in the solver.
`show_line_contact` gives the bed for that and `raise_shown_print` the print, and `line_bends`
finds where the lines bend, by the same rules. Lines that touch things in the solver go the same
way there, and also round what the solver has not been told of yet. This runs only when it is
called, once per picture, and never touches the physics. A picture where no line has come near
anything new takes 1–2 µs, or 6 µs where lines can touch things in the solver.
`tests/line_print.rs` moves 1000 lines over random prints and finds none deeper in than two cells.

## Numerical methods

Native and Wasm run the same Rust step. The engine computes each cable route once, at
the predicted positions, and then finds one tension impulse per cable row. Ropes can
only pull, so no row may push. Damping acts only on stretch: a slack row carries no
force, and a row that becomes taut during the step damps only the newly stretched length.

A scene with more than 64 rows is first split into groups that share no moving body or
shaft; a smaller scene is one group. Each group starts with one pass over its rows, one
at a time. If a loaded row is then still off by more than 1e-12 m and the group has at most
64 rows, the group is solved together as one small linear system. Larger groups, and
groups where that system is singular, keep making passes. Every method uses the same rows,
compliances and pull-only limits. After each pass the solver checks the impulses against
the motion they actually produce, and stops as soon as every loaded row balances to
1e-12 m; an unloaded row may stay slack. A fixed internal limit of 256 passes
(`MAX_PASSES` in `solver.rs`) only guards against pathological workloads. A step that
reaches it is rejected. There is no user setting.

The engine sums the resulting translations and angular impulses before moving each body
or shaft. Position motors that exceed their final drive limit are saturated and the step
is retried from its initial state, retaining passive losses. Fixed-guide radial spans
with an independent point mass are limited by the distance to the guide.

Optional unilateral contact rows (`solver.rs`) share the same complementarity solve as
the cable rows: each active nozzle (`NOZZLE_ACTIVE != 0`) adds a rigid bed row at
`z = 0` (`BED_FORCE`) and, when configured, compliant bead and backing rows
(`MATERIAL_TOP`/`MATERIAL_COMPLIANCE`, `BACKING_TOP`/`BACKING_COMPLIANCE`, reporting
`MATERIAL_FORCE`), while rigid-frame members with `BED_RADIUS > 0` and `PARENT >= 0`
add culled rigid bed-probe rows. The material gap is the dot product of the
world tip and the signed face normal minus the effective plane offset. Both
the force direction and moment arm use that normal. The bed stays horizontal.
Each probe retains its own bed load for rebound and friction even when the
reported body total includes frame probes. Contact rows with no mobile degrees
of freedom are skipped. After velocity reconstruction, active rigid bed contacts arrest upward
separation velocity (`arrest_bed_rebound`) so pre-existing penetration does not launch
the effector, and each loaded contact with `CONTACT_FRICTION > 0` applies one
clamped Coulomb tangential friction impulse (`contact_friction`) without reversing
slip or damping normal motion.

`tests/solver.rs` checks analytic stretch and damping, passive energy, net torque
on a shared drum, and the original HP3/HP4 order-sensitive steps. To time a recorded
trajectory in Rust, use `examples/replay_bench.rs` with a host-write recording from
`scripts/record_engine_replay.mjs`. For Node and firmware-driven calibration, use
`scripts/bench_solver.sh` and `scripts/compare_autocal_runs.py` with the two
build artifacts being compared. See the [physical checks and timings](../../../research/output/session-2026-12-10-unified-cable-solver/report.md).

## Measurements

Use the [profiling recipe](../../../tests/benchmark/HEADLESS_JS_PROFILING.md) and
[full engine report](../../../research/archive/rust-wasm-engine.md). Repeats must have
identical checkpoint hashes within a backend. Cross-backend comparisons check
finite observations, matching structure and discrete metadata, and declared
absolute/relative tolerances. The profiler records both hashes and numerical
error statistics; it does not claim exact rounding parity. Long feedback replays
can exceed those tolerances. `--allow-numerical-drift` records the failed check
explicitly for a reviewed performance experiment. This does not establish
calibration accuracy or acceptance of the changed trajectory.
