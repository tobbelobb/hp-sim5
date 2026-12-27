# hp_kinematics

This directory owns the portable Hangprinter calculations and the host
development tools for Flex and Forward. Each firmware ships its own complete
source tree. A Klipper install needs only the Klipper fork. RRF keeps its
ordinary board builds and reads the machine settings at runtime.

## Build and test

A C99 or C++17 compiler and the standard math library are sufficient for
`include/`. The headers define functions with internal linkage. Include only
what you need. Run `make -C hp_kinematics check` to compile and exercise both
languages. This works with just this directory, outside Git.

From the hp-sim5 root with the usual dependencies installed, run the focused
development checks as needed.

```sh
npm run test:portable
.venv/bin/python hp_kinematics/tools/check_host.py
npm run test:kinematics -- --firmware
```

Flex and Forward include the canonical source directly. The host check stages
the headers in a temporary directory, builds a fresh Klipper C helper and
uses the existing RRF host build directory. It restores the vendored build on
exit. No firmware checkout is edited. The last command checks the actual
vendored headers and runs the cross-layer numerical tests. Only the vendored
build is release evidence. Desktop object sizes and timing do not establish
RAM, stack, flash or real-time budgets on a Duet board.

The optional [Python bindings](bindings/) expose the firmware homing search
and batched winding history. They run offline with caller-supplied encoder
readings. Only Python callers that request these functions need NumPy, CFFI,
Make and a host C compiler. Firmware distributions contain only the portable
headers.

The [calibration controllers](calibration/) run a force search and a
reversible encoder coupling probe. Python can replay individual decisions.
The Node collector can use the same C code with its existing G-code driver.

## Interfaces

| Header | Responsibility |
| --- | --- |
| [swivel_pulley.h](include/swivel_pulley.h) | Tangent point, routed length and turn derivative |
| [line_geometry.h](include/line_geometry.h) | The same point and swivel geometry for inverse and forward calculations |
| [forward_workspace.h](include/forward_workspace.h) | Range seeds and admissible workspace branches |
| [forward_solver.h](include/forward_solver.h) | Frozen residuals, derivatives, quadratic and damped least-squares steps |
| [sheave_route.h](include/sheave_route.h) | Fixed-contact tension transfer and inverse |
| [equilibrium.h](include/equilibrium.h) | Bounded and soft-target static tension solvers for force and moment balance |
| [line_transforms.h](include/line_transforms.h) | Relative payout, span extension and storage correction |
| [axis_prediction.h](include/axis_prediction.h) | One frozen prediction from routed length and direction force to motor payout |
| [drum_transform.h](include/drum_transform.h) | Fractional encoder readings and payout on constant and changing radius drums |
| [spool_history.h](include/spool_history.h) | Bounded winding stack for one axis |
| [physics_state.h](include/physics_state.h) | Preview, commit, rebase and uncertainty across axes |
| [hangprinter_homing.h](include/hangprinter_homing.h) | Encoder-driven homing with caller-supplied time |

The equilibrium input is a row-major matrix at the current line exits.
Use three rows for forces and six for forces plus moments divided by the RMS
attachment radius. Both solvers factor at most a 6 × 6 matrix in double
precision. The caller supplies scratch space sized by `HP_EQ_MAX_AXES` and
the chosen scalar type. On the host, the eight-axis float workspaces take
440 bytes for box constraints and 688 bytes for soft targets. This excludes
the matrix, caller stack frames and compiler temporaries.

- `hp_solve_bounded_tensions` treats the minimum and maximum as hard limits.
  Use `hp_solve_box_forces` directly for explicit lower and upper bounds.
- `hp_solve_soft_forces` uses regularized least squares with a projected
  pretension adjustment. Its minimum is a target. The output respects the
  maximum and the selected sign convention.

A result of `HP_FORCE_ITERATION_LIMIT` supplies the bounded iterate, which the
firmware can use just as before. Discard the result on `HP_FORCE_INVALID`.

Lengths are in millimetres and forces in newtons. Positive payout releases
line. A solver previews a frozen state. The motion owner commits executed
travel, preserves uncertainty across a rebase and reconciles interruptions.
Configuration, step rounding, planning and device I/O stay in each adapter.
The Rust simulator and Autocal fits can use different models and parameters.
Compare them using independent [fixtures](../tests/fixtures/kinematics/).

## Convert an encoder reading

Construct an `hp_drum` per axis from the origin radius, the encoder scale
times that radius, reeving, lines sharing the drum and buildup. For steps,
the scale times radius is `U × steps per drum revolution / (2π)`. For motor
degrees, use `360 × spool teeth / motor teeth` steps per drum revolution.
Multiple lines on one drum only affect buildup. Lines on separate drums
sharing the same load affect span mechanics.

Call `hp_drum_payout` for a fractional encoder reading. The inverse,
`hp_drum_motor`, takes the nonnegative radius branch. RRF and Flex request
`HP_DRUM_REJECT` for a payout beyond the physical limit. Klipper requests
`HP_DRUM_CLAMP` and converts back to nominal stepper millimetres. Each
adapter keeps its own threshold for switching to a constant radius.

## Trace a prediction

The inverse transform and the forward residual use the same `hp_predict_axis`
calculation. Supply the home distance and extension, a routed distance, the
total direction force and optional snapshots of the sheaves and winding.
The output exposes each tension, the span correction, rest payout, winding
strain and final payout. The [Flex trace](dev/flex/README.md#trace-one-pose)
also shows the adapter's integer motor command and rounding error.

The spring length per path is `U × distance + guy + mover return`. The
return is the extra free rope between fixtures on the effector, excluding
rope wrapped around a wheel. Leave it at zero if the path has no return.
Move any return already included in the guy length out of that value first.
The guy uses drum-side tension. The mover return uses mean carrying-leg
tension, an approximation when those legs carry unequal loads.

For the [unlayered HP5r test scene](../tests/fixtures/kinematics/hp5r_spring_replay.mjs)
the lengths in mm, in A B C D I order, are `85.512 85.512 85.512 85.512 0`.
In RRF use `M666.1 L85.512:85.512:85.512:85.512:0`. Bare `M666.1`
reports the values and `M500` saves them. The `L` parameter on `M666`
still describes the motor gear. Set the lengths before homing. Changing
them requires a new home even though the recorded winding is preserved.
In Klipper use
`winch_effector_reeving_lengths: 85.512, 85.512, 85.512, 85.512, 0`.
Both adapters default to zero. This example depends on the routing and
layering. Ordinary Autocal does not read the extra setting. In experiments
with it enabled, allow for the difference between controller and estimator.

## Recover a pose

The [development driver](dev/forward/motorstepstocartesiantest_quadratic.cpp)
shows how to construct an `hp_forward_problem`. It borrows the line geometry,
home distances and observed payouts in mm. Each entry is relative to the
attachment on a fixed-orientation mover. A positive wheel radius requires a
unit swivel axis. The optional correction callback evaluates the same
stretch and storage corrections used on the inverse path. Keep the snapshot
constant until the solve returns. Use a null callback for rigid lines.

`hp_forward_evaluate` fills the residuals and returns half their squared
norm. Order 1 also fills the Jacobian, and order 2 adds the geometric
Hessians. The [forward notes](dev/forward/README.md) describe the approximation.
`hp_forward_solve` needs one caller-owned workspace per simultaneous solve.
Set `HP_FORWARD_MAX_AXES` before including the header to change its capacity.
Check the returned status before accepting a pose. `HP_FORWARD_CONVERGED`
means the step was small and the final pose was admissible. Use the residual
cost for a separate fit check. Both firmware adapters reject values above
10 mm². Singular geometry, missing seeds, invalid data and iteration limits
return failure statuses. The driver retains the trial position for diagnostics.

## Distribute a change

Edit `include/` here. Check both profiles before preparing a release.

```sh
.venv/bin/python hp_kinematics/export.py --stage output/kinematics
.venv/bin/python hp_kinematics/export.py --check
```

Staging writes independent `rrf/` and `klipper/` include directories and a
versioned file digest list in each. Checking compares every managed file
and the checked-in [distribution records](distributions/) without writing.
During development a difference is expected until the release step.

For a new distribution, update [VERSION](VERSION), then run
`.venv/bin/python hp_kinematics/export.py --write` with clean firmware
checkouts. Pass `rrf` or `klipper` to limit the export. Review each diff,
including adapter and build dependency lists if adding a header. Run the
vendored tests, publish the firmware branches and commit the resulting
submodule pins and distribution records here. Unrelated firmware files stay
under their adapter's control.

The RRF export preserves `ForwardWorkspace.h` and `SwivelPulley.h`.
Klipper uses double precision for the line transforms. Flex and RRF use
float. RRF sets the coil storage type to float and capacity to 64 through
`PhysicsStateConfig.h`. Klipper uses double and 256 coils. Keep the same
state layout in every translation unit of a given consumer.

## Check the Duet builds

The [ARM object check](tools/check_rrf_board.py) uses the pinned RRF
Makefiles and vendored headers, including the board's MCU, FPU, C++ dialect,
optimization and warning settings. Install the Arm GNU 15.2.Rel1 cross tools
on your PATH or pass `--prefix /path/to/bin/arm-none-eabi-`. From the
hp-sim5 root run

```sh
git submodule update --init --jobs 2 RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib RRF/CoreN2G RRF/FreeRTOS
.venv/bin/python hp_kinematics/tools/check_rrf_board.py --planner --json output/rrf-board.json
```

To check a single adapter quickly, omit `--planner` and add for example
`--board Duet3_MB6HC`. Without a board filter the check also covers the
MB6XD and Mini 5+. The Mini has no second CAN port, so it must omit the
dual-CAN homing search. With `--planner` the check also builds Move, DDA,
DDARing, GCodes2, Kinematics, Tasks and nano-mallocr. The firmware CI job
saves the JSON as the `rrf-board` artifact.

### Default movement RAM

Use RRF #9 (`73986bc6`) as the baseline. Each row includes Move, its 4,096-byte
task stack, all initial queue nodes and the selected kinematics. Both winding
states and the solver workspaces are part of the Hangprinter object. Only
history-dependent kinematics allocate a transition array per ring. A stable
16-bit slot fits in DDA padding and follows the node through hold jogs.
No allocation occurs during planning or retirement.

| Board | Slots | Cartesian before | Now | Change | Hangprinter before | Now | Change |
|---|---:|---:|---:|---:|---:|---:|---:|
| Mini 5+ | 40 | 21,488 | 19,732 | −1,756 | 32,472 | 32,484 | +12 |
| MB6HC | 120 | 79,016 | 73,736 | −5,280 | 83,448 | 83,464 | +16 |
| MB6XD | 120 | 75,028 | 69,276 | −5,752 | 79,460 | 79,004 | −456 |

These estimates use target sizes and fresh allocations in bytes. Each DDA
shrinks by 44 bytes. MB6XD also saves four bytes per node because the old
396-byte nodes requested eight-byte alignment. The new nodes request their
natural four-byte alignment. Allow eight bytes per nano-malloc chunk for
Move, the kinematics and each history array. The stack control block, other
unchanged allocations, initial alignment, fragmentation and free-list slack
are excluded. Other stateless printers get the same queue savings as Cartesian.
CI requires unchanged queue depth, savings of at least 40 bytes per slot
for Cartesian and at most 32 bytes of extra live RAM for Hangprinter.

M669 keeps the old kinematics until the replacement and all rings are ready.
Growing a queue with M595 temporarily needs both the old and new history
arrays. On failure it keeps the old queue, endpoints and grace period.
Freed chunks remain reusable by malloc. They do not replenish permanent RAM.
Optional heap growth and permanent reservations leave 1,024 bytes unclaimed.

CI adds `--allocator` to run the compiled allocation code in a single-thread
Cortex-M emulator. For a local run install `unicorn==2.1.4` and
`pyelftools==0.33` in the test environment. The harness stubs mutexes,
traps reset and assertion handlers, and tests alignment, exhaustion,
overflow and free-list reuse. It checks ordinary malloc still reaches the
reset handler on exhaustion. The host simulator separately injects failures
during machine selection and queue growth.

### Move task stack budget

With `--planner`, CI reads the Move task symbol from the ARM object and
subtracts the target's TaskBase size. It joins GCC's static call graphs
across Move, DDARing, DDA and HangprinterKinematics. The
[stack check](tools/rrf_move_stack.py) follows both planner overrides and
the forward solver's indirect payout callback. It checks ordinary moves
and the longer path through hold jog insertion. Each path in the JSON
lists the simultaneous frames and their sizes. The Move task uses two
separate buffers in the Hangprinter instance. Only other callers take
the out-of-line local workspace branch.

The release check requires 1,024 bytes above the deepest counted path.
Allow 256 bytes for floating-point context save and alignment, 256 for
library and other external calls, and 512 for additional margin. These
are engineering allowances. If the compiler changes inlining or dispatch,
review the generated code before updating the expected paths.

| Arm GNU 15.2.Rel1, bytes | Mini 5+ | MB6HC | MB6XD |
|---|---:|---:|---:|
| Move stack | 4,096 | 4,096 | 4,096 |
| Raw with forward, force and swivel calculations | 2,848 | 2,552 | 2,544 |
| Raw including hold jog callers | 2,960 | 2,744 | 2,736 |
| Mapped including hold jog callers | 1,904 | 1,864 | 1,856 |
| Minimum spare before allowances | 1,136 | 1,352 | 1,360 |

RRF #9's stack and solver workspace sizes are unchanged. The check
covers the selected planning paths before linking. It cannot certify
total RAM, other tasks, worst-case preemption or deadlines. Before board
release, check linked images, free heap and stack high-water marks under
both flex algorithms, raw moves, swivel geometry, holds and concurrent
position queries.

## Development tools and provenance

The development ports retain the C++ solvers, independent NumPy/SciPy tests,
drivers and small comparison datasets from
[Flex 04fea524](https://gitlab.com/tobben/hangprinter-flex-compensation/-/tree/04fea5244055b46d7e05ea2badcdd092bd08845c)
and [Forward 1063e3f2](https://gitlab.com/tobben/hangprinter-forward-transform/-/tree/1063e3f29a54141ee68f6753dfa9d6aa357ab662).
Those revisions also hold the old plotting scripts, papers, illustrations
and historical firmware patch audits. Current firmware kernel checks live in
[test_firmware_force_kernels.py](../tests/python/test_firmware_force_kernels.py).

When updating a checkout with the old submodules initialized, Git may leave
the two untracked working directories in place. Save any local work before
moving them aside. Nothing in the current build reads them.
