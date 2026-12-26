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
| [forward_workspace.h](include/forward_workspace.h) | Range seeds and admissible workspace branches |
| [sheave_route.h](include/sheave_route.h) | Fixed-contact tension transfer and inverse |
| [line_transforms.h](include/line_transforms.h) | Relative payout, span extension and storage correction |
| [spool_history.h](include/spool_history.h) | Bounded winding stack for one axis |
| [physics_state.h](include/physics_state.h) | Preview, commit, rebase and uncertainty across axes |
| [hangprinter_homing.h](include/hangprinter_homing.h) | Encoder-driven homing with caller-supplied time |

Lengths are in millimetres and forces in newtons. Positive payout releases
line. A solver previews a frozen state. The motion owner commits executed
travel, preserves uncertainty across a rebase and reconciles interruptions.
Configuration, step rounding, planning and device I/O stay in each adapter.
The Rust simulator and Autocal fits can use different models and parameters.
Compare them using independent [fixtures](../tests/fixtures/kinematics/).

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
