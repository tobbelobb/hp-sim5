# hp-sim5 - Hangprinter Simulator

![A research agent driving the hp-sim5 browser simulator](https://hangprinter.org/status/simulator-showcase-v2-optimized.gif)

hp-sim5 simulates the physics of [Hangprinter](https://hangprinter.org).
Lines, spools, motors, and firmware are all simulated in great detail.

Simulation makes experimentation fast and cheap.
Structured experiments enable us to improve Hangprinter.

[![Physics Detectives: a research agent investigating cable robot physics in hp-sim5](https://hangprinter.org/status/physics-detectives-poster.jpg)](https://youtu.be/EF6ysAlkPC4)

*A research agent using hp-sim5 to investigate cable robot physics.
Click to watch [Physics Detectives on YouTube](https://youtu.be/EF6ysAlkPC4).*

Use your current coding conversation for simulation research.
[`hp-sim5-research-agent`](research/README.md) can start private experiment tools
and save numeric and Rerun evidence. The same guide covers
[standalone Codex and Claude Code sessions](research/README.md#setup-and-interactive-use).
The [research architecture map](research/architecture.md) explains which tools
own each world, how configuration reaches physics and what gets recorded.
Find prior results in the [research catalog](research/catalog.md).

When changing a subsystem, check the [architectural ossification tracker](OSSIFICATION.md) for workarounds to remove.

For a manager that delegates research and arranges review, see
[Research Programs](research-program/README.md). The implementation and short role prompts live in [`research-program/`](research-program/).

For portable local and Google Colab experiment execution (including parallel CPU batches) and persistent Google Drive artifact storage, see [Simulation Infrastructure](human_docs/simulation-infrastructure.md) and [`scripts/hp_sim5_run.py`](scripts/hp_sim5_run.py).

Example usecases:
 - **Automate and Validate Hardware Design**
 - **Digital Twin**
 - **Automate and Validate Software Design**

Try the app:
- [Live 3D Hangprinter simulator](https://hp-sim-3d.hangprinter.org/)
- The simulator source is under [`hp-sim-3d/`](hp-sim-3d/), with current architecture and physics notes in [`hp-sim-3d/README.md`](hp-sim-3d/README.md).

## Cable Joints and Physics Engine
hp-sim5 includes a Cable Joints library and XPBD physics engine inspired and coded from the work of [Matthias
Müller](https://matthias-research.github.io/pages/index.html).

The cable model uses a massless-tendon approach similar to the one Nvidia's
[Newton physics engine](https://newton-physics.github.io/newton/latest/tendons.html)
is now upstreaming ([PR #4132](https://github.com/newton-physics/newton/pull/4132)).
hp-sim5 borrowed the approach from Nvidia's researchers, and their new work is
expected to be folded back into hp-sim5's engine.

The physics engine is shared by the browser and headless workflows: one Rust
crate compiles to WebAssembly for the browser and to a native Node addon for
research, autocal and regression tests. JavaScript owns scene loading, commands,
rendering and the ECS application layer; it does not contain a second physics
implementation. See [`src/wasm/cable_solver/README.md`](src/wasm/cable_solver/README.md)
and [`hp-sim-3d/README.md`](hp-sim-3d/README.md).

hp-sim5 also includes lots of other code (subrepos, or "sub-projects") to make the best use of the simulation within the Hangprinter Project:
 - **klipper (fork)**
 - **ReprapFirmware (fork)**
 - **flex-compensation-dev**
 - **forward-transform-dev**
 - **autocal**

hp-sim5 has added quite a bit to each of its sub-projects:

## Klipper fork
 - Has flex compensation from flex-compensation-dev
 - Has forward transform from forward-transform-dev
 - Much improved support for Hangprinter and other cable robots. On par with ReprapFirmware (except the closed-loop parts, such as autocal and force/torque mode).
 - Learn more in this Klipper pull request: [klipper/pull/7093](https://github.com/Klipper3d/klipper/pull/7093)

## ReprapFirmware
 - Has flex compensation from flex-compensation-dev
 - Has forward transform from forward-transform-dev
 - Has host control mode support similar to Klipper.
 - Learn more in [RRF/README.md](RRF/README.md).

## Flex Compensation Dev
 - Our own repo solely devoted to developing flex compensation for all cable robots.
 - Provides two algorithms for flex compensation, called QP and Tikhonov. Both are implemented in our ReprapFirmware and Klipper forks.
 - Supports any anchor configuration.
 - Learn more in [flex-compensation-dev/hangprinter-flex-compensation/README.md](flex-compensation-dev/hangprinter-flex-compensation/README.md).

## Forward Transform Dev
 - Our own repo devoted to developing forward transforms for all cable robots.
 - Provides state-of-the-art forward transform for a wide range of cable robots.
 - Tested on simulated data for five setups called Slideprinter, Hangprinter v3, Hangprinter v4, CubeCorners, and SkyCam.
 - Implements three approaches:
   * "Pott", based on "On the forward kinematics of cable-driven parallel robots", Pott & Schmidt (2015).
   * "Nice", based on "Kinematics and statics of cable-driven parallel robots by interval-analysis-based methods", Berti (2015)
   * "Quadratic", based on "Fast and Reliable Iterative Cable-Driven Parallel Robot Forward Kinematics: A Quadratic Approximation Approach", by Mahnke & Caverly (2025)
 - The quadratic approach is generally best, and was chosen for ReprapFirmware and Klipper.
 - Learn more in [forward-transform-dev/hangprinter-forward-transform/README.md](forward-transform-dev/hangprinter-forward-transform/README.md).

## Autocal
 - Our own directory for developing automatic calibration.
 - Provides a uniquely user friendly way to find anchor positions using torque/force mode + encoders only.
 - Very high level of abstraction, enabled by
   * Self-tuning of torques/forces to use during calibration
   * Self-calibrating encoder noise
   * Feature based optimizations, exploiting geometric patterns rather than collecting random samples
   * Active learning, actively searching for the best places to collect the next data
   * Outlier-robust filtering on two levels. If a few data points are bad, they will be detected and discarded thanks to its GNC-IRLS style pointwise loss.
 - As a result, it will try very hard to find the anchors, without requiring any human guidance.
 - Models Slideprinter, four- and five-anchor Hangprinters, CubeCorners, and SkyCam geometries.
 - Simulation collection supports the RRF host simulator by default and a Klipper API-mode backend via `--firmware klipper`.
 - Learn more in [autocal/README.md](autocal/README.md) and [autocal/README_elliptical_feature_calibration.md](autocal/README_elliptical_feature_calibration.md).


## Quick Start

To skip the benchmark branches while retaining full source history, run

```sh
git clone --single-branch --branch main https://github.com/tobbelobb/hp-sim5.git
cd hp-sim5
```

### Running Demos Locally
1. Install Node.js. Run for example:
   ```
   nvm install --lts
   nvm use --lts
   nvm alias default 'lts/*'
   ```
2. With Python 3.11 or later installed, run these commands in the repository. The public
   [print presets](assets/README.md) need a one-time download of about 385 MiB.
   ```bash
   npm ci
   python3 scripts/fetch_assets.py --group commands
   npx vite
   ```
3. Open <http://localhost:5173/hp-sim5/hp-sim-3d/>.
4. Ready to hack away on the js side!

### Using the 3D Hangprinter simulator

The browser's default machine is Hangprinter v4, authored in
`public/usd_scenes/hp4.usda`. [`machines/catalog.json`](machines/catalog.json)
records each machine's scene, physics substeps, firmware
configs and compiled commands. Choose a workflow for your experiment:

| Goal | Workflow |
| --- | --- |
| Print a test piece, play your own print or interact with machines | **Print** starts Squares. Its arrow offers Squares, Logo and Benchy. **Upload File** accepts firmware output and **Machines** selects scenes. Uploading `.gcode` shows how to compile it with `scripts/compile_gcode.py`. |
| Inspect a browser print step by step | Run the Python flight-recorder receiver, then connect with **Settings → Rerun Recorder** in the browser. The browser's Wasm core still runs the physics. |
| Run machine physics without a browser or firmware | Use the native Rust headless worker with the same USDA and a JSON sequence of motor commands. |
| Check numerical agreement between Wasm and native | Run the headless differential tests; visual inspection alone does not establish parity. |

To record a browser print, keep Vite running and start this in another terminal
after installing the [Python dependencies](#python-dependencies):

```bash
.venv/bin/python scripts/hangprinter_flight_recorder.py
```

Open the **viewer URL printed by that process**. In the simulator, click **Reset**,
then in **Settings** click **Rerun Recorder**'s **Off** button, wait for
**● Recording**, then choose **Logo** from the arrow beside **Print**. Click the recorder button again to finish. The receiver prints the saved `.rrd` path.
Opening that file with `.venv/bin/rerun PATH.rrd` replays it; it does not start
another simulation or recording.

For headless native Rust work, use `hp_sim5_research.experiments.run_experiment`
or the MCP tools described in [`research/README.md`](research/README.md). Native
commands use **motor radians and metres of extrusion**. The headless worker does
not consume G-code directly; compile it with `scripts/compile_gcode.py` and play
the result with the firmware players or the browser uploader.

The [recording and manual-test guide](hp-sim-3d/FLIGHT_RECORDER.md) covers the
browser recorder, viewer and locating the effector marker. The
[3D README](hp-sim-3d/README.md) lists machine presets and the manual checklist.


## Python dependencies

[`scripts/setup_checkout.sh`](scripts/setup_checkout.sh) does this for you, together with
[everything else the tests need](#set-up-a-clone-or-worktree). By hand, it might look like this with Ubuntu + venv:

```
sudo apt install python3-venv
python3 -m venv .venv
source .venv/bin/activate
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install -r requirements.txt

# Optional CPU JAX dependency for autocal's fast optimizer mode:
.venv/bin/python -m pip install -r autocal/requirements-jax-cpu.txt

# Optional dependency for klipper
.venv/bin/python -m pip install -r klipper/scripts/klippy-requirements.txt
```



## Tests

These commands cover hp-sim5-specific checks. Git submodules such as Klipper
and ReprapFirmware also have their own upstream suites.

### Set up a clone or worktree

A new clone or Git worktree lacks `.venv`, `node_modules`, the submodules and
the compiled physics, and many tests fail without them. With Node LTS, Python 3
and stable Rust with Clippy and the `wasm32-unknown-unknown` target installed, run:

```bash
scripts/setup_checkout.sh
```

It adds what is missing and leaves the rest alone. A worktree links to the main
checkout's `.venv` and copies its submodules. Setup downloads the small test
fixtures. For all presets and production builds, also run
`.venv/bin/python scripts/fetch_assets.py --group commands`. See the
[asset and recovery guide](assets/README.md) for archived research and older checkouts.

### Run quick checks while editing

`npm run check` runs `npm run lint` and then the Jest and pytest files that
import or name the files you changed since `origin/main`. It first rebuilds the
native engine if needed, for example after a branch switch. Use
`npm run test:changed -- --list` to see the selection. Engine changes also run
both suites below, including changes confined to Rust. The main local suite
covers additional effects that import tracing misses.

### Check the boundaries between firmware, simulation and calibration

- `npm run test:invariants` checks the Rust solver and Python range model.
  It includes a torque hold and a free rotor, independent rope, support and
  drum limits, and the loaded-home range and joint fit stiffness derivative.
- `npm run test:journey` compiles a short print with both firmwares, then runs
  every catalog scene with layering on and off in native and Wasm physics.
  The command builds missing artifacts and shares recordings only between
  cases with the same firmware configuration and input. COPacabana has
  zero cable width, so both settings use its fixed-radius profile.
  Batch G28 sets the origin at the scene's home. The separate live homing
  tests cover encoder search from slack lines.

The print traces two opposite semicircles and a straight line. The test
compares the nozzle with the expected position at each increment of filament
and checks bed clearance, the full 3.3 mm of extrusion, queue drain and a
separate final travel move. CI runs the invariants in the core suite and the
print matrix in the firmware suite.

`npm run lint` checks the working tree,
including new files, and runs in CI on pull requests, merge groups and pushes
to main. See [static analysis](human_docs/static-analysis.md) for what it catches
and how to handle a false positive.

### Run the main local suite
```bash
scripts/run_ci_tests.sh
```

CI runs its two halves as separate jobs, and you can too:

```bash
npm test                          # or scripts/run_ci_tests.sh core
scripts/run_ci_tests.sh services
```

`npm test` rebuilds the native engine, then runs Jest, the autocal Python tests,
the headless HP4 motion and stability regressions, the Rust tests and the other
engine tests in `tests/benchmark`. `services` runs the Python research, service
and firmware tests. For physics failures, see the
[regression test notes](tests/benchmark/README.md). For a single file, use
`npx jest <file>`, `node --test <file>` or `.venv/bin/python -m pytest <file>`.

No suite runs the browser tests `tests/hp-sim-3d-browser-smoke.mjs`,
`tests/homepage-simulator-browser.mjs` and `tests/homepage-video-browser.mjs`, or the
4-minute print `tests/benchmark/hp3_benchy_contact.mjs`. Run them with
`node --test <file>` after changing what they cover.

Default Python runs exclude tests marked `slow` (simulators, recorders, MCP
servers and research hosts) and `heavy` (multi-minute full auto-calibration).
Run `-m "slow and not heavy"` for integration, `-m heavy` for full autocal,
or `-m ""` to include all tests. Tests that need a real headless rerun viewer
skip unless `HP_SIM5_TEST_RERUN_VIEWER=1` is set. The
[3D harness guide](tests/parity3d/README.md) lists the opt-in lifecycle
repeatability command; short lifecycle and loaded-torque checks remain in CI.

[The test strategy](PHYSICS.md#testing-strategy) uses four tiers:

| Tier | Scope |
| --- | --- |
| 0 | Isolated Rust, JavaScript and Python unit tests, including the rough-bootstrap and sheave-friction regressions. |
| 1 | In-process contracts and recorded-data fits. The HP5r replay fits fresh anchors from a disturbed seed in an existing nominal dataset. CI also runs that fit and the two CPU-sensitive regressions under OpenBLAS Sandy Bridge. |
| 2 | Bounded live integration in `-m "slow and not heavy"`, including an impaired HP5r force and encoder round trip and one real sweep through compliance probing, fitting, and refinement planning. |
| 3 | Full headless calibration, scored against execution history. The HP5r hysteresis + stick-slip job checks on default-branch pushes and the first of each month, and runs when the fingerprint needs a new measurement. Workflow dispatch forces a paired run of the fast checks and the full benchmark. |

The HP5r replay checks fit accuracy on fixed observations. The live check exercises
the current firmware and physics together. The full job also covers adaptive
acquisition and stopping, final parameter application, and calibration accuracy
on newly collected data. On the scheduled or manual full run, the job summary
shows the fast-check result alongside the full benchmark review.

`scripts/run_ci_tests.sh` runs the fast CI lane locally, quickest suites first,
with one pytest worker per CPU (`PYTEST_WORKERS=0` for serial). A new
`tests/benchmark/*.test.mjs` file runs there automatically unless the script
excludes it by name. Simulator tests and
headless autocal use the incremental CMake and Cargo builds, with two build jobs
and a lock shared with direct native and Wasm builds. Native preparation retains
the installed profile, including PGO. A build failure stops the test before motion. Use `HP_SIM5_NATIVE_ENGINE`, `HP_SIM5_WASM_PATH`, or
`HP_SIM5_RRF_BINARY` explicitly when comparing historical builds. Headless
manifests record the loaded binaries' hashes.

### Autocal-only filtering
```bash
.venv/bin/python -m pytest autocal/tests
.venv/bin/python -m pytest autocal/tests -k autocal
.venv/bin/python -m pytest autocal/tests/test_autocal_cli.py
.venv/bin/python -m pytest autocal/tests/test_filter_pass_spool_fit.py
```

### Tests of ReprapFirmware's http endpoint
```
tests/run_all_rrf_http_endpoint_tests.sh
```

### Simulator / E2E tests (requires visible browser and CMake)
```bash
node autocal/control/tests/e2e/collect_single_sweep.e2e.test.mjs --sim
node autocal/control/tests/e2e/find_minimum_moving_force.e2e.test.mjs --sim
node autocal/control/tests/e2e/find_edge_force.e2e.test.mjs --sim
node autocal/control/tests/e2e/wait_for_stable_encoders.e2e.test.mjs --sim
node autocal/control/tests/e2e/return_to_origin_one_at_a_time.e2e.test.mjs --sim
node autocal/control/tests/e2e/return_to_origin_all_at_once.e2e.test.mjs --sim
node autocal/control/tests/e2e/calibrate_encoder_noise.e2e.test.mjs --sim
```

### Visual/manual checks
```bash
npx vite
# open tests/html/*.html in the browser for cable_joints 2D/3D visual tests
```

### Determinism scripts
```bash
RRF/tests/run_draw_squares_determinism_test.sh
RRF/tests/run_logo_determinism_test.sh
RRF/tests/run_logo_slideprinter_determinism_test.sh
```

## hp-sim5 context: the Hangprinter Project
hp-sim5 is part of an effort to automate the Hangprinter Project.
We want to automate everything except the actual users,
and digitize everything except the finished working machines and their output.
For the broader state of Hangprinter hardware, firmware, and research, see the
[Hangprinter status page](https://hangprinter.org/status/).
