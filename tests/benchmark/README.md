# Native HP4 logo benchmark

For the required bounded regression gate, run `npm run test:physics`. It rebuilds
native/Wasm physics and checks the first 20 seconds of the production layered
HP4 logo at the catalogue default of one substep and an explicit
four-substep override, plus loaded-state settling at one, two and four substeps
and symmetric pretension convergence in native/Wasm. It runs automatically
under `npm test` and CI. The longer benchmarks below are optional.

Failures report the backend and motion step or settling substep count. Reproduce
with `npm run test:physics`; startup/parity checks and passing at higher substep
counts do not establish stability at browser defaults. The motion gate also
bounds tilt and verifies that the effector settles after commands stop. Keep
both the catalogue-default and one-substep cases when diagnosing failures. These
tests use production backends without a browser.

For production Rust HP3/HP4 profiling, see
[headless profiling](HEADLESS_JS_PROFILING.md), including per-system timing,
V8 CPU/allocation profiles, GC measurements and frozen autocal replay.

For full-autocal recording-mode time/storage comparisons, use
[`autocal_recording_modes.py`](autocal_recording_modes.py). The
[recording cost report](../../research/archive/autocal-recording-performance.md) contains
measured results, workload/trajectory equivalence gates and reproduction steps.

The headless profiler selects native or Wasm explicitly and records the loaded
artifact and source hashes:

```bash
npm run build:native -- --no-pgo
npm run build:wasm
node scripts/profile_headless.mjs --solver native --machine hp4 \
  --commands /tmp/hp4-rrf.json --layering on --output /tmp/hp4-native.json
node scripts/profile_headless.mjs --solver wasm --machine hp4 \
  --commands /tmp/hp4-rrf.json --layering on --output /tmp/hp4-wasm.json
```

Use `--compare /tmp/hp4-native.json` to check another engine against the
recorded checkpoints. Keep repeats sequential and avoid other benchmarks or
tests competing for CPU. The profiler uses the production headless world with a
2 ms firmware tick, one substep, line layering and open-loop motors.

For native solver revision comparisons, capture the host inputs with
[`record_engine_replay.mjs`](../../scripts/record_engine_replay.mjs). Run
[`replay_bench`](../../src/wasm/cable_solver/examples/replay_bench.rs) at each
revision on the same `.hpr` file with matching `--steps` and `--every` settings.
Keep each `--trace` binary and its adjacent `.json` sidecar, then compare them
from the repository root.

```bash
.venv/bin/python scripts/engine_trace_compare.py reference.bin candidate.bin
```

The comparator reports physical differences in effector pose and velocity,
cable tensions and force vectors, spool torques, and encoder angles.

For complete-logo path accuracy (native, closed loop), run:

```bash
node tests/benchmark/logo_accuracy.mjs --machine hp4
node tests/benchmark/logo_accuracy.mjs --machine hp4 --substeps 4
node tests/benchmark/logo_accuracy.mjs --machine hp4_w_line_layers --open-loop
```

`--scene PATH` replaces the machine's scene, for example one with injected motor
losses. The output's `peakDriveFraction` is each motor's largest drive torque
as a fraction of its holding torque. `--trace PATH` writes the effector position
after every step as little-endian float64 x, y, z in metres, so two runs of the
same commands can be compared step by step.

[HP4 solver convergence measurements](hp4_substeps.md) record how an earlier
solver's iteration setting was chosen, and the stability bounds.
