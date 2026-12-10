# Reproduce the native solver comparisons

Start at hp-sim5 revision `fceed731f94fbe94e0b9c334f8b51f5923eae87e` with the files in this research folder. Use Node 22.23.5 or compatible, Rust 1.99.1 with `llvm-tools-preview`, a C compiler and the repository Node dependencies. Use a disposable checkout or an isolated VM. The patches apply individually to the same revision. Each build runs the repository's normal two-pass PGO recipe and uses the same trainer. Use one compile or replay at a time on the benchmark machine.

```bash
r=research/output/session-2026-12-10-native-solver-speed
artifacts=$(mktemp -d)
results=$(mktemp -d)
export CARGO_BUILD_JOBS=2
node scripts/build_native_physics.mjs --output "$artifacts/base.node"
for v in profile adaptive direct coupled warm sor tuned adaptive-tuned; do
  git apply "$r/$v.patch"
  node scripts/build_native_physics.mjs --output "$artifacts/$v.node"
  git apply -R "$r/$v.patch"
done

bash "$r/run_matrix.sh" "$artifacts" "$results" profile
bash "$r/run_matrix.sh" "$artifacts" "$results" timing
bash "$r/run_matrix.sh" "$artifacts" "$results" choices
bash "$r/run_extended.sh" "$artifacts" "$results"
bash "$r/run_tuning.sh" "$artifacts" "$results"
bash "$r/run_paired.sh" "$artifacts" "$results"
NEDO_QUIET_FORCE_N=0.001 node "$r/passive.mjs" "$artifacts/base.node" "$artifacts/adaptive.node" \
  "$artifacts/direct.node" "$artifacts/coupled.node" "$artifacts/warm.node" \
  "$artifacts/sor.node" "$artifacts/tuned.node" > "$results/passive.json" 2> "$results/passive.log"
bash "$r/run_adaptive_tuning.sh" "$artifacts" "$results"
bash "$r/run_fidelity_tuning.sh" "$artifacts" "$results"

for v in base adaptive direct coupled; do
  node "$r/fidelity.mjs" capture "$artifacts/$v.node" "$results/trace-$v.json"
  node "$r/fidelity.mjs" compare "$results/trace-base.json" "$results/trace-$v.json" "$results/fidelity-$v.json"
done
.venv/bin/python "$r/summarize.py" "$results" "$results/summary.json"
.venv/bin/python "$r/plot.py" "$results/summary.json" "$results/benchmark.html"

OPENBLAS_NUM_THREADS=1 .venv/bin/python "$r/frozen_tangent.py"
OPENBLAS_NUM_THREADS=1 .venv/bin/python "$r/learned_tangent.py"
```

The phase build prints 13 counters in this order.

1. External ticks, inclusive native elapsed nanoseconds and internal advances.
2. Before constraints, all constraints and after constraints, each in nanoseconds.
3. Branch solves, cumulative rows, cumulative segments and row calls.
4. Inclusive first sweeps, all sweeps and material transport, each in nanoseconds.

The block and warm builds print the number of row solves, accepted predictors and completed row sweeps. The Colab VM exposes two hardware threads on one core. Each run was scheduled in sequence. The paired experiment alternates candidate order within a warmed Node process and reports the median of baseline/candidate ratios. Wall timings exclude parsing, scene loading, recording, samples and process startup. A second timer surrounds the addon step. Phase timings add timers and counters to the Rust code, so use them for attribution and headroom estimates. The effective tick remains 2 ms and the main timing matrix uses one substep. The separate fidelity fixtures follow their existing clocks. Report measured error against both the current native defaults and the same-clock refinement. The high-iteration refinement can itself have integration or convergence error.

The individual profile logs, build metadata, repeated wall and native times and physical comparisons are stored with the report. Raw multi-megabyte traces can be regenerated from the workload and source hashes. Treat the SHA-256 checkpoint digest as an equality screen over packed sampled state. Report physical values in their units when the digest changes.
