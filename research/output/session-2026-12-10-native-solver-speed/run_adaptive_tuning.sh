#!/usr/bin/env bash
set -euo pipefail
session=research/output/session-2026-12-10-native-solver-speed
artifacts=${1:?supply artifact directory}
results=${2:?supply results directory}
for tol in 0.0001 0.001 0.01; do
  export NEDO_QUIET_FORCE_N=$tol
  node "$session/pretension.mjs" "$artifacts/adaptive-tuned.node" > "$results/pretension-adaptive-tuned-$tol.json" \
    2> "$results/pretension-adaptive-tuned-$tol.log"
  for machine in hp3 hp4 hp5; do
    node "$session/bench.mjs" --machine "$machine" --artifact "$artifacts/adaptive-tuned.node" --steps 4500 \
      --probe --sample > "$results/samples-adaptive-tuned-$tol-$machine-probe.json" \
      2> "$results/samples-adaptive-tuned-$tol-$machine-probe.log"
  done
done
for machine in hp3 hp4 hp5; do
  node "$session/paired.mjs" "$artifacts/base.node" "$artifacts/adaptive-tuned.node" --machine "$machine" \
    --tolerance 0.001 --repeats 5 --probe > "$results/paired-adaptive-tuned-$machine-probe.json" \
    2> "$results/paired-adaptive-tuned-$machine-probe.log"
done
