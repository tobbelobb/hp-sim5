#!/usr/bin/env bash
set -euo pipefail
session=research/output/session-2026-12-10-native-solver-speed
artifacts=${1:?supply artifact directory}
results=${2:?supply results directory}
scratch=$(mktemp -d)
trap 'rm -r "$scratch"' EXIT
node "$session/fidelity.mjs" capture "$artifacts/base.node" "$scratch/base.json"
for tol in 0.0001 0.001; do
  export NEDO_QUIET_FORCE_N=$tol
  for v in adaptive-tuned tuned; do
    label="$v-$tol"
    node "$session/fidelity.mjs" capture "$artifacts/$v.node" "$scratch/$label.json" 2> "$results/fidelity-$label.log"
    node "$session/fidelity.mjs" compare "$scratch/base.json" "$scratch/$label.json" "$results/fidelity-$label.json"
    node "$session/bench.mjs" --machine hp4 --artifact "$artifacts/$v.node" --steps 4500 --probe --stress --sample \
      > "$results/stress-$label.json" 2> "$results/stress-$label.log"
  done
  node "$session/passive.mjs" "$artifacts/base.node" "$artifacts/adaptive-tuned.node" "$artifacts/tuned.node" \
    > "$results/passive-tuned-$tol.json" 2> "$results/passive-tuned-$tol.log"
done
for machine in hp3 hp5; do
  node "$session/paired.mjs" "$artifacts/base.node" "$artifacts/adaptive-tuned.node" --machine "$machine" \
    --tolerance 0.0001 --repeats 5 --probe > "$results/paired-adaptive-0.0001-$machine-probe.json" \
    2> "$results/paired-adaptive-0.0001-$machine-probe.log"
done
