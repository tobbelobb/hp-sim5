#!/usr/bin/env bash
# The tuning set is exploratory. The same workloads decided the thresholds.
set -euo pipefail
session=research/output/session-2026-12-10-native-solver-speed
artifacts=${1:?supply artifact directory}
results=${2:?supply results directory}
for tol in 0.0001 0.001 0.01; do
  export NEDO_QUIET_FORCE_N=$tol
  node "$session/pretension.mjs" "$artifacts/tuned.node" > "$results/pretension-tuned-$tol.json" 2> "$results/pretension-tuned-$tol.log"
  for machine in hp3 hp4 hp5; do
    for workload in logo probe; do
      if [[ $workload == logo && $machine != hp4 ]]; then continue; fi
      flags=()
      if [[ $workload == probe ]]; then flags+=(--probe); fi
      node "$session/bench.mjs" --machine "$machine" --artifact "$artifacts/tuned.node" --steps 4500 \
        "${flags[@]}" --sample > "$results/samples-tuned-$tol-$machine-$workload.json" 2> "$results/samples-tuned-$tol-$machine-$workload.log"
    done
  done
done
