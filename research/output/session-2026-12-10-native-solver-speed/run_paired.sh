#!/usr/bin/env bash
set -euo pipefail
session=research/output/session-2026-12-10-native-solver-speed
artifacts=${1:?supply artifact directory}
results=${2:?supply results directory}
for machine in hp3 hp4 hp5; do
  for workload in logo probe; do
    if [[ $workload == logo && $machine != hp4 ]]; then continue; fi
    flags=()
    if [[ $workload == probe ]]; then flags+=(--probe); fi
    for v in coupled tuned; do
      node "$session/paired.mjs" "$artifacts/base.node" "$artifacts/$v.node" --machine "$machine" \
        --tolerance 0.001 --repeats 5 "${flags[@]}" > "$results/paired-$v-$machine-$workload.json" \
        2> "$results/paired-$v-$machine-$workload.log"
    done
  done
done
# Same source and solver iteration count in both artifacts. The stock
# one-sweep workload controls for VM noise and PGO effects in the outer tick.
node "$session/paired.mjs" "$artifacts/base.node" "$artifacts/direct.node" --machine hp3 --repeats 5 \
  > "$results/paired-direct-hp3-logo.json" 2> "$results/paired-direct-hp3-logo.log"
