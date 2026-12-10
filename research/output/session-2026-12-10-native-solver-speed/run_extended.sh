#!/usr/bin/env bash
# Run after the main matrix using an isolated CPU session, from the repository root.
set -euo pipefail
session=research/output/session-2026-12-10-native-solver-speed
artifacts=${1:?supply artifact directory}
results=${2:?supply results directory}
for v in base direct adaptive coupled warm sor; do
  node "$session/pretension.mjs" "$artifacts/$v.node" > "$results/pretension-$v.json" 2> "$results/pretension-$v.log"
  node "$session/bench.mjs" --machine hp4 --artifact "$artifacts/$v.node" --steps 4500 \
    --probe --stress --sample > "$results/stress-$v.json" 2> "$results/stress-$v.log" ||
    mv "$results/stress-$v.json" "$results/stress-$v.failed"
done
for n in 5 64; do
  node "$session/pretension.mjs" "$artifacts/base.node" --iterations "$n" > "$results/pretension-$n.json"
done
for n in 40 64; do
  node "$session/bench.mjs" --machine hp4 --artifact "$artifacts/base.node" --steps 4500 \
    --probe --stress --sample --iterations "$n" > "$results/stress-$n.json" 2> "$results/stress-$n.log" ||
    mv "$results/stress-$n.json" "$results/stress-$n.failed"
done
for machine in hp3 hp4 hp5; do
  for v in warm sor; do
    for workload in logo probe; do
      if [[ $workload == logo && $machine != hp4 ]]; then continue; fi
      flags=()
      if [[ $workload == probe ]]; then flags+=(--probe); fi
      for rep in 1 2 3; do
        node "$session/bench.mjs" --machine "$machine" --artifact "$artifacts/$v.node" \
          --steps 4500 "${flags[@]}" > "$results/$v-$rep-$machine-$workload.json" 2> "$results/$v-$rep-$machine-$workload.log"
      done
      node "$session/bench.mjs" --machine "$machine" --artifact "$artifacts/$v.node" --steps 4500 \
        "${flags[@]}" --sample > "$results/samples-$v-$machine-$workload.json" 2> "$results/samples-$v-$machine-$workload.log"
    done
  done
done
