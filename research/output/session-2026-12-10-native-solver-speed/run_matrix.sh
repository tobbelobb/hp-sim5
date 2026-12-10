#!/usr/bin/env bash
# Run from the repository root with sequential access to an otherwise idle CPU.
set -euo pipefail
session=research/output/session-2026-12-10-native-solver-speed
artifacts=${1:?supply artifact directory}
results=${2:?supply results directory}
mode=${3:-timing}
mkdir -p "$results"
run() {
  local machine=$1 workload=$2 variant=$3 name=$4
  shift 4
  local flags=()
  if [[ $workload == probe ]]; then flags+=(--probe); fi
  local target="$results/$name-$machine-$workload"
  node "$session/bench.mjs" --machine "$machine" --artifact "$artifacts/$variant.node" \
    --steps 4500 "${flags[@]}" "$@" > "$target.tmp" 2> "$target.log"
  mv "$target.tmp" "$target.json"
}

case "$mode" in
  timing)
    # Rotate ordering between repeats so any gradual host drift is shared.
    for rep in 1 2 3; do
      case $rep in
        1) order=(base adaptive direct coupled);;
        2) order=(adaptive direct coupled base);;
        3) order=(direct coupled base adaptive);;
      esac
      for machine in hp3 hp4 hp5; do
        for workload in logo probe; do
          for variant in "${order[@]}"; do
            run "$machine" "$workload" "$variant" "$variant-$rep"
          done
        done
      done
    done;;
  profile)
    for machine in hp3 hp4 hp5; do
      for workload in logo probe; do
        run "$machine" "$workload" profile profile
      done
    done;;
  choices)
    # Sample physical signals outside the timing boundary in these runs.
    for machine in hp3 hp4 hp5; do
      for workload in logo probe; do
        for variant in base adaptive direct coupled; do
          run "$machine" "$workload" "$variant" "samples-$variant" --sample
        done
        if [[ $workload == probe || $machine == hp4 ]]; then
          run "$machine" "$workload" base samples-half --sample --iterations "$([[ $workload == probe ]] && echo 10 || echo 5)"
        fi
        run "$machine" "$workload" base samples-64 --sample --iterations 64
      done
    done;;
  *) echo "Unknown matrix mode $mode" >&2; exit 2;;
esac
