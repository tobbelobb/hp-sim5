#!/usr/bin/env bash
# Reproducible end-to-end comparison of Gauss-Seidel sweeps (baseline artifact) against
# the coupled solve (candidate artifact) on HP3/HP4/HP5, via the headless Node harness.
#   interactive: recorded logo command stream, catalog solver iterations, layering on
#   autocal:     first 60k steps of a real autocalibration event trace, 20 iterations,
#                closed-loop motors, layering off (as autocalibration runs)
# Usage: scripts/bench_coupled_solve.sh OUTDIR BASELINE.node CANDIDATE.node [REPEATS]
# Inputs (command streams, event traces) live under output/experiments/nedo (see
# research/output/<session>/ for how they are produced).
set -euo pipefail
out=$1; base=$2; cand=$3; repeats=${4:-3}
data=output/experiments/nedo
mkdir -p "$out"
run() { # name machine kind artifact extra...
  local name=$1 machine=$2 kind=$3 art=$4; shift 4
  local common=(--machine "$machine" --native-addon "$art" --steps 30000 --repeats "$repeats" --warmup 5000 --output "$out/$name.json")
  if [ "$kind" = interactive ]; then
    node scripts/profile_headless.mjs "${common[@]}" --commands "$data/${machine}_logo.json" "$@" >/dev/null
  else
    node scripts/profile_headless.mjs "${common[@]}" --events "$data/events/${machine}_autocal_nolayer.jsonl" \
      --closed-loop --layering off --solver-iterations 20 "$@" >/dev/null
  fi
  node -e "const r=require('./$out/$name.json');console.log('$name',(r.medianPhysicsMs/30000*1000).toFixed(1),'us/step')"
}
for round in 1 2; do
  for m in hp3 hp4 hp5; do
    for kind in interactive autocal; do
      run "${m}_${kind}_baseline_r$round" "$m" "$kind" "$base"
      run "${m}_${kind}_gs_r$round" "$m" "$kind" "$cand"
      run "${m}_${kind}_coupled_r$round" "$m" "$kind" "$cand" --coupled-solve 1e-7
    done
  done
done
