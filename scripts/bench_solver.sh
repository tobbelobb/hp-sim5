#!/usr/bin/env bash
# Reproducible end-to-end comparison of two native physics artifacts on HP3/HP4/HP5, via the headless Node harness.
#   interactive: recorded logo command stream, layering on
#   autocal:     first 30k steps of a real autocalibration event trace,
#                closed-loop motors, layering off (as autocalibration runs)
# Usage: scripts/bench_solver.sh OUTDIR BASELINE.node CANDIDATE.node [REPEATS]
# Set LEGACY_BASELINE=1 when BASELINE.node was built before PR #196. Those binaries read a solver
# iteration count from each cable path record; the baseline then gets the counts the old
# configuration used (logo: HP4 10, HP3 and HP5 1; autocal: 20). Current binaries ignore it.
# Inputs (command streams, event traces) live under output/experiments/nedo (see
# research/output/<session>/ for how they are produced).
set -euo pipefail
out=$1; base=$2; cand=$3; repeats=${4:-3}
data=output/experiments/nedo
mkdir -p "$out"
legacy_iterations() { # machine kind
  if [ "$2" = autocal ]; then echo 20; elif [ "$1" = hp4 ]; then echo 10; else echo 1; fi
}
run() { # name machine kind artifact extra...
  local name=$1 machine=$2 kind=$3 art=$4; shift 4
  local common=(--machine "$machine" --native-addon "$art" --steps 30000 --repeats "$repeats" --warmup 5000 --output "$out/$name.json")
  if [ "$kind" = interactive ]; then
    node scripts/profile_headless.mjs "${common[@]}" --commands "$data/${machine}_logo.json" "$@" >/dev/null
  else
    node scripts/profile_headless.mjs "${common[@]}" --events "$data/events/${machine}_autocal_nolayer.jsonl" \
      --closed-loop --layering off "$@" >/dev/null
  fi
  node -e 'const r=JSON.parse(require("fs").readFileSync(process.argv[1]));console.log(process.argv[2], (r.medianPhysicsMs/r.contract.steps*1000).toFixed(2), "us/step")' "$out/$name.json" "$name"
}
for m in hp3 hp4 hp5; do
  for kind in interactive autocal; do
    legacy=()
    if [ "${LEGACY_BASELINE:-0}" = 1 ]; then legacy=(--legacy-solver-iterations "$(legacy_iterations "$m" "$kind")"); fi
    run "${m}_${kind}_baseline" "$m" "$kind" "$base" "${legacy[@]}"
    run "${m}_${kind}_candidate" "$m" "$kind" "$cand"
  done
done
