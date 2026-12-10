#!/usr/bin/env bash
# Reproduces the "heavy effector" anomaly of the coupled-solve investigation from a clean checkout.
#
# What it does
#   1. derives hp3_heavy.usda from public/usd_scenes/hp3.usda by multiplying the three attachment
#      masses (0.027 kg each) by 100 (the only change), and the soft/stiff/light variants used in the
#      shadow evaluation (cable stiffness /100 and x100, attachment mass /10),
#   2. schedules the HP3 logo job with the production firmware players, records the exact inputs of
#      30000 physics steps (20 solver iterations, line layering on, open-loop motors) with the
#      default Gauss-Seidel native build of THIS revision,
#   3. replays them natively and, for chosen steps, steps forks of the same pre-step state with the
#      converged Gauss-Seidel reference (it:500), production at 20 iterations (it:20) and the coupled
#      solve (cp:1e-7 strict contract) and an 'unrestricted' coupled variant (cp:1e-7:3:1e9:1e9:lenient: torque-margin,
#      linearization and slack gates disabled, i.e. the first design of this investigation), printing motor torque/slip, per-row discrete-equation
#      violations and the solver report.
#
# Usage: research/output/<session>/evidence/reproduce_heavy_effector.sh [OUTDIR]   (needs: npm ci,
#        npm run build:native, cargo; ~5 min on one core). Everything is derived from tracked files.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
out=${1:-output/experiments/nedo/repro}
mkdir -p "$out"
addon=src/wasm/cable_solver/target/native/physics.node
[ -f "$addon" ] || npm run build:native
scene=public/usd_scenes/hp3.usda

variant() { # name mass_from mass_to stiffness_to
  sed -e "s/physics:mass = 0.027\$/physics:mass = $2/" \
      -e "s/cablePath:stiffnessPerUnitLength = 20000.0\$/cablePath:stiffnessPerUnitLength = $3/" "$scene" > "$out/hp3_$1.usda"
}
variant heavy 2.7 20000.0
variant light 0.0027 20000.0
variant soft 0.027 200.0
variant stiff 0.027 2000000.0
# the heavy scene must differ from hp3.usda in exactly the three masses
test "$(diff "$scene" "$out/hp3_heavy.usda" | grep -c '^>')" = 3

[ -f "$out/hp3_logo.json" ] || node scripts/headless_commands.mjs public/RRF_CAN_commands/Hangprinter_logo6_hp3_w_line_layers.can \
  "$out/hp3_logo.json" .002 RRF/run/vsd/sys/config_hp3_w_line_layers.g
for v in heavy light soft stiff; do
  [ -f "$out/hp3_${v}_it20.hpr" ] || node scripts/record_engine_replay.mjs --machine hp3 --scene "$out/hp3_$v.usda" --layering on \
    --commands "$out/hp3_logo.json" --steps 30000 --iterations 20 --native-addon "$addon" --output "$out/hp3_${v}_it20.hpr" | tail -1
done

bench() { (cd src/wasm/cable_solver && cargo run --release --quiet --example replay_bench -- "$@"); }
rec=$(realpath "$out")/hp3_heavy_it20.hpr

echo "== acceptance and accuracy against converged Gauss-Seidel, every 20th step, per scene =="
for v in heavy light soft stiff; do
  echo "-- hp3_$v"; bench "$(realpath "$out")/hp3_${v}_it20.hpr" --shadow it:500,it:20,cp:1e-7 --every 20 --steps 30000 | tail -40
done > "$out/shadow_summary.txt"
cat "$out/shadow_summary.txt"

echo "== step 14910, heavy: reference slips the spool (motor torque-limit yield), the unconstrained Newton solution does not =="
HP_SHADOW_DUMP=14910 bench "$rec" --shadow it:500,it:20,cp:1e-7,cp:1e-7:3:1e9:1e9:lenient --every 10 --skip 14900 --steps 14920 | grep -E "dump step|spool|solve report"
echo "== step 2400, heavy: same taut set, both satisfy the row equations, final states differ by ~0.3 N =="
HP_SHADOW_DUMP=2400 bench "$rec" --shadow it:500,it:20,cp:1e-7,cp:1e-7:3:1e9:1e9:lenient --every 10 --skip 2390 --steps 2410 | grep -E "dump step|spool|solve report|audit row"
