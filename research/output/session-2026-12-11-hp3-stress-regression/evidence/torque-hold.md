# Torque-mode hold replay

We replayed the first low-torque hold with the same commands and the same generated scene for each solver. This hold starts at 2.606 s for HP3 and 1.002 s for reduced-pulley HP5. The commands come from the unified solver verification runs. The last second of each hold contains 500 samples. The table gives the largest angle range and the highest RMS speed among the torque-controlled shafts.

| Solver and control | HP3 angle range (°) | HP3 RMS speed (rad/s) | HP5r angle range (°) | HP5r RMS speed (rad/s) |
| --- | ---: | ---: | ---: | ---: |
| Before #196 (`2f337256`), 2 ms | 0.665191 | 0.361588 | 0.125963 | 0.251600 |
| After #196 (`a6d10e83`), 2 ms | 0.438176 | 0.296765 | 0.577047 | 0.333336 |
| After #196, 1,024 substeps during the hold | 0.000765 | 0.000013374 | — | — |
| After #196, zero dry friction, 2 ms | < 0.000001 | < 0.000001 | — | — |
| After #196, zero hysteresis, 2 ms | 0.627645 | 0.299606 | — | — |
| Before #196, implicit drag, 2 ms | 0.000955 | 0.000016696 | 0.000388 | 0.000006784 |
| Unified solver with implicit drag, 2 ms | 0.000954 | 0.000016678 | 0.000388 | 0.000006784 |

Both engines evaluated torque-mode drag at the starting shaft speed. At 2 ms the stored shaft speed can reverse and increase under friction alone. An isolated 5 × 10⁻⁵ kg·m² rotor starting at −0.001 rad/s changed to +0.3980419174 rad/s in one step with 0.008 N·m Coulomb friction and 0.012 N·m of added low-speed friction. The motor command, cable load and cogging were zero. For these friction coefficients the slope at zero is 20 N·m·s/rad. At 2 ms the explicit rotor update multiplies a small speed perturbation by roughly `1 − dt × 20 / I = −799` before other effects. The fixed-angle cable solve adds stiffness and damping to the motor step when the line is loaded. The factor above applies to a free rotor.

The prototype evaluated the same drag law at the end speed. It kept the electrical torque readback, cogging and cable load model. Solving across the interval between zero and the magnitude of the speed before friction preserves its sign and bounds its magnitude. The prototype passed the isolated passivity test and the loaded motor tests. Reducing the original step to 1.953 µs nearly removed the oscillation as well. With implicit drag in both solvers, the largest difference in mean HP3 shaft angle during the first hold was 0.0000092°.

The measured oscillation was numerical and was present before #196. Its amplitude decreased on HP3 with #196 and increased on HP5r, while calibration performance moved in the opposite direction. The drag prototype reduced oscillation and failed full calibration. In the full HP3 stress pilot, bootstrap took six sweeps. The run retained nine sweeps, rejected two subsequent sweeps for insufficient coupled motion and failed after the next attempt when restoration of the compliance probe's 8.03 N baseline left held shaft D 2.604° from target. The allowed drift was 1.5°. The run ended before applying calibration. The pilot patch is retained as experiment evidence.

## Reproduction on Linux

Use the benchmark scene generator from the repository root. The current scenes and the archived inputs agree after excluding comments.

```sh
export HOLD_DIR=$(mktemp -d)
.venv/bin/python - <<'PY'
import os
from pathlib import Path
from autocal.tools.benchmark_history import prepare_benchmark_scene

output = Path(os.environ['HOLD_DIR'])
prepare_benchmark_scene('hangprinter_3_hyst_stickslip', output / 'hp3')
prepare_benchmark_scene('hangprinter_5_pulley_reduced_hyst_stickslip', output / 'hp5r')
PY

build_hold_addon() {
  hold_revision=$1
  hold_variant=$2
  hold_tree="$HOLD_DIR/$hold_variant"
  mkdir -p "$hold_tree"
  git archive "$hold_revision" src/wasm/cable_solver | tar -xf - -C "$hold_tree"
  if [[ "$hold_variant" == *-implicit ]]; then
    (cd "$hold_tree" && git apply --include=src/wasm/cable_solver/src/engine.rs "$HOLD_PATCH")
  fi
  hold_crate="$hold_tree/src/wasm/cable_solver"
  cargo build --locked --release --manifest-path "$hold_crate/Cargo.toml"
  cc -std=c11 -O3 -fPIC -shared -I "$hold_crate/native/node-api" \
    "$hold_crate/native/node_bridge.c" "$hold_crate/target/release/libhp_sim5_cable_solver.a" \
    -ldl -lpthread -lm -o "$HOLD_DIR/$hold_variant.node"
}

HOLD_EVIDENCE="$PWD/research/output/session-2026-12-11-hp3-stress-regression/evidence"
HOLD_PATCH="$HOLD_EVIDENCE/implicit-drag.patch"
build_hold_addon 2f337256 before
build_hold_addon a6d10e83 after
build_hold_addon 2f337256 before-implicit
build_hold_addon d47d3d08 after-implicit

for hold_machine in hp3 hp5r; do
  for hold_variant in before after before-implicit after-implicit; do
    hold_extra=()
    if [[ "$hold_variant" == before* ]]; then hold_extra=(--legacy-iterations 20); fi
    node "$HOLD_EVIDENCE/replay_hold.mjs" --machine "$hold_machine" \
      --scene "$HOLD_DIR/$hold_machine/input-scene.usda" \
      --addon "$HOLD_DIR/$hold_variant.node" "${hold_extra[@]}"
  done
done

for hold_control in '--substeps 1024' '--zero-dry-friction' '--zero-hysteresis'; do
  read -ra hold_extra <<< "$hold_control"
  node "$HOLD_EVIDENCE/replay_hold.mjs" --machine hp3 \
    --scene "$HOLD_DIR/hp3/input-scene.usda" --addon "$HOLD_DIR/after.node" "${hold_extra[@]}"
done
```

To reproduce the rotor test, apply the entire [prototype patch](implicit-drag.patch) to a local checkout of `d47d3d08` and run `cargo test --locked --release --manifest-path src/wasm/cable_solver/Cargo.toml --test native_engine --test motor_load`. Apply only the test file changes to reproduce the failure without the drag change.
