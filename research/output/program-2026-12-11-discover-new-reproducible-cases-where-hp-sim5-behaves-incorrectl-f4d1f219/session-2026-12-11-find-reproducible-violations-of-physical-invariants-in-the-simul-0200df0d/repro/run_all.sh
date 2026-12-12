#!/usr/bin/env bash
# Builds the probe crate against the unmodified repository solver and runs every reproducer and
# negative check. Logs go to ../evidence/. Total runtime ~1 min after a ~10 s build.
set -u
here="$(cd "$(dirname "$0")" && pwd)"
ev="$here/../evidence"; mkdir -p "$ev"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-/tmp/hp-sim5-failhunt-target}" CARGO_BUILD_JOBS=2
cargo build --release --manifest-path "$here/rust/Cargo.toml" 2>&1 | tail -1
B="$CARGO_TARGET_DIR/release"
run() { local name=$1; shift; echo "== $name"; "$@" 2>&1 | tee "$ev/$name.log"; echo "exit ${PIPESTATUS[0]}" | tee -a "$ev/$name.log"; }
# Findings (exit 1 while the defect is present)
run finding1_dense_limit_cliff "$B/repro_dense_limit_cliff"
run finding2_static_tension_bias "$B/repro_static_tension_bias"
# Negative results (PASS expected)
run neg_vhang_mirror "$B/vhang"
run neg_normal_flip "$B/normal_flip"
run neg_wrap_energy bash -c "$B/wrap_energy 3; $B/wrap_energy -3 1e6 0.002; $B/wrap_energy 3 1e6 0.001 4 0.1 0.2"
run neg_peg_pendulum bash -c "$B/peg_pendulum; $B/peg_pendulum 0.03 -0.5 0.02 2e4 0.002 6 1"
run neg_hysteresis_energy bash -c "for t in 0 0.01 0.1 1; do $B/hyst_energy 0.35 \$t; done"
run neg_dense_path_scan bash -c "for N in 4 16 64; do for ea in 2e4 2e6 2e8 2e10; do for m in 0.001 0.1 10 1000; do $B/parallel \$N \$ea 5 \$m 0.002 200; done; done; done | grep -c 'err=None'"
"$B/parity_dump" > "$ev/parity_scenes.json"
run neg_native_wasm_parity node "$here/parity_wasm.mjs" "$ev/parity_scenes.json" "$here/../../../../../public/wasm/cable_solver.wasm"
