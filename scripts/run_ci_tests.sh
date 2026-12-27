#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export CARGO_BUILD_JOBS=2
# One worker per CPU, each with single-threaded linear algebra. loadfile keeps
# a file's module fixtures on one worker. PYTEST_WORKERS=0 runs serially.
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}" OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
PYTEST_PARALLEL=(-n "${PYTEST_WORKERS:-auto}" --dist loadfile)

case "$#:${1:-all}" in
  [01]:all|1:core|1:services) ;;
  *) echo "Usage: $0 [all|core|services]. For single files, use npx jest, node --test or pytest." >&2; exit 2 ;;
esac

if [[ "${1:-all}" != services ]]; then
  # Jest and the Python tests load the native engine.
  echo "== Native physics build =="
  (cd "$ROOT" && .venv/bin/python scripts/build_test_artifacts.py native)

  # Cheapest first, so ordinary mistakes fail within seconds.
  echo "== JS unit tests (jest) =="
  (cd "$ROOT" && npx jest)

  echo ""
  echo "== Python unit tests (autocal + T0 semantic invariants) =="
  (cd "$ROOT" && .venv/bin/python -m pytest "${PYTEST_PARALLEL[@]}" autocal/tests tests/python/test_semantic_invariants.py)

  echo "== HP4 production motion and settling =="
  (cd "$ROOT" && npm run test:physics)

  echo "== Native Rust smoke tests =="
  (cd "$ROOT" && cargo test --manifest-path src/wasm/cable_solver/Cargo.toml --locked)

  echo "== Rust source contract, JS parity and host integration =="
  # New files run by default. Every exclusion must name where it runs instead.
  benchmark_tests=()
  for file in "$ROOT"/tests/benchmark/*.test.mjs; do
    case "${file##*/}" in
      hp4_logo_stability.test.mjs|hp4_stability.test.mjs|hp4_pretension.test.mjs) ;; # npm run test:physics
      copacabana_circpath.test.mjs|copacabana_calibrated.test.mjs|hp5_print.test.mjs) ;; # Slow integration lane in nodejs.yml
      *) benchmark_tests+=("$file") ;;
    esac
  done
  (cd "$ROOT" && node --expose-gc --test "${benchmark_tests[@]}")
fi

if [[ "${1:-all}" != core ]]; then
  echo ""
  echo "== Catalogue print journeys through both firmwares and physics backends =="
  (cd "$ROOT" && npm run test:journey)

  echo "== Python research, service and integration tests =="
  (cd "$ROOT" && .venv/bin/python -m pytest "${PYTEST_PARALLEL[@]}" -rs tests/python research-program/tests)

  echo ""
  echo "== Firmware kinematics and batch output tests =="
  (cd "$ROOT" && npm run test:portable)
  (cd "$ROOT" && .venv/bin/python -m pytest -p no:cacheprovider klipper/test/klippy/test_winch.py klipper/test/klippy/test_serialqueue.py)
  (cd "$ROOT" && .venv/bin/python RRF/tests/test_flex_mode_position.py)

  run_with_retries() {
    local label="$1"
    local cmd="$2"
    local max_tries=3
    local attempt=1

    while true; do
      echo "$label (attempt $attempt/$max_tries)"
      if (cd "$ROOT" && eval "$cmd"); then
        return 0
      fi
      if [[ "$attempt" -ge "$max_tries" ]]; then
        return 1
      fi
      attempt=$((attempt + 1))
      echo "Retrying..."
    done
  }

  if [[ "${RUN_DETERMINISM_TESTS:-0}" == "1" ]]; then
    echo ""
    echo "== RRF determinism tests (retry up to 3 times) =="
    run_with_retries "draw_squares" "RRF/tests/run_draw_squares_determinism_test.sh"
    run_with_retries "logo" "RRF/tests/run_logo_determinism_test.sh"
    run_with_retries "logo_slideprinter" "RRF/tests/run_logo_slideprinter_determinism_test.sh"
  fi

  if [[ "${RUN_RRF_HTTP_ENDPOINT_TESTS:-1}" == "1" ]]; then
    echo ""
    echo "== RRF HTTP endpoint tests =="
    (cd "$ROOT" && tests/run_all_rrf_http_endpoint_tests.sh)
  fi
fi

if [[ "${1:-all}" != services && "${RUN_SIM_E2E:-0}" == "1" ]]; then
  echo ""
  echo "== hp-sim UI E2E tests (requires visible browser and human expert inspection) =="
  (cd "$ROOT" && node autocal/control/tests/e2e/collect_single_sweep.e2e.test.mjs --sim)
  (cd "$ROOT" && node autocal/control/tests/e2e/find_minimum_moving_force.e2e.test.mjs --sim)
  (cd "$ROOT" && node autocal/control/tests/e2e/find_edge_force.e2e.test.mjs --sim)
  (cd "$ROOT" && node autocal/control/tests/e2e/wait_for_stable_encoders.e2e.test.mjs --sim)
  (cd "$ROOT" && node autocal/control/tests/e2e/return_to_origin_one_at_a_time.e2e.test.mjs --sim)
  (cd "$ROOT" && node autocal/control/tests/e2e/return_to_origin_all_at_once.e2e.test.mjs --sim)
  (cd "$ROOT" && node autocal/control/tests/e2e/calibrate_encoder_noise.e2e.test.mjs --sim)
fi
