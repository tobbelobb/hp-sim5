#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

firmware_tests=()
case "${1:-}" in
  "") ;;
  --firmware) firmware_tests+=(tests/python/test_rrf_sheave_numeric.py
                               tests/python/test_rrf_spool_history.py
                               tests/python/test_swivel_pulleys.py::test_motor_commands_and_pose
                               tests/python/test_swivel_pulleys.py::test_cross_layer_s5_s6_multi_reversal_trajectory
                               tests/python/test_swivel_pulleys.py::test_cross_layer_l1_l3_s4_parity
                               tests/python/test_swivel_pulleys.py::test_rrf_against_plane_a_controller_targets) ;;
  *) echo "Usage: npm run test:kinematics -- [--firmware]" >&2; exit 2 ;;
esac

CARGO_BUILD_JOBS=2 node --test --test-name-pattern='preserves structural preload|keeps an HP3 routed' \
  tests/benchmark/native_physics_engine.test.mjs
node_modules/.bin/jest --runInBand tests/js/usd/cableSceneBaker.test.js tests/js/rrf/forceObservation.test.js \
  autocal/control/tests/primitives/spool_trace.test.mjs
cargo test --locked --jobs 2 --manifest-path src/wasm/cable_solver/Cargo.toml \
  --test darus4614_copacabana --test sheave_friction --test spool_physics --test semantic_invariants -- --test-threads=1
.venv/bin/python -m pytest -q -o addopts= tests/python/test_line_transforms.py \
  tests/python/test_comparison_ranges.py \
  tests/python/test_kinematics_contract.py \
  tests/python/test_semantic_invariants.py \
  tests/python/test_kinematics_distribution.py \
  tests/python/test_kinematics_bindings.py \
  tests/python/test_calibration_controllers.py \
  tests/python/test_homing_core.py \
  tests/python/test_swivel_pulleys.py::test_klipper_fixed_sheave_state_and_autocal_range_inverse \
  tests/python/test_swivel_pulleys.py::test_klipper_sheave_wrappers_are_read_only \
  tests/python/test_swivel_pulleys.py::test_klipper_reference_payouts \
  tests/python/test_swivel_pulleys.py::test_reference_payouts_against_independent_wrap_solver \
  tests/python/test_swivel_pulleys.py::test_klipper_against_plane_a_controller_targets \
  tests/python/test_swivel_pulleys.py::test_autocal_drum_storage_replays_prewound_and_new_material \
  autocal/tests/test_flex.py::test_calibrated_storage_uses_intrinsic_ea_and_preserves_compatibility \
  autocal/tests/test_flex.py::test_one_click_rrf_compensation_preserves_selected_solver_and_checks_writes \
  autocal/tests/test_flex.py::test_spool_trace_corrections_require_a_force_station \
  autocal/tests/test_flex.py::test_spool_rho_uses_intrinsic_rope_stiffness_not_effective_multiplier_or_structural_compliance \
  autocal/tests/test_compliance.py::test_compliance_separates_intrinsic_rope_stiffness_from_structural_compliance \
  autocal/tests/test_compliance.py::test_m666_from_plan_exports_only_identified_material_settings \
  autocal/tests/test_observation_boundary.py::test_production_autocal_cannot_import_research_instrumentation \
  autocal/tests/test_observation_boundary.py::test_production_autocal_cannot_access_simulator_or_ground_truth_fields \
  autocal/tests/test_pose_fit.py::test_winding_replays_each_force_at_its_station \
  autocal/tests/test_pose_fit.py::test_untyped_legacy_readings_are_not_replayed \
  autocal/tests/test_pose_fit.py::test_direction_and_proximal_inputs_vary_independently \
  autocal/tests/test_pose_fit.py::test_nominal_estimate_stays_a_proxy_next_to_an_observed_mover_force \
  autocal/tests/test_pose_fit.py::test_force_readings_must_carry_their_provenance \
  autocal/tests/test_pose_fit.py::test_unreported_commands_stay_identifiable_as_assumptions \
  autocal/tests/test_pose_fit.py::test_rejection_keeps_the_provenance_of_the_accepted_setpoint \
  autocal/tests/test_pose_fit.py::test_reading_on_the_trace_clock_must_accompany_its_read \
  autocal/tests/test_pose_fit.py::test_aligned_and_unaligned_readings_are_labelled \
  autocal/tests/test_pose_fit.py::test_negative_force_readings_are_rejected \
  autocal/tests/test_workspace.py::test_merge_rejects_inconsistent_force_snapshots \
  "${firmware_tests[@]}"
