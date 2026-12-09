"""Controlled model and adapter checks, plus a split-preserving DaRUS-5171 data check."""

import csv
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))

from autocal.flex import FlexModel, SpoolStack
from autocal.compliance import _probe_material_lengths
from autocal.pose_fit import dataset_spool_corrections, dataset_spool_force_summary


def load_forward_harness():
    path = ROOT / "forward-transform-dev/hangprinter-forward-transform/run_tests.py"
    spec = importlib.util.spec_from_file_location("audit_forward_harness", path)
    harness = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = harness
    spec.loader.exec_module(harness)
    return harness


def forward_bias():
    harness = load_forward_harness()
    samples = harness.load_samples("clean_baseline_HP5.jsonl")
    sample = samples[0]
    cfg = sample.config
    gears = cfg["spool_gear_teeth"] / cfg["motor_gear_teeth"]
    radius_mm = cfg["spool_r_in_origin"]
    radius_mm = np.broadcast_to(radius_mm, (len(sample.motor_deg),))
    reduction = np.asarray(cfg["mechanical_advantage"])
    degrees_per_mm = gears * reduction * 360 / (2 * math.pi * radius_mm)
    biased, = harness.add_bias([sample], [5.0] * len(sample.motor_deg))
    delta_deg = np.asarray(biased.motor_deg) - sample.motor_deg
    return {
        "requested_each_axis_mm": 5.0,
        "actual_motor_degrees_per_mm_at_origin": degrees_per_mm.tolist(),
        "injected_each_axis_deg": delta_deg.tolist(),
        "injected_approximately_mm_at_origin": (delta_deg / degrees_per_mm).tolist(),
    }


def autocal_force_station():
    model = FlexModel.from_m666({"S": 1000, "U": [2], "N": [2], "R": [50], "V": 1}, num_axes=1)
    trace = {
        "session_id": "test", "read_count": 2, "read": [0, 1],
        "angles_deg": [[0, -1000]], "forces_n": [[80, 80]], "mm_per_degree": [1.0],
    }
    dataset = {
        "num_anchors": 1, "config": {"mm_per_degree": [1.0]},
        "sweeps": [{"data_points": [{"spool_trace_session": "test", "spool_trace_reads": 2}]}],
        "spool_trace": [trace],
    }
    commanded = dataset_spool_corrections(dataset, model).item()
    trace["measured_forces_n"] = [[20, 20]]
    proximal = dataset_spool_corrections(dataset, model).item()
    summary = dataset_spool_force_summary(dataset)
    return {
        "true_direction_n_in_ideal_geometry": 80,
        "true_proximal_n": 20,
        "expected_deficit_mm": 1000 * (1 - 1 / (1 + 20 / 1000)),
        "commanded_direction_proxy_mm": commanded,
        "same_experiment_with_proximal_readings_in_measured_field_mm": proximal,
        "measured_input_rows_reported": summary["counts"]["measured"],
    }


def shared_native_limits():
    header = ROOT / "flex-compensation-dev/hangprinter-flex-compensation"
    source = r"""
#include <stdio.h>
#include "line_transforms.h"
#include "spool_history.h"
int main(void) {
    printf("%.12g %.12g\n", hp_total_span_extension(80, 0, 2, 2, .01),
           1 - hp_spool_one_minus_rho_strand(20, 50, .1, 0, 0));
    return 0;
}
"""
    with tempfile.TemporaryDirectory() as directory:
        binary = Path(directory) / "probe"
        subprocess.run(["cc", "-std=c99", "-I", str(header), "-x", "c", "-", "-lm", "-o", str(binary)],
                       input=source, text=True, check=True)
        span_mm, radial_ratio = map(float, subprocess.check_output([binary], text=True).split())
    absent_ea = FlexModel.from_m666({"U": [2], "N": [2], "structural_compliance": [0.01]}, num_axes=1)
    return {
        "shared_c_span_extension_l3_only_mm": span_mm,
        "shared_c_radial_only_rho": radial_ratio,
        "autocal_l3_only_model_absent": absent_ea is None,
    }


def force_length_identifiability():
    ea = 20_000.0
    compliance = 0.02
    lengths = np.array([1000.0, 2000.0, 3000.0])
    measured_mm_per_command_n = lengths / ea + compliance
    # Alternative rigid structure at identical EA. A different force realisation
    # at each pose produces exactly the same measured column.
    alternate_gain = measured_mm_per_command_n / (lengths / ea)
    fixed_lengths = np.column_stack((np.repeat(1000.0, 3), np.ones(3)))
    varied_lengths = np.column_stack((lengths, np.ones(3)))
    return {
        "path_compliance_mm_per_n": 0.1,
        "equivalent_axis_compliance_U_2_N_2_mm_per_n": 0.1 / (2**2 * 2),
        "design_rank_fixed_and_varied_lengths": [int(np.linalg.matrix_rank(design))
                                                for design in (fixed_lengths, varied_lengths)],
        "lengths_mm": lengths.tolist(),
        "plant_A_structural_mm_per_n": compliance,
        "plant_A_force_gain": [1.0] * len(lengths),
        "plant_B_structural_mm_per_n": 0.0,
        "plant_B_force_gain": alternate_gain.tolist(),
        "same_measured_mm_per_command_n": measured_mm_per_command_n.tolist(),
        "pure_rope_ea_bias_if_gain_is_0_73": 1 / 0.73 - 1,
    }


def two_histories():
    stationary = SpoolStack(rho_init=1.0)
    changed = SpoolStack(rho_init=1.0)
    changed.move(100.0, 1.0)
    changed.move(0.0, 0.9)
    return {
        "same_shaft_positions_mm": [stationary.length_mm, changed.length_mm],
        "rest_positions_mm": [stationary.material_mm, changed.material_mm],
        "rest_increment_after_equal_50_mm_payout": [
            stack.preview_rest(50.0, 1.0) - stack.material_mm for stack in (stationary, changed)
        ],
    }


def local_probe_baseline():
    model = FlexModel.from_m666({"S": 1000, "V": 1, "Z": [100]}, num_axes=1)
    positions = np.array([0.0, 100.0])
    probe_lengths, unknown = _probe_material_lengths(positions, np.array([80.0, 20.0]), 0, model)
    known = model.spool_rho_matrix(np.array([[100.0]])).item()
    stack = SpoolStack(rho_init=known)
    return {
        "same_measured_drum_delta_mm": 100.0,
        "probe_local_rest_delta_mm": probe_lengths[-1] - probe_lengths[0],
        "probe_marks_unknown_payout_mm": unknown[-1],
        "rest_delta_given_known_s6_mm": stack.preview_rest(100.0, 1.0),
    }


def read_fixture(filename):
    path = ROOT / "tests/fixtures/reference_data" / filename
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def darus_winding():
    training = read_fixture("darus5171_fdp_fc_map.csv")
    held = read_fixture("darus5171_stat_valid.csv")

    def design(rows, winding_key):
        return np.array([[1.0, float(row[winding_key]), float(row["f_unwind"])] for row in rows])

    def optical_ppm(rows):
        return np.array([1e6 * (float(row["lsv_ratio"]) - 1) for row in rows])

    result = {}
    for rope in sorted({row["rope"] for row in training}):
        fit_rows = [row for row in training if row["rope"] == rope]
        test_rows = [row for row in held if row["rope"] == rope]
        fit_design = design(fit_rows, "f_wind")
        test_design = design(test_rows, "f_s_nom")
        fit_response = optical_ppm(fit_rows)
        residuals = {}
        for label, cols in (("current_load_only", [0, 2]), ("current_and_winding_load", [0, 1, 2])):
            coef = np.linalg.lstsq(fit_design[:, cols], fit_response, rcond=None)[0]
            errors = test_design[:, cols] @ coef - optical_ppm(test_rows)
            residuals[label] = {
                "coefficients": coef.tolist(),
                "held_rmse_ppm_by_nominal_speed": {
                    str(speed): float(np.sqrt(np.mean(np.square([
                        err for err, row in zip(errors, test_rows)
                        if round(float(row["speed_test"])) == speed
                    ]))))
                    for speed in (2, 3)
                },
            }
        result[rope] = {"identification_rows": len(fit_rows), "held_rows": len(test_rows), **residuals}
    return result


if __name__ == "__main__":
    adapters = subprocess.check_output(["node", str(HERE / "probe_adapters.mjs")], text=True, cwd=ROOT)
    print(json.dumps({
        "adapters": json.loads(adapters),
        "autocal_force_station": autocal_force_station(),
        "shared_native_limits": shared_native_limits(),
        "two_histories": two_histories(),
        "local_probe_baseline": local_probe_baseline(),
        "force_length_identifiability": force_length_identifiability(),
        "forward_bias": forward_bias(),
        "darus5171_optical_payout": darus_winding(),
    }, indent=2))
