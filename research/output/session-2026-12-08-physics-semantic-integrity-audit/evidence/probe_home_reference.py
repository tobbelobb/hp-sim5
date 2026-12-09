"""Check home-reference routing and algebra without running a simulation."""

import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from autocal.flex import FlexModel
from autocal.pose_fit import _home_strain, dataset_stretch
from autocal.stretch_varpro import compliance_basis_components, project_pose_orthogonal


def synthetic_dataset(machine, reeving, *, profiled=True, home_force=None):
    n = len(reeving)
    m666 = {"S": 1000, "U": reeving, "Y": [200] * n}
    if home_force is not None:
        m666["T"] = [home_force] * n
    return {
        "machine_type": machine, "dimensions": 3, "num_anchors": n,
        "config": {"m666_before_data_collection": m666},
        "sweeps": [{
            "sensor_anchor": 1,
            "metadata": {"sensor_force_profile": profiled, "strand_tension_n": 2.0},
            "data_points": [{"sensor_force_n": 6.0}],
        }],
    }


def path_selection(dataset):
    stretch = dataset_stretch(dataset)
    legacy_eligible = _home_strain(dataset) is not None
    return {
        "per_point": stretch is not None,
        "legacy_eligible_if_offsets_admitted": legacy_eligible and stretch is None,
        "configured_home_term": stretch is not None and stretch["model"].has_home_tension,
    }


def one_axis():
    home_distance, distance = 1000.0, 1100.0
    home_force, current_force, ea = 10.0, 20.0, 1000.0
    # Nominal transform at U=N=1 with no guy, structure, wind correction, or slack.
    rest_delta = distance - home_distance + (home_force * home_distance - current_force * distance) / ea

    def invert(rope_ea, configured_home, absolute, force):
        model = FlexModel.from_m666({"S": rope_ea, "T": [configured_home]}, num_axes=1)
        return model.corrected_distance_mm(np.array([absolute]), np.array([force]), axis=0,
                                           home_distance_mm=home_distance).item()

    readings = {
        "rest_delta_mm": rest_delta,
        "correct_home_load_mm": invert(ea, home_force, home_distance + rest_delta, current_force),
        "zero_home_load_assumption_mm": invert(ea, 0, home_distance + rest_delta, current_force),
        "separate_positive_3_mm_intercept_mm": invert(ea, home_force, home_distance + rest_delta + 3, current_force),
        "matched_loaded_home_mm_at_500_1000_2000_N_EA": [
            invert(candidate, home_force, home_distance, home_force) for candidate in (500, 1000, 2000)
        ],
    }
    assert np.isclose(readings["correct_home_load_mm"], distance)
    assert np.allclose(readings["matched_loaded_home_mm_at_500_1000_2000_N_EA"], home_distance)
    return readings


def projected_home_derivative():
    measured = np.ones((1, 4), dtype=bool)
    directions = np.array([[[1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1]]]) / np.sqrt(3)
    at_home = np.full((1, 4), 1000.0)
    force = np.full((1, 4), 10.0)
    nominal = FlexModel.from_m666({"S": 1000, "T": [10] * 4}, num_axes=4)
    epsilon = 0.001

    def corrected(compliance_scale):
        model = nominal.with_spring_k_multiplier(1 / compliance_scale)
        return model.corrected_distance_matrix(at_home, force, home_distance_mm=at_home[0])

    finite_difference = (corrected(1 + epsilon) - corrected(1 - epsilon)) / (2 * epsilon)
    basis = {"ma": [1] * 4, "guy": [0] * 4, "strands": [1] * 4, "ea_cfg": 1000}
    rope_only = compliance_basis_components(at_home, basis)[0]
    current_only = project_pose_orthogonal(directions, measured, (rope_only * force)[:, :, None])
    assert np.allclose(finite_difference, 0)
    return {"finite_difference_mm_per_unit_k": np.round(finite_difference.ravel(), 9).tolist(),
            "projected_current_only_column_mm_per_unit_k": current_only.ravel().tolist()}


if __name__ == "__main__":
    hp3 = synthetic_dataset("hangprinter_3", [1] * 4)
    hp3_loaded = synthetic_dataset("hangprinter_3", [1] * 4, home_force=10.0)
    hp5 = synthetic_dataset("hangprinter_5", [1] * 5)
    hp5r = synthetic_dataset("hangprinter_5_pulley_reduced", [2, 2, 2, 2, 4])
    hp5r_unprofiled = synthetic_dataset("hangprinter_5_pulley_reduced", [2, 2, 2, 2, 4], profiled=False)
    cases = {"hp3_legacy": hp3, "hp3_with_loaded_home": hp3_loaded, "hp5_profiled": hp5,
             "hp5r_profiled": hp5r, "hp5r_unprofiled_without_other_gates": hp5r_unprofiled}
    print(json.dumps({"routing": {name: path_selection(case) for name, case in cases.items()},
                      "independent_reference": one_axis(),
                      "loaded_home_varpro": projected_home_derivative()}, indent=2))
