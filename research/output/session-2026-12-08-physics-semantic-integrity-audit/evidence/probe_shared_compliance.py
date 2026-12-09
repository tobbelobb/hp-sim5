"""Isolate approximation error from force bias in a fixed-EA synthetic span model."""

import json

import numpy as np


def extension_data(distances_mm, commanded_n, force_gain, axis_compliance):
    """Use ideal HP5r-style U and N with independently injected support compliance."""
    legs_per_path = np.array([2, 2, 2, 2, 4], dtype=float)
    paths_per_axis = np.array([2, 2, 2, 2, 4], dtype=float)
    ea_n, lead_mm = 20_000.0, 400.0
    rope_compliance = (distances_mm * legs_per_path + lead_mm) / (
        ea_n * legs_per_path**2 * paths_per_axis
    )
    extension = commanded_n * force_gain * (rope_compliance + axis_compliance)
    return extension, rope_compliance


def evaluate(axis_compliance, *, training_gain=1.0, held_out_gain=1.0):
    # Withhold the third distance and change force levels for the prediction check.
    load = np.array([[10, 14, 18, 22, 32], [18, 22, 26, 30, 44]], dtype=float)
    training, rope = extension_data(np.array([[1200.0], [2400.0]]), load, training_gain, axis_compliance)
    residual = training - load * rope
    shared = max(0.0, float(np.sum(load * residual) / np.sum(load**2)))
    per_axis = np.maximum(0.0, np.sum(load * residual, axis=0) / np.sum(load**2, axis=0))

    held_out_load = np.array([[24, 20, 16, 12, 38]], dtype=float)
    truth, rope = extension_data(np.array([[3600.0]]), held_out_load, held_out_gain, axis_compliance)
    result = {"injected_axis_mm_per_n": axis_compliance.tolist(),
              "training_force_gain": training_gain, "held_out_force_gain": held_out_gain,
              "fitted_shared_mm_per_n": round(shared, 6), "held_out_extension_error_mm": {}}
    for model, coefficient in (("rope_only", 0), ("shared", shared), ("per_axis", per_axis)):
        error = held_out_load * (rope + coefficient) - truth
        result["held_out_extension_error_mm"][model] = {
            "rms": round(float(np.sqrt(np.mean(error**2))), 6),
            "max_abs": round(float(np.max(np.abs(error))), 6),
        }
    return result


if __name__ == "__main__":
    print(json.dumps({
        "same_support_compliance": evaluate(np.full(5, 0.03)),
        "different_support_compliance": evaluate(np.array([0.026, 0.030, 0.034, 0.028, 0.042])),
        "rigid_supports_with_force_bias": evaluate(np.zeros(5), training_gain=1.18, held_out_gain=0.90),
    }, indent=2))
