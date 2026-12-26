"""Vectorised host interface to the portable spool-history implementation."""

import numpy as np

from ._native import ffi, library


def replay(lengths_mm, rho, rho_init, row_ends, *, unknown_start: bool = False):
    """Replay (row, axis) encoder lengths and material per unit of drum arc.

    Return encoder length, material length and cumulative payout from unknown
    history at each exclusive row end. Force stations and the law that produces
    rho are inputs to this boundary and stay with the estimator.
    """
    lengths = np.require(lengths_mm, dtype=np.float64, requirements=["A", "C"])
    density = np.require(rho, dtype=np.float64, requirements=["A", "C"])
    initial = np.require(rho_init, dtype=np.float64, requirements=["A", "C"])
    ends = np.asarray(row_ends)
    if lengths.ndim != 2 or density.shape != lengths.shape:
        raise ValueError("Expected matching (row, axis) length and rho matrices")
    rows, axes = lengths.shape
    if initial.shape != (axes,):
        raise ValueError(f"Expected {axes} initial winding ratios")
    if ends.ndim != 1 or (ends.size and (ends.dtype.kind not in "iu" or ends.min() < 0 or ends.max() > rows)):
        raise ValueError(f"Expected a vector of integer row ends in [0, {rows}]")
    outputs = tuple(np.zeros((len(ends), axes)) for _ in range(3))
    if not lengths.size or not ends.size:
        return outputs

    order = np.require(np.argsort(ends, kind="stable"), dtype=np.uintp, requirements=["A", "C"])
    ends = np.require(ends, dtype=np.uintp, requirements=["A", "C"])
    error_row = ffi.new("size_t *")
    error_axis = ffi.new("size_t *")
    status = library().hp_host_replay(
        rows, axes, len(ends),
        *(ffi.from_buffer("const double[]", value) for value in (lengths, density, initial)),
        ffi.from_buffer("const size_t[]", ends), ffi.from_buffer("const size_t[]", order),
        int(unknown_start), *(ffi.from_buffer("double[]", value) for value in outputs),
        error_row, error_axis)
    if status == -2:
        raise MemoryError("Could not allocate winding history")
    if status == 1:
        row, axis = error_row[0], error_axis[0]
        prior = lengths[:row, axis]
        known = prior[np.isfinite(prior)]
        delta = lengths[row, axis] - (known[-1] if len(known) else 0.)
        raise ValueError(
            f"Missing/non-finite spool tension on winding row {row}, "
            f"axis {axis} (d_enc={delta:.6f} mm); cannot synthesize 0 N drum storage."
        )
    if status:
        raise ValueError(f"Invalid spool replay at row {error_row[0]}, axis {error_axis[0]}")
    return outputs
