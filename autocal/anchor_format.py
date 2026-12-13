"""Anchor matrices as plain text and as M669 G-code."""
from __future__ import annotations

from typing import Dict, List, Union

import numpy as np

from autocal.sweep_types import MachineType

# M669 parameter letter for each anchor in motor order. Mirrors ANCHOR_CHARS in RRF's
# HangprinterKinematics.h; K, N, P, R, V, S and T are other M669 parameters.
RRF_ANCHOR_LETTERS = "ABCDIJLO"


def m669_anchor_labels(num_anchors: int) -> list[str]:
    """Return RRF's M669 letters for the first ``num_anchors`` anchors."""
    num_anchors = int(num_anchors)
    if not 0 <= num_anchors <= len(RRF_ANCHOR_LETTERS):
        raise ValueError(f"RRF supports at most {len(RRF_ANCHOR_LETTERS)} anchors, got {num_anchors}")
    return list(RRF_ANCHOR_LETTERS[:num_anchors])


def format_anchor_matrix_plain(anchors: np.ndarray, *, decimals: int = 2) -> str:
    """Render anchors as nested lists with fixed decimal precision."""
    anchors_arr = np.asarray(anchors, dtype=float)
    if anchors_arr.ndim != 2:
        raise ValueError("Anchors must be a 2D matrix for plain formatting")
    rows = []
    for anchor in anchors_arr:
        coords = ", ".join(f"{float(value):.{int(decimals)}f}" for value in anchor)
        rows.append(f"[{coords}]")
    return "[" + ", ".join(rows) + "]"


def format_anchors_gcode(anchors: np.ndarray, machine_type: Union[str, MachineType]) -> str:
    """Render anchors as a G-code M669 string."""
    machine_type_str = machine_type.value if isinstance(machine_type, MachineType) else str(machine_type)
    plain_anchors = format_anchor_matrix_plain(anchors)

    if machine_type_str in ("hangprinter_3", "hangprinter_4", "hangprinter_5", "hangprinter_5_pulley_reduced"):
        parts = []
        for label, anchor in zip(m669_anchor_labels(len(anchors)), anchors):
            if anchor.shape[0] < 3:
                raise ValueError("Hangprinter anchors must be 3D for G-code formatting")
            parts.append(f"{label}{anchor[0]:.2f}:{anchor[1]:.2f}:{anchor[2]:.2f}")
        return "M669 " + " ".join(parts)

    if machine_type_str == "slideprinter":
        return f"; Anchors: {plain_anchors}"

    return f"; Anchors ({machine_type_str}): {plain_anchors}"


def _anchor_norms(anchors: np.ndarray) -> List[float]:
    anchors = np.asarray(anchors, dtype=float)
    if anchors.ndim != 2:
        return []
    return [float(v) for v in np.linalg.norm(anchors, axis=1).tolist()]


def _pairwise_anchor_distances(anchors: np.ndarray) -> Dict[str, float]:
    anchors = np.asarray(anchors, dtype=float)
    if anchors.ndim != 2:
        return {}
    n = int(anchors.shape[0])
    out: Dict[str, float] = {}
    for i in range(n):
        for j in range(i + 1, n):
            out[f"d{i}{j}"] = float(np.linalg.norm(anchors[i] - anchors[j]))
    return out


def _format_anchor_stats(anchors: np.ndarray) -> str:
    norms = _anchor_norms(anchors)
    pairwise = _pairwise_anchor_distances(anchors)
    norms_str = ", ".join(f"{v:.3f}" for v in norms) if norms else "n/a"
    pair_str = ", ".join(f"{k}={v:.3f}" for k, v in sorted(pairwise.items())) if pairwise else "n/a"
    return f"origin_norms=[{norms_str}] pairwise=[{pair_str}]"
