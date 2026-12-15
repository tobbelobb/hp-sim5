"""Compare firmware anchor coordinates."""

import math
import re

from autocal.anchor_format import RRF_ANCHOR_LETTERS, m669_anchor_labels


def parse_anchor_coordinates(text):
    """Extract firmware XYZ coordinates in motor order from an M669 reply or command."""
    anchors = {}
    for name in RRF_ANCHOR_LETTERS:
        match = re.search(rf'\b{name}\s*:?\s*([-+\d.eE]+)[,:]\s*([-+\d.eE]+)[,:]\s*([-+\d.eE]+)', text)
        if match:
            anchors[name] = [float(v) for v in match.groups()]
    return anchors


def anchor_errors(initial, final):
    truth, fitted = parse_anchor_coordinates(initial), parse_anchor_coordinates(final)
    if len(truth) < 3 or list(truth) != m669_anchor_labels(len(truth)) or truth.keys() != fitted.keys():
        raise ValueError("missing anchor: initial and final firmware must contain the same complete anchor set")
    names = list(truth)
    truth, fitted = list(truth.values()), list(fitted.values())
    diff = [[v - t for v, t in zip(a, b)] for a, b in zip(fitted, truth)]
    shift = [sum(row[i] for row in diff) / len(diff) for i in range(3)]
    aligned = [[v - shift[i] for i, v in enumerate(row)] for row in diff]
    return {'names': names, 'reference_mm': truth, 'fitted_mm': fitted, 'error_mm': diff,
            'mean_translation_mm': shift, 'aligned_error_mm': aligned,
            'anchor_distance_mm': [math.sqrt(sum(v * v for v in row)) for row in diff],
            'aligned_anchor_distance_mm': [math.sqrt(sum(v * v for v in row)) for row in aligned],
            'max_abs_coordinate_mm': max(abs(v) for row in diff for v in row),
            'max_aligned_abs_coordinate_mm': max(abs(v) for row in aligned for v in row)}
