"""M669 anchor letters must match the ones RRF reads."""
import re
from pathlib import Path

import numpy as np
import pytest

from autocal._autocal_common import _format_m669_command, _m669_from_plan
from autocal.anchor_format import RRF_ANCHOR_LETTERS, format_anchors_gcode, m669_anchor_labels

ROOT = Path(__file__).resolve().parents[2]
HEADER = ROOT / "RRF/ReprapFirmware/src/Movement/Kinematics/HangprinterKinematics.h"
CUBE_CORNERS = np.array([
    [1284.9, -1284.9, 1900.0], [1284.9, 1284.9, 1900.0], [-1284.9, 1284.9, 1900.0], [-1284.9, -1284.9, 1900.0],
    [1284.9, -1284.9, -280.0], [1284.9, 1284.9, -280.0], [-1284.9, 1284.9, -280.0], [-1284.9, -1284.9, -280.0],
])


def _labels(command):
    return "".join(re.findall(r"\b([A-Z])-?[\d.]+:", command))


def test_letters_match_rrf_anchor_chars():
    if not HEADER.is_file():
        pytest.skip("RRF submodule is not checked out")
    assert re.search(r'ANCHOR_CHARS\s*=\s*"([A-Z]+)"', HEADER.read_text()).group(1) == RRF_ANCHOR_LETTERS


def test_eight_anchor_command_uses_rrf_letters():
    command = _m669_from_plan({"anchors": CUBE_CORNERS, "machine_type": "cubecorners"})
    assert _labels(command) == "ABCDIJLO"
    assert command.endswith("L-1284.90:1284.90:-280.00 O-1284.90:-1284.90:-280.00")
    # K selects the kinematics type in M669 and is never an anchor.
    assert " K" not in command


@pytest.mark.parametrize(("machine_type", "count"), [
    ("hangprinter_3", 4), ("hangprinter_4", 4), ("hangprinter_5", 5), ("skycam", 4), ("cubecorners", 8),
])
def test_letters_depend_only_on_anchor_position(machine_type, count):
    command = _format_m669_command(CUBE_CORNERS[:count], machine_type)
    assert _labels(command) == RRF_ANCHOR_LETTERS[:count]


def test_more_anchors_than_rrf_supports_are_rejected():
    with pytest.raises(ValueError, match="at most 8"):
        _format_m669_command(np.zeros((9, 3)), "cubecorners")
    with pytest.raises(ValueError):
        m669_anchor_labels(9)
    assert _labels(format_anchors_gcode(CUBE_CORNERS[:5], "hangprinter_5")) == "ABCDI"
