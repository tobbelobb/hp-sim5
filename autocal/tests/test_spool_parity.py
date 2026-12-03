"""SpoolStack (autocal) against the simulator's SpoolEnd on the same drum trajectory."""
import json
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

from autocal.flex import FlexModel, spool_trace_corrections
from scripts.build_test_artifacts import build

REPO = Path(__file__).resolve().parents[2]
# Both sides sum the same coils in float64; only rounding separates them.
TOLERANCE_MM = 1e-9


@pytest.fixture(scope="module", autouse=True)
def native_physics():
    if not shutil.which("node"):
        pytest.skip("needs Node to build and run the native physics addon")
    build("native")


@pytest.mark.parametrize("flattening_m_per_n, initial_tension_n", [(1e-5, 0.0), (2e-5, 20.0)])
def test_spool_stack_replays_the_simulators_spool_end(flattening_m_per_n, initial_tension_n):
    out = subprocess.run(["node", str(Path(__file__).with_name("spool_end_trajectory.mjs")),
                          str(flattening_m_per_n), str(initial_tension_n)],
                         cwd=REPO, check=True, capture_output=True, text=True, timeout=120).stdout
    run = json.loads(out.splitlines()[-1])
    geom, stored, tension = np.array(run["rows"]).T
    radius_mm = run["radius"] * 1000.0
    # The simulator flattens a radius r by k_r * T metres; M666 K flattens R by K * T / R mm.
    model = FlexModel.from_m666({"S": run["stiffness"], "U": [1.0], "N": [1.0], "R": [radius_mm],
                                 "K": flattening_m_per_n * 1000.0 * radius_mm, "V": 1, "T": [initial_tension_n]},
                                num_axes=1)
    lengths = (geom[0] - geom) * 1000.0  # encoder payout: geometric arc leaving the drum
    material = (stored[0] - stored) * 1000.0
    # A physics step winds at the tension the previous step ended with.
    tensions = np.r_[np.nan, tension[:-1]]
    corrections = spool_trace_corrections(model, lengths[:, None], tensions[:, None], np.arange(1, len(lengths) + 1))

    # The trajectory exercises what matters: changing tension, reversals and payout past encoder zero.
    assert np.ptp(tension) > 20.0 and lengths.max() > 15.0 and np.abs(material - lengths).max() > 1.0
    np.testing.assert_allclose(corrections[:, 0], material - lengths, atol=TOLERANCE_MM, rtol=0)
