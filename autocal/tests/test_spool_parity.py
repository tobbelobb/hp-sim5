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
def test_spool_stack_replays_the_simulators_spool_end(flattening_m_per_n, initial_tension_n, tmp_path):
    out = subprocess.run(["node", str(Path(__file__).with_name("spool_end_trajectory.mjs")),
                          str(flattening_m_per_n), str(initial_tension_n)],
                         cwd=REPO, check=True, capture_output=True, text=True, timeout=120).stdout
    run = json.loads(out.splitlines()[-1])
    geom, stored, tension = np.array(run["rows"]).T
    radius_mm = run["radius"] * 1000.0
    # The simulator flattens a radius r by k_r * T metres; M666 K flattens R by K * T / R mm.
    model = FlexModel.from_m666({"S": run["stiffness"], "U": [1.0], "N": [1.0], "R": [radius_mm],
                                 "K": flattening_m_per_n * 1000.0 * radius_mm, "V": 1,
                                 "Z": [initial_tension_n], "T": [initial_tension_n + 45.0]},
                                num_axes=1)
    lengths = (geom[0] - geom) * 1000.0  # encoder payout: geometric arc leaving the drum
    material = (stored[0] - stored) * 1000.0
    # A physics step winds at the tension the previous step ended with.
    tensions = np.r_[np.nan, tension[:-1]]
    corrections = spool_trace_corrections(model, lengths[:, None], tensions[:, None], np.arange(1, len(lengths) + 1),
                                          force_station="direction_force")

    # The trajectory exercises what matters: changing tension, reversals and payout past encoder zero.
    assert np.ptp(tension) > 20.0 and lengths.max() > 15.0 and np.abs(material - lengths).max() > 1.0
    np.testing.assert_allclose(corrections[:, 0], material - lengths, atol=TOLERANCE_MM, rtol=0)

    # Also replay exact same rows through the shared C header (`spool_history.h`) in double(256) and RRF float(64) profiles.
    header_dir = REPO / "klipper/klippy/chelper"
    assert (header_dir / "spool_history.h").is_file()
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc:
        pytest.skip("C compiler required for shared header parity check")
    src = tmp_path / "replay.c"
    src.write_text(r'''
#include <stdio.h>
#include "spool_history.h"
int main(void) {
    double omr0;
    if (scanf("%lf", &omr0) != 1) return 2;
    hp_spool_axis_state st;
    hp_spool_axis_init(&st, omr0, 1);
    double enc, omr;
    while (scanf("%lf %lf", &enc, &omr) == 2) {
        double rest = hp_spool_commit_enc(&st, enc, omr);
        printf("%.17g\n", rest - enc);
    }
    return 0;
}
''')
    stdin_lines = [f"{float(1.0 - model.spool_rho(np.array([initial_tension_n]), axis=0)[0]):.17g}"]
    t_clean = np.where(np.isfinite(tensions), tensions, initial_tension_n)
    omr_steps = 1.0 - model.spool_rho(t_clean, axis=0)
    for enc_val, omr_val in zip(lengths, omr_steps):
        stdin_lines.append(f"{float(enc_val):.17g} {float(omr_val):.17g}")
    stdin_text = "\n".join(stdin_lines) + "\n"
    for profile, defs, tol in (
        ("double256", [], TOLERANCE_MM),
        ("float256", ["-DHP_SPOOL_MAX_COILS=256", "-DHP_SPOOL_COIL_SCALAR=float"], 5e-5),
        ("float64", ["-DHP_SPOOL_MAX_COILS=64", "-DHP_SPOOL_COIL_SCALAR=float"], 5e-4),
    ):
        exe = tmp_path / f"replay_{profile}"
        subprocess.run([cc, *defs, "-O2", "-I", str(header_dir), str(src), "-lm", "-o", str(exe)], check=True)
        res = subprocess.run([str(exe)], input=stdin_text, text=True, check=True, capture_output=True)
        c_corr = np.array([float(x) for x in res.stdout.split()], dtype=float)
        np.testing.assert_allclose(c_corr, material - lengths, atol=tol, rtol=0)
