"""Fresh scene variations for the paired joint study. Run from the source root."""
from pathlib import Path
import runpy
import sys

source = Path(__file__).resolve().parent
trial = runpy.run_path(str(source.parent / "session-2026-12-12-autocal-design/trial.py"))
for i, machine in enumerate([*trial["MACHINES"][:4], *[trial["MACHINES"][3]] * 2]):
    trial["BENCHMARK_SCENARIOS"]["blind" + str(4 + i)] = dict(
        base_machine=machine, seed=18326 + i, friction_scale=[2.5, 1.8, 2., 3., 4., 1.5][i],
        cogging_scale=[1.2, 1.1, 1.3, 1., 1., 1.15][i], stiction_speed=.2,
        hysteresis_fraction=[.28, .12, .23, .3, .35, 0.][i],
        hysteresis_recovery_s=[80., 30., 50., 45., 100., 0.][i],
        bearing_friction=[0., .001, 0., .0015, .002, .001][i])

# Additional paired trials after changing the response to a rejected path.
# The trial helper uses the final digit for the planform displacement seed.
for i in range(2):
    trial["BENCHMARK_SCENARIOS"][f"blind1{i}"] = dict(
        base_machine=trial["MACHINES"][i], seed=24042 + i, friction_scale=[3., 2.][i],
        cogging_scale=1.2, stiction_speed=.2, hysteresis_fraction=[.25, .18][i],
        hysteresis_recovery_s=70., bearing_friction=[0., .001][i])

trial["trial"](*sys.argv[1:])
