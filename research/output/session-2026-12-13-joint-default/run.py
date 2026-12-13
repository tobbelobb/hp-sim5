"""One independent headless run. Use the same scene definition for both procedures."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "session-2026-12-12-autocal-design"))
from trial import BENCHMARK_SCENARIOS, MACHINES, trial

for i, machine in enumerate(MACHINES[:4]):
    BENCHMARK_SCENARIOS[f"pair{i}"] = dict(
        base_machine=machine, seed=19071 + i, friction_scale=2.5, cogging_scale=1.3,
        stiction_speed=.2, hysteresis_fraction=.22, hysteresis_recovery_s=75.,
        bearing_friction=.001 if i in (1, 3) else 0.,
    )

if __name__ == "__main__":
    trial(*sys.argv[1:])
