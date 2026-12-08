"""Cases of the recorded-sweep robustness benchmark (stdlib only, for CI collectors).

autocal/tools/robustness_benchmark.py runs them; scripts/collect_physics_measurements.py
expects one result per machine and variant so a crash still leaves a visible error row.
"""
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, MACHINES

# The November 19 benchmark sweeps the variants were derived from.
RECORDING = "923c2baa"
ROBUSTNESS_MACHINES = tuple(sorted(m for m in MACHINES if m not in BENCHMARK_SCENARIOS))
# Variant name -> stored dataset prefix. Order is the display order.
VARIANTS = {
    "clean": "benchmark",
    "disturbed": "disturbed_benchmark",
    "noise-0.05mm": "noisy_0p05mm_benchmark",
    "noise-0.2mm": "noisy_0p2mm_benchmark",
    "noise-0.5mm": "noisy_0p5mm_benchmark",
}
