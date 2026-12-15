"""Cases of the recorded-sweep robustness benchmark (stdlib only, for CI collectors).

autocal/tools/robustness_benchmark.py runs them; scripts/collect_physics_measurements.py
expects one result per machine and variant so a crash still leaves a visible error row,
and fingerprints each row's dataset, truth and acceptance rule.
"""
from autocal.tools.benchmark_history import BENCHMARK_SCENARIOS, MACHINES

SIM_3D_TRUE_ANCHORS = (
    (0.0, -1900.0, -280.0),
    (1645.45, 950.0, -280.0),
    (-1645.45, 950.0, -280.0),
    (0.0, 0.0, 1900.0),
)
SIM_HP5_TRUE_ANCHORS = (
    (0.0, -1900.0, -280.0),
    (1900.0, 0.0, -280.0),
    (0.0, 1900.0, -280.0),
    (-1900.0, 0.0, -280.0),
    (0.0, 0.0, 1900.0),
)
BENCHMARK_MACHINES = (
    ("hangprinter_3", SIM_3D_TRUE_ANCHORS),
    ("hangprinter_4", SIM_3D_TRUE_ANCHORS),
    ("hangprinter_5", SIM_HP5_TRUE_ANCHORS),
    ("hangprinter_5_pulley_reduced", SIM_HP5_TRUE_ANCHORS),
)

# The November 19 benchmark sweeps the variants were derived from.
RECORDING = "923c2baa"
ROBUSTNESS_MACHINES = tuple(sorted(m for m in MACHINES if m not in BENCHMARK_SCENARIOS))
TRUTH = {machine: [list(anchor) for anchor in anchors] for machine, anchors in BENCHMARK_MACHINES}
# Max anchor error of the same fit on the undisturbed benchmark sweeps, plus 0.5 mm.
LIMIT_MM = {"hangprinter_3": 1.45, "hangprinter_4": 1.2,
            "hangprinter_5": 1.4, "hangprinter_5_pulley_reduced": 1.8}
# Variant name -> stored dataset prefix. Order is the display order.
VARIANTS = {
    "clean": "benchmark",
    "disturbed": "disturbed_benchmark",
    "noise-0.05mm": "noisy_0p05mm_benchmark",
    "noise-0.2mm": "noisy_0p2mm_benchmark",
    "noise-0.5mm": "noisy_0p5mm_benchmark",
}
ACCEPTANCE = {
    "disturbed": "max anchor error <= limit_mm and exactly the disturbed points rejected",
    "noise-0.2mm": "no point rejected",
}


def dataset_path(variant, machine):
    """Repository-relative path of one stored dataset."""
    return f"autocal/data/references/{VARIANTS[variant]}_{RECORDING}_{machine}.json"
