"""Replaying a pre-2026-11-20 profiled recording adds each held line's hold error twice (24991efd fixed collection only)."""
import copy, os, re, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(ROOT)); os.chdir(ROOT)
from autocal.dataset_roles import normalize_dataset_point_roles
from autocal.design import joint_fit, profile_seed
from autocal.joint_travel import joint_ranges
from autocal.observations import load_observations

def truth(config, n):
    line = next(l for l in Path(f"RRF/run/vsd/sys/{config}").read_text().splitlines() if l.startswith("M669 A"))
    return np.array([[float(v) for v in m] for m in re.findall(r"[ABCDI](-?[\d.]+):(-?[\d.]+):(-?[\d.]+)", line)])[:n]

def check(label, data, anchors):
    mm = np.asarray(data["config"]["mm_per_degree"])
    points = [(s, p) for s in data["sweeps"] for p in s["data_points"]]
    used = joint_ranges(data)["lengths_mm"]
    # Oracle: the encoder angle averaged at that very point, times the recorded scale.
    gap = max(abs(row[a] - p["mu"][a] * mm[a]) for row, (s, p) in zip(used, points) for a in s["fixed_anchors"])
    plan, c = joint_fit(None, data, profile_seed(data, use_noise_mean=True), precision_mm=1., use_noise_mean=True,
                        log=lambda _: None, dataset_path="x")
    ok = gap <= 1e-3
    print(f"  {label:34s} held range vs encoder: max {gap:.4f} mm (tolerance 0.001) {'PASS' if ok else 'FAIL'} | accepted {c['accepted']}, "
          f"anchor error {np.abs(plan['anchors'] - anchors).max():.2f} mm, omitted path error {c['max_path_error_mm']:.3f} mm")
    return ok

good = control = True
for name, config in (("benchmark_923c2baa_hangprinter_3", "config_hp3.g"), ("mesh_benchmark_ac9000fe_hangprinter_4", "config_hp4.g"),
                     ("benchmark_923c2baa_hangprinter_5_pulley_reduced", "config_hp5_pulley_reduced.g"),
                     ("mesh_benchmark_ac9000fe_hangprinter_5_pulley_reduced", "config_hp5_pulley_reduced.g")):
    data = load_observations(Path(f"autocal/data/references/{name}.json"))
    normalize_dataset_point_roles(data)
    anchors = truth(config, data["num_anchors"])
    print(name)
    good &= check("as recorded", copy.deepcopy(data), anchors)
    # Control: hold the lengths the point errors refer to, as the current collector records them.
    for s in data["sweeps"]:
        for p in s["data_points"]:
            for a, held in zip(s["fixed_anchors"], s["fixed_lengths"]):
                shift = p["fixed_target_angles_deg"][a] - held / data["config"]["mm_per_degree"][a]
                for key in ("fixed_error_angles_deg", "fixed_error_angles_mu_deg"): p[key][a] += shift
    control &= check("control: errors rebased to target", data, anchors)
raise SystemExit(0 if good and control else 1)
