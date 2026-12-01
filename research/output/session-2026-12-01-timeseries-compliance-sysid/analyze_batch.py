"""Analyze completed live ablation/schedule/friction experiments from output/experiments/.

Explicitly distinguishes:
  - `live`: end-to-end autocal metrics using only live estimated parameters (unchanged stopping criteria)
  - `oracle_refit_true_ea`: offline diagnostic refits using true physical EA (never used during live run)
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from autocal._autocal_common import _annotate_dataset_noise_model
from autocal.compliance import estimate_compliance_scale
from autocal.compliance_sysid import identify_compliance_system
from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM,
    dataset_line_lengths,
    dataset_stretch,
    fit_pose_least_squares,
    point_friction_sensitivity,
)
from autocal.tools.anchor_errors import anchor_errors
from autocal.tools.autocal_benchmark import benchmark_metrics
from autocal.tools.imperfect_machine import convention_frame, nominal_anchors


def _anchor_error_summary(fitted_anchors: np.ndarray, truth_arr: np.ndarray) -> dict:
    truth_frame, _ = convention_frame(truth_arr)
    fitted_frame, _ = convention_frame(np.asarray(fitted_anchors, dtype=float))
    diff = fitted_frame - truth_frame
    per_anc = np.linalg.norm(diff, axis=1)
    return {
        "max_abs_coord_mm": float(np.max(np.abs(diff))),
        "rms_anchor_mm": float(np.sqrt(np.mean(per_anc ** 2))),
        "per_anchor_mm": [round(float(v), 4) for v in per_anc],
        "top_dz_mm": float(diff[-1, 2]),
    }


def _parse_m666_s(m666_cmd: str | None) -> float | None:
    if not m666_cmd:
        return None
    m = re.search(r"\bS([-\d.eE]+)", m666_cmd)
    return float(m.group(1)) if m else None


def analyze_experiment(exp_dir: Path, *, eval_f1: bool = False) -> dict:
    dataset_path = exp_dir / "sweeps.json"
    truth_doc = json.loads((exp_dir / "truth.json").read_text(encoding="utf-8"))
    truth = truth_doc["truth_anchors_mm"]
    base_machine = truth_doc["base_machine"]
    stiffness_scale = float(truth_doc["stiffness_scale"])
    data = json.loads(dataset_path.read_text(encoding="utf-8"))
    manifest = json.loads((exp_dir / "sweeps.headless" / "manifest.json").read_text(encoding="utf-8"))
    try:
        bench = benchmark_metrics(dataset_path, ROOT, truth_mm=truth)
    except StopIteration:
        bench = {}

    truth_arr = np.asarray(list(truth.values()), dtype=float)
    nom_arr = np.asarray(list(nominal_anchors(base_machine).values()), dtype=float)
    s0 = float((data.get("config") or {}).get("m666_before_data_collection", {}).get("S", 20000.0))
    ea_true = s0 * stiffness_scale
    m669_final = (manifest.get("firmware_final") or {}).get("M669")
    m666_final = (manifest.get("firmware_final") or {}).get("M666")
    ea_est = _parse_m666_s(m666_final)

    if m669_final:
        live_anc = np.asarray(anchor_errors(
            (manifest.get("firmware_initial") or {}).get("M669") or m669_final,
            m669_final,
        )["fitted_mm"], dtype=float)
    else:
        est_tmp = estimate_compliance_scale(data, nom_arr)
        ea_est = float(est_tmp["stiffness_n"]) if est_tmp else None
        k_mult = (ea_est / s0) if ea_est else 1.0
        _annotate_dataset_noise_model(
            data, line_width_mm=0.0, sigma_floor_mm=None,
            find_radii_mode="off", find_buildup_mode="off", project_zero_tension=False,
        )
        live_fit = fit_pose_least_squares(
            data, nom_arr, fit_home_offsets=True,
            home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
            use_noise_mean=True, spring_k_multiplier=k_mult,
        )
        live_anc = np.asarray(live_fit["anchors"], dtype=float)
    live_anc_stats = _anchor_error_summary(live_anc, truth_arr)

    sysid = identify_compliance_system(data, live_anc)

    ll = dataset_line_lengths(data)
    st_live = dataset_stretch(data, spring_k_multiplier=(ea_est / s0 if ea_est else 1.0))
    sens_summary = None
    if st_live is not None:
        sens = point_friction_sensitivity(live_anc, ll["lengths_mm"], np.zeros(len(truth_arr)), st_live)
        sens_summary = {
            "sensor_force_min_n": round(float(np.min(sens["sensor_force_n"])), 3),
            "sensor_force_p10_n": round(float(np.percentile(sens["sensor_force_n"], 10.0)), 3),
            "sensor_force_median_n": round(float(np.median(sens["sensor_force_n"])), 3),
            "tension_amp_median": round(float(np.median(sens["tension_amplification"])), 3),
            "tension_amp_max": round(float(np.max(sens["tension_amplification"])), 3),
            "stretch_sens_max_mm_per_n": round(float(np.max(sens["stretch_sensitivity_mm_per_n"])), 4),
        }

    log_rows = [
        json.loads(line)
        for line in (exp_dir / "sweeps.full_auto_log.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    fit_rows = [r for r in log_rows if "selected_run" in r]
    live_rms_mm = None
    live_df_n = None
    step_rms_trace = []
    for r in fit_rows:
        sel = next((x for x in r["runs"] if x["id"] == r["selected_run"]), None)
        if sel:
            m = sel.get("metrics", {})
            step_rms_trace.append({
                "sweeps": r.get("num_sweeps"),
                "rms_mm": m.get("pose_fit_rms_mm"),
                "sensor_force_offset_n": m.get("sensor_force_offset_n"),
            })
    if step_rms_trace:
        live_rms_mm = step_rms_trace[-1]["rms_mm"]
        live_df_n = step_rms_trace[-1]["sensor_force_offset_n"]

    probe_sweeps = [
        s for s in data.get("sweeps", [])
        if isinstance((s.get("metadata") or {}).get("compliance_probes"), list)
        and len((s.get("metadata") or {}).get("compliance_probes")) > 0
    ]
    num_probe_cycles = sum(len((s.get("metadata") or {}).get("compliance_probes", [])) for s in probe_sweeps)

    f1_live = None
    if eval_f1 and m669_final and ea_est:
        import os
        from run_experiment import _evaluate_f1
        os.environ["HP_SIM5_AUTOCAL_SCENE"] = str((exp_dir / "scene.usda").resolve())
        f1_live = _evaluate_f1(
            exp_dir / "f1_eval.json",
            base_machine,
            truth,
            m669_final,
            ea_est,
            m666_final,
        )

    # Annotate noise model identically to live autocal before oracle refits (100% apples-to-apples).
    _annotate_dataset_noise_model(
        data,
        line_width_mm=0.0,
        sigma_floor_mm=None,
        find_radii_mode="off",
        find_buildup_mode="off",
        project_zero_tension=False,
    )
    use_nm = True
    seed_anc = live_anc if np.all(np.isfinite(live_anc)) else nom_arr
    oracle_fit = fit_pose_least_squares(
        data,
        seed_anc,
        fit_home_offsets=True,
        home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
        use_noise_mean=use_nm,
        spring_k_multiplier=stiffness_scale,
        fit_sensor_force_offset=False,
    )
    oracle_fit_df = fit_pose_least_squares(
        data,
        seed_anc,
        fit_home_offsets=True,
        home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
        use_noise_mean=use_nm,
        spring_k_multiplier=stiffness_scale,
        fit_sensor_force_offset=True,
    )

    out = {
        "experiment_id": exp_dir.name,
        "scenario": {k: v for k, v in truth_doc.items() if k != "truth_anchors_mm"},
        "live": {
            "stop_reason": manifest.get("stop_reason"),
            "num_sweeps": len(data.get("sweeps", [])),
            "num_probed_sweeps": len(probe_sweeps),
            "num_probe_cycles": num_probe_cycles,
            "num_points": sum(len(s.get("data_points", [])) for s in data.get("sweeps", [])),
            "total_sim_s": bench.get("total_sim_s"),
            "convergence_sim_s": bench.get("convergence_sim_s"),
            "precision_mm": bench.get("precision_mm"),
            "rms_residual_mm": live_rms_mm,
            "sensor_force_offset_n": live_df_n,
            "accuracy_mm": bench.get("accuracy_mm"),
            "anchor_errors": live_anc_stats,
            "m666_s_est_n": ea_est,
            "m666_s_err_pct": (None if ea_est is None else round(100.0 * (ea_est - ea_true) / ea_true, 2)),
            "friction_sensitivity": sens_summary,
            "step_rms_trace": step_rms_trace,
            "f1_cartesian": f1_live,
            "system_identification": sysid,
        },
        "oracle_refit_true_ea": {
            "note": "Offline diagnostic refit at true physical EA (not used during live run).",
            "ea_true_n": ea_true,
            "rms_residual_mm": float(oracle_fit["rms_mm"]),
            "anchor_errors": _anchor_error_summary(oracle_fit["anchors"], truth_arr),
            "with_sensor_force_offset": {
                "sensor_force_offset_n": float(oracle_fit_df["sensor_force_offset_n"]),
                "rms_residual_mm": float(oracle_fit_df["rms_mm"]),
                "anchor_errors": _anchor_error_summary(oracle_fit_df["anchors"], truth_arr),
            },
        },
    }
    (exp_dir / "analysis.json").write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("dirs", nargs="+", type=Path)
    ap.add_argument("--eval-f1", action="store_true")
    ap.add_argument("--reuse-existing", action="store_true")
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()
    results = []
    for d in args.dirs:
        if not (d / "sweeps.json").exists():
            continue
        if args.reuse_existing and (d / "analysis.json").exists():
            r = json.loads((d / "analysis.json").read_text(encoding="utf-8"))
        else:
            r = analyze_experiment(d, eval_f1=args.eval_f1)
        results.append(r)
        lv = r["live"]
        oc = r["oracle_refit_true_ea"]
        oc_df = oc["with_sensor_force_offset"]
        fds = ((lv.get("system_identification") or {}).get("force_dependent_stiffness") or {}).get("status")
        print(
            f"{r['experiment_id']:44s} | sw={lv['num_sweeps']:2d} (pr={lv['num_probed_sweeps']:2d}/{lv['num_probe_cycles']:2d}) "
            f"stop={str(lv['stop_reason']):15s} sim={lv['total_sim_s'] or 0:6.0f}s "
            f"rms={lv['rms_residual_mm'] or 0:.4f} acc={lv['accuracy_mm'] or 0:5.2f} "
            f"rmsAnc={lv['anchor_errors']['rms_anchor_mm']:.2f} "
            f"EA={lv['m666_s_est_n'] or 0:7.1f} ({lv['m666_s_err_pct']:+5.1f}%) "
            f"oracle={oc['anchor_errors']['rms_anchor_mm']:.2f} "
            f"oracle+dF={oc_df['anchor_errors']['rms_anchor_mm']:.2f} (dF={oc_df['sensor_force_offset_n']:+.2f}N) "
            f"EA(F)={fds}"
        )
    if args.output:
        args.output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
