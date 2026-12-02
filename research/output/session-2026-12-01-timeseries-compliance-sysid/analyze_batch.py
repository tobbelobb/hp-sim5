"""Audit completed and incomplete experiments with strict provenance separation.

Strictly separates four distinct categories in every output record:
  1. `live_completed`: populated ONLY when live autocal completed normally and applied
     final firmware M669/M666 parameters (never populated for timed-out/cancelled runs).
     Includes live F1 Cartesian positioning evaluation (`f1_cartesian`) and recorded
     live `sensor_force_offset_n`.
  2. `incomplete_run_diagnostics`: populated ONLY for timed-out or cancelled runs,
     reporting recorded sweep counts and the live `full_auto_log.jsonl` trace up to
     cancellation without fabricating live firmware outcomes.
  3. `offline_estimated_ea_refit`: offline refits using estimated stiffness (both
     settled and transient compliance estimators) on the preserved `sweeps.json`.
  4. `offline_oracle_true_ea_refit`: offline diagnostic refits using true physical EA
     (never available during live runs), both without and with `fit_sensor_force_offset`.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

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
from run_experiment import _evaluate_f1, _format_m669_command
import shutil


def _anchor_error_summary(fitted_anchors: np.ndarray, truth_arr: np.ndarray) -> dict:
    truth_frame, _ = convention_frame(truth_arr)
    fitted_frame, _ = convention_frame(np.asarray(fitted_anchors, dtype=float))
    diff = fitted_frame - truth_frame
    per_anc = np.linalg.norm(diff, axis=1)
    return {
        "max_abs_coord_mm": round(float(np.max(np.abs(diff))), 4),
        "rms_anchor_mm": round(float(np.sqrt(np.mean(per_anc ** 2))), 4),
        "per_anchor_mm": [round(float(v), 4) for v in per_anc],
        "top_dz_mm": round(float(diff[-1, 2]), 4),
    }


def _parse_m666_s(m666_cmd: str | None) -> float | None:
    if not m666_cmd:
        return None
    m = re.search(r"\bS([-\d.eE]+)", m666_cmd)
    return float(m.group(1)) if m else None


def _load_manifest_autocal_args(exp_id: str) -> list[str]:
    for mfile in ("manifest_ablations.json", "manifest_wave2_schedules.json", "manifest_wave3_friction_e2e.json"):
        p = SCRIPT_DIR / mfile
        if not p.exists():
            continue
        for item in json.loads(p.read_text(encoding="utf-8")):
            if item.get("experiment_id") == exp_id:
                cmd = item.get("command", [])
                out = []
                for idx, tok in enumerate(cmd):
                    if tok.startswith("--autocal-arg="):
                        out.append(tok.split("=", 1)[1])
                    elif tok == "--autocal-arg" and idx + 1 < len(cmd):
                        out.append(cmd[idx + 1])
                return out
    return []


def analyze_experiment(exp_dir: Path, *, eval_f1: bool = False) -> dict:
    dataset_path = exp_dir / "sweeps.json"
    truth_doc = json.loads((exp_dir / "truth.json").read_text(encoding="utf-8"))
    truth = truth_doc["truth_anchors_mm"]
    base_machine = truth_doc["base_machine"]
    stiffness_scale = float(truth_doc["stiffness_scale"])
    data = json.loads(dataset_path.read_text(encoding="utf-8"))
    manifest = json.loads((exp_dir / "sweeps.headless" / "manifest.json").read_text(encoding="utf-8"))

    truth_arr = np.asarray(list(truth.values()), dtype=float)
    nom_arr = np.asarray(list(nominal_anchors(base_machine).values()), dtype=float)
    s0 = float((data.get("config") or {}).get("m666_before_data_collection", {}).get("S", 20000.0))
    ea_true = s0 * stiffness_scale

    stop_reason = manifest.get("stop_reason")
    fw_final = manifest.get("firmware_final") or {}
    m669_final = fw_final.get("M669")
    m666_final = fw_final.get("M666")
    normal_completion = bool(stop_reason in ("good-fit", "stable-estimate", "max-steps") and m669_final)

    log_rows = [
        json.loads(line)
        for line in (exp_dir / "sweeps.full_auto_log.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    fit_rows = [r for r in log_rows if "selected_run" in r]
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

    probe_sweeps = [
        s for s in data.get("sweeps", [])
        if isinstance((s.get("metadata") or {}).get("compliance_probes"), list)
        and len((s.get("metadata") or {}).get("compliance_probes")) > 0
    ]
    num_probe_cycles = sum(len((s.get("metadata") or {}).get("compliance_probes", [])) for s in probe_sweeps)
    autocal_args = _load_manifest_autocal_args(exp_dir.name)
    used_fit_df_flag = "--fit-sensor-force-offset" in autocal_args

    _annotate_dataset_noise_model(
        data,
        line_width_mm=0.0,
        sigma_floor_mm=None,
        find_radii_mode="off",
        find_buildup_mode="off",
        project_zero_tension=False,
    )

    live_completed = None
    incomplete_diag = None
    seed_anc = nom_arr

    if normal_completion:
        bench = benchmark_metrics(dataset_path, ROOT, truth_mm=truth)
        ea_est = _parse_m666_s(m666_final)
        live_anc = np.asarray(anchor_errors(
            (manifest.get("firmware_initial") or {}).get("M669") or m669_final,
            m669_final,
        )["fitted_mm"], dtype=float)
        seed_anc = live_anc
        live_anc_stats = _anchor_error_summary(live_anc, truth_arr)
        sysid = identify_compliance_system(data, live_anc)

        ll = dataset_line_lengths(data, use_noise_mean=True)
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

        logged_df = step_rms_trace[-1]["sensor_force_offset_n"] if step_rms_trace else None
        df_source = "logged_live"
        if logged_df is None:
            if used_fit_df_flag:
                # Re-evaluate the exact live pose fit setting at applied M666 S to recover the
                # nuisance offset selected during the run before full_auto_log logged it.
                live_df_check = fit_pose_least_squares(
                    data,
                    live_anc,
                    fit_home_offsets=True,
                    home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
                    use_noise_mean=True,
                    spring_k_multiplier=(ea_est / s0 if ea_est else 1.0),
                    fit_sensor_force_offset=True,
                )
                logged_df = round(float(live_df_check["sensor_force_offset_n"]), 4)
                df_source = "offline_reconstruction_not_live_recorded"
            else:
                logged_df = 0.0
                df_source = "flag_disabled"

        summary_rows = [r for r in log_rows if r.get("event") == "summary"]
        m669_cmd = (summary_rows[-1].get("m669") if summary_rows else None) or _format_m669_command(
            live_anc, list(truth.keys())
        )
        m666_cmd = (summary_rows[-1].get("m666") if summary_rows else None) or m666_final

        f1_live = None
        if eval_f1 and m669_cmd and ea_est:
            os.environ["HP_SIM5_AUTOCAL_SCENE"] = str((exp_dir / "scene.usda").resolve())
            f1_output = exp_dir / "f1_eval.json"
            f1_live = _evaluate_f1(
                f1_output,
                base_machine,
                truth,
                m669_cmd,
                ea_est,
                m666_cmd,
            )
            for f1_headless in exp_dir.glob("f1_eval.headless*"):
                shutil.rmtree(f1_headless, ignore_errors=True)

        live_completed = {
            "stop_reason": stop_reason,
            "num_sweeps": len(data.get("sweeps", [])),
            "num_probed_sweeps": len(probe_sweeps),
            "num_probe_cycles": num_probe_cycles,
            "num_points": sum(len(s.get("data_points", [])) for s in data.get("sweeps", [])),
            "total_sim_s": bench.get("total_sim_s"),
            "convergence_sim_s": bench.get("convergence_sim_s"),
            "precision_mm": bench.get("precision_mm"),
            "rms_residual_mm": step_rms_trace[-1]["rms_mm"] if step_rms_trace else None,
            "sensor_force_offset_n": logged_df,
            "sensor_force_offset_source": df_source,
            "accuracy_mm": bench.get("accuracy_mm"),
            "anchor_errors": live_anc_stats,
            "m666_s_est_n": ea_est,
            "m666_s_err_pct": (None if ea_est is None else round(100.0 * (ea_est - ea_true) / ea_true, 2)),
            "friction_sensitivity": sens_summary,
            "step_rms_trace": step_rms_trace,
            "f1_cartesian": f1_live,
            "system_identification": sysid,
        }
    else:
        sysid = identify_compliance_system(data, nom_arr)
        incomplete_diag = {
            "note": "Run timed out or was cancelled before final firmware calibration; NOT a completed live result.",
            "stop_reason": stop_reason,
            "num_sweeps_recorded": len(data.get("sweeps", [])),
            "num_probed_sweeps": len(probe_sweeps),
            "num_probe_cycles": num_probe_cycles,
            "step_rms_trace": step_rms_trace,
            "system_identification": sysid,
        }

    # Offline estimated-EA refits (both settled and transient compliance estimators).
    offline_est = {}
    for est_mode in ("settled", "transient"):
        est_c = estimate_compliance_scale(data, seed_anc, estimator=est_mode)
        if est_c is None:
            offline_est[est_mode] = None
            continue
        k_mult = float(est_c["spring_k_multiplier"])
        fit_e = fit_pose_least_squares(
            data, seed_anc, fit_home_offsets=True,
            home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
            use_noise_mean=True, spring_k_multiplier=k_mult, fit_sensor_force_offset=False,
        )
        offline_est[est_mode] = {
            "ea_est_n": round(float(est_c["stiffness_n"]), 1),
            "ea_err_pct": round(100.0 * (float(est_c["stiffness_n"]) - ea_true) / ea_true, 2),
            "between_cycle_rel_se": est_c.get("between_cycle_rel_se"),
            "between_sensor_rel_se": est_c.get("between_sensor_rel_se"),
            "rms_residual_mm": round(float(fit_e["rms_mm"]), 4),
            "anchor_errors": _anchor_error_summary(fit_e["anchors"], truth_arr),
        }

    # Offline true-EA oracle refits (never available during live runs).
    oracle_fit = fit_pose_least_squares(
        data, seed_anc, fit_home_offsets=True,
        home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
        use_noise_mean=True, spring_k_multiplier=stiffness_scale, fit_sensor_force_offset=False,
    )
    oracle_fit_df = fit_pose_least_squares(
        data, seed_anc, fit_home_offsets=True,
        home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
        use_noise_mean=True, spring_k_multiplier=stiffness_scale, fit_sensor_force_offset=True,
    )

    out = {
        "experiment_id": exp_dir.name,
        "status": "completed" if normal_completion else "incomplete_timeout",
        "scenario": {
            **{k: v for k, v in truth_doc.items() if k != "truth_anchors_mm"},
            "autocal_args": autocal_args,
        },
        "live_completed": live_completed,
        "incomplete_run_diagnostics": incomplete_diag,
        "offline_estimated_ea_refit": {
            "note": "Offline refits of preserved sweeps.json using settled vs transient estimated EA.",
            **offline_est,
        },
        "offline_oracle_true_ea_refit": {
            "note": "Offline diagnostic refits at true physical EA (never available during live runs).",
            "ea_true_n": ea_true,
            "rms_residual_mm": round(float(oracle_fit["rms_mm"]), 4),
            "anchor_errors": _anchor_error_summary(oracle_fit["anchors"], truth_arr),
            "with_sensor_force_offset": {
                "sensor_force_offset_n": round(float(oracle_fit_df["sensor_force_offset_n"]), 4),
                "rms_residual_mm": round(float(oracle_fit_df["rms_mm"]), 4),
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
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()
    results = []
    for d in args.dirs:
        if not (d / "sweeps.json").exists():
            continue
        r = analyze_experiment(d, eval_f1=args.eval_f1)
        results.append(r)
        if r["live_completed"] is not None:
            lv = r["live_completed"]
            f1 = lv.get("f1_cartesian") or {}
            if f1 and f1.get("rms_mm") is not None:
                f1_str = f"F1={f1['rms_mm']:.2f}/{f1['rigid_aligned_rms_mm']:.2f}mm(tx={f1.get('motion_transport_verified')})"
            elif f1:
                f1_str = f"F1=TRANSPORT_ERR({f1.get('transport_error')})"
            else:
                f1_str = "F1=None"
            print(
                f"[LIVE OK]   {r['experiment_id']:42s} | sw={lv['num_sweeps']:2d} stop={lv['stop_reason']:15s} "
                f"rms={lv['rms_residual_mm']:.4f} rmsAnc={lv['anchor_errors']['rms_anchor_mm']:.2f} "
                f"EA={lv['m666_s_est_n']:.1f}({lv['m666_s_err_pct']:+.1f}%) dF={lv['sensor_force_offset_n']:+.2f}N {f1_str}"
            )
        else:
            inc = r["incomplete_run_diagnostics"]
            est_tr = (r["offline_estimated_ea_refit"].get("transient") or {})
            print(
                f"[TIMEOUT]   {r['experiment_id']:42s} | sw={inc['num_sweeps_recorded']:2d} stop={inc['stop_reason']:15s} "
                f"offline_tr_EA={est_tr.get('ea_est_n')}({est_tr.get('ea_err_pct')}%) "
                f"offline_rmsAnc={(est_tr.get('anchor_errors') or {}).get('rms_anchor_mm')}"
            )
    if args.output:
        args.output.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
