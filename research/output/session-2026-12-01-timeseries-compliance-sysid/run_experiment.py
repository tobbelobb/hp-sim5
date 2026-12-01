"""Controlled live ablations, probe-schedule tests, friction-robustness tests, and E2E validation.

Explicitly separates:
  - `live`: end-to-end autocal metrics using only live estimated parameters (unchanged stopping criteria)
  - `oracle_refit_true_ea`: offline refits of the recorded dataset using true physical EA (diagnostic only)

Preserves all raw datasets (`sweeps.json` with full compliance probe time-series `trace`s),
manifests, and logs inside `directory` for future offline algorithm replay.
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import sys
import time

import numpy as np

ROOT = Path.cwd()
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from autocal import autocal
from autocal._autocal_common import autocal_solver_iterations, build_semi_auto_parser
from autocal.compliance_sysid import identify_compliance_system
from autocal.headless_sim import HeadlessSimulation
from autocal.pose_fit import (
    HOME_OFFSET_PRIOR_SIGMA_MM,
    dataset_line_lengths,
    dataset_stretch,
    fit_pose_least_squares,
    point_friction_sensitivity,
)
from autocal.tools.autocal_benchmark import benchmark_metrics
from autocal.tools.benchmark_history import ROOT as REPO_ROOT
from autocal.tools.imperfect_machine import (
    convention_frame,
    draw,
    nominal_anchors,
    perturbed_scene,
    rigid_error,
    scaled_cogging,
    scaled_motor_friction,
    with_cable_hysteresis,
    with_wheel_bearing_friction,
)

F1_TARGETS = [
    (160, 70, 100), (-130, 115, 190), (-125, -180, 300),
]

SCENES = {
    "hangprinter_3": "hp3",
    "hangprinter_4": "hp4",
    "hangprinter_5": "hp5",
    "hangprinter_5_pulley_reduced": "hp5_pulley_reduced",
}


def _write_json(path: Path, value: object) -> None:
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def _prepare_custom_scene(
    base_machine: str,
    out_dir: Path,
    *,
    seed: int,
    stiffness_scale: float,
    hysteresis: float,
    hysteresis_recovery_s: float,
    friction_scale: float,
    stiction_speed: float | None,
    bearing_friction: float,
    cogging_scale: float | None,
) -> tuple[Path, dict]:
    imp = draw(base_machine, seed, stiffness_scale=stiffness_scale)
    scene_src = REPO_ROOT / "public/usd_scenes" / f"{SCENES[base_machine]}.usda"
    scene, _ = perturbed_scene(scene_src.read_text(encoding="utf-8"), imp["shifts_mm"], imp["stiffness_scale"])
    if cogging_scale is not None:
        scene = scaled_cogging(scene, cogging_scale)
    if friction_scale != 1.0 or stiction_speed is not None:
        scene = scaled_motor_friction(scene, friction_scale, stiction_speed)
    if hysteresis > 0.0:
        scene = with_cable_hysteresis(scene, hysteresis, hysteresis_recovery_s)
    if bearing_friction > 0.0:
        scene = with_wheel_bearing_friction(scene, bearing_friction)
    scene_path = out_dir / "scene.usda"
    scene_path.write_text(scene, encoding="utf-8")
    nom = nominal_anchors(base_machine)
    truth = {
        axis: [float(a + s) for a, s in zip(nom[axis], imp["shifts_mm"][axis])]
        for axis in nom
    }
    return scene_path, truth


def _gcode(sim, line: str) -> str:
    return sim.request("gcode", line=line)["result"]["reply"]


def _position_mm(sim) -> np.ndarray:
    effector, = sim.request("effector")["result"]
    return np.asarray(effector["position"], dtype=float) * 1000.0


def _format_m669_command(anchors: np.ndarray, axis_names: list[str]) -> str:
    parts = [
        f"{ax}{float(pos[0]):.2f}:{float(pos[1]):.2f}:{float(pos[2]):.2f}"
        for ax, pos in zip(axis_names, np.asarray(anchors, dtype=float))
    ]
    return "M669 " + " ".join(parts)


def _build_m666_f1_command(stiffness_n: float, line_command: str | None = None) -> str:
    """Compose a single-line M666 command honoring non-S/non-F tokens from `line_command` plus F1."""
    tokens = []
    seen_prefixes = set()
    for raw_tok in (line_command or "").split():
        tok = raw_tok.strip()
        if not tok or tok.upper() == "M666":
            continue
        prefix = tok[0].upper()
        if prefix in ("S", "F") or not prefix.isalpha():
            continue
        if prefix in seen_prefixes:
            continue
        seen_prefixes.add(prefix)
        tokens.append(tok)
    tokens.append(f"S{float(stiffness_n):.3f}")
    tokens.append("F1")
    return "M666 " + " ".join(tokens)


def _m114_step_counts(sim, num_axes: int) -> list[int] | None:
    reply = _gcode(sim, "M114")
    match = re.search(r"Count\s+([-\d\s]+?)(?:\s+Machine|$)", reply)
    if not match:
        return None
    counts = [int(v) for v in match.group(1).split()]
    return counts[:num_axes] if len(counts) >= num_axes else None


def _motion_step_sums(
    gcode_response: dict,
    num_axes: int,
    motor_ids: list[int] | None = None,
) -> tuple[list[float], list[int]]:
    """Sum decoded CAN motion step counts strictly by motorId (even when only a subset moves)."""
    expected_ids = list(motor_ids) if motor_ids is not None else [40 + idx for idx in range(num_axes)]
    motion = (gcode_response.get("result") or {}).get("motion") or []
    by_motor: dict[int, float] = {}
    for entry in motion:
        if entry.get("type") != "Motion":
            continue
        mid = entry.get("motorId")
        steps = entry.get("steps")
        if mid is not None and steps is not None:
            by_motor[int(mid)] = by_motor.get(int(mid), 0.0) + float(steps)
    unknown_ids = sorted(set(by_motor) - set(expected_ids))
    return [by_motor.get(mid, 0.0) for mid in expected_ids], unknown_ids


def _send_verified_move(
    sim,
    line: str,
    num_axes: int,
    label: str,
    *,
    motor_ids: list[int] | None = None,
    max_mismatch_steps: float = 2.0,
) -> tuple[dict | None, float, str | None]:
    """Send a move G-code and verify RRF M114 step deltas match delivered CAN motion steps."""
    c_before = _m114_step_counts(sim, num_axes)
    if c_before is None:
        return None, float("inf"), f"Missing or unparseable M114 step counts before {label}"
    res = sim.request("gcode", line=line)
    c_after = _m114_step_counts(sim, num_axes)
    if c_after is None:
        return res, float("inf"), f"Missing or unparseable M114 step counts after {label}"
    expected_steps = [float(b - a) for a, b in zip(c_before, c_after)]
    received_steps, unknown_ids = _motion_step_sums(res, num_axes, motor_ids=motor_ids)
    if unknown_ids:
        return res, float("inf"), f"Unexpected CAN motor IDs {unknown_ids} on {label}"
    mismatch = max((abs(e - r) for e, r in zip(expected_steps, received_steps)), default=0.0)
    if mismatch > max_mismatch_steps:
        return (
            res,
            mismatch,
            f"Dropped motion frames on {label}: expected_steps={expected_steps}, "
            f"received_steps={received_steps} (max_mismatch={mismatch:.1f} steps)",
        )
    return res, mismatch, None


def _evaluate_f1(
    output: Path,
    machine: str,
    truth: dict,
    anchors_command: str,
    stiffness_n: float,
    line_command: str | None = None,
    *,
    max_attempts: int = 4,
) -> dict:
    """Evaluate F1 Cartesian positioning with positioning-independent motion-transport verification.

    Missing RRF-to-bridge motion frames (or missing M114 step counts) are detected exclusively
    by comparing RRF's M114 motor step-count deltas against the decoded CAN motion steps
    delivered on EVERY move (including initial tensioning moves) — never from effector
    positioning error. All positioning errors on transport-verified trials are preserved verbatim.
    """
    if "\n" in anchors_command or not anchors_command.strip().startswith("M669 "):
        raise ValueError(f"anchors_command must be a single-line M669 G-code command, got: {anchors_command!r}")
    m666_command = _build_m666_f1_command(stiffness_n, line_command)
    num_axes = len(truth)
    motor_ids = [40 + idx for idx in range(num_axes)]
    last_transport_err = None
    for attempt in range(max_attempts):
        args = build_semi_auto_parser().parse_args(["--machine-type", machine, "--dataset", str(output)])
        args.recording_mode = "none"
        args.keep_sim_alive = False
        settled = []
        max_step_mismatch = 0.0
        verified_moves = 0
        transport_error = None
        with HeadlessSimulation(args, []) as sim:
            sim.request("payload", payload={
                "type": "simulation_settings",
                "closedLoopMotorsEnabled": True,
                "solverIterations": autocal_solver_iterations(machine),
            })
            sim.apply_parameters([anchors_command, m666_command])
            _gcode(sim, "G92 X0 Y0 Z0")
            # Apply initial F1 tension before recording origin, verifying transport on both moves.
            for label, cmd, wait_s in (
                ("initial tension Z1", "G1 Z1 F3000\nM400", 0.5),
                ("initial tension Z0", "G1 Z0 F3000\nM400", 3.0),
            ):
                res, mismatch, err = _send_verified_move(sim, cmd, num_axes, label, motor_ids=motor_ids)
                if err is not None:
                    transport_error = err
                    break
                verified_moves += 1
                max_step_mismatch = max(max_step_mismatch, mismatch)
                state = sim.request("advance", seconds=wait_s)
                while state["queue_length"]:
                    state = sim.request("advance", seconds=state["queue_length"] * state["dt_s"] + 0.1)
            if transport_error is None:
                origin = _position_mm(sim)
                true_anchors = np.array(list(truth.values()), dtype=float)
                frame, _ = convention_frame(true_anchors)
                rotation, *_ = np.linalg.lstsq(true_anchors, frame, rcond=None)
                previous = np.zeros(3)
                for history, route in [
                    ("forward", F1_TARGETS),
                    ("reverse", [(0, 0, 0), *reversed(F1_TARGETS)]),
                    ("high-z approach", [(0, 0, 450), F1_TARGETS[0], (0, 0, 450), F1_TARGETS[1]]),
                ]:
                    for target in route:
                        delta = np.asarray(target, dtype=float) - previous
                        distance = float(np.linalg.norm(delta))
                        segments = max(1, int(np.ceil(distance / 40.0)))
                        for step in range(1, segments + 1):
                            x, y, z = previous + delta * step / segments
                            res, mismatch, err = _send_verified_move(
                                sim,
                                f"G1 X{x:.4f} Y{y:.4f} Z{z:.4f} F6000\nM400",
                                num_axes,
                                f"{history} target={target} seg {step}/{segments}",
                                motor_ids=motor_ids,
                            )
                            if err is not None:
                                transport_error = err
                                break
                            verified_moves += 1
                            max_step_mismatch = max(max_step_mismatch, mismatch)
                            n_mot = len((res.get("result") or {}).get("motion") or [])
                            state = sim.request(
                                "advance",
                                seconds=max(n_mot * 0.002 + 0.1, distance / segments / 100.0 + 0.2),
                            )
                            while state["queue_length"]:
                                state = sim.request("advance", seconds=state["queue_length"] * state["dt_s"] + 0.1)
                        if transport_error is not None:
                            break
                        sim.request("advance", seconds=1.0)
                        actual = (_position_mm(sim) - origin) @ rotation
                        settled.append({
                            "history": history,
                            "target_mm": list(target),
                            "actual_mm": actual.tolist(),
                            "error_mm": float(np.linalg.norm(actual - target)),
                        })
                        previous = np.asarray(target, dtype=float)
                    if transport_error is not None:
                        break
        if transport_error is not None:
            last_transport_err = transport_error
            continue
        if verified_moves == 0:
            last_transport_err = "No verified motion segments recorded"
            continue
        targets = [row for row in settled if tuple(row["target_mm"]) in F1_TARGETS]
        errors = [row["error_mm"] for row in targets]
        aligned = np.linalg.norm(rigid_error(
            np.array([row["actual_mm"] for row in targets]),
            np.array([row["target_mm"] for row in targets]),
        ), axis=1)
        return {
            "flex_mode": "F1",
            "m666_command_applied": m666_command,
            "stiffness_n": float(stiffness_n),
            "motion_transport_verified": True,
            "verified_moves": verified_moves,
            "max_transport_step_mismatch": round(float(max_step_mismatch), 3),
            "attempts": attempt + 1,
            "rms_mm": float(np.sqrt(np.mean(np.square(errors)))),
            "max_mm": float(max(errors)),
            "rigid_aligned_rms_mm": float(np.sqrt(np.mean(aligned ** 2))),
            "rigid_aligned_max_mm": float(max(aligned)),
        }
    return {
        "flex_mode": "F1",
        "m666_command_applied": m666_command,
        "stiffness_n": float(stiffness_n),
        "motion_transport_verified": False,
        "transport_error": last_transport_err or "Motion transport verification failed",
        "attempts": max_attempts,
        "rms_mm": None,
        "max_mm": None,
        "rigid_aligned_rms_mm": None,
        "rigid_aligned_max_mm": None,
    }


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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--base-machine", default="hangprinter_5_pulley_reduced")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--stiffness-scale", type=float, default=0.9)
    parser.add_argument("--hysteresis", type=float, default=0.0)
    parser.add_argument("--hysteresis-recovery-s", type=float, default=90.0)
    parser.add_argument("--friction-scale", type=float, default=1.0)
    parser.add_argument("--stiction-speed", type=float, default=None)
    parser.add_argument("--bearing-friction", type=float, default=0.0)
    parser.add_argument("--cogging-scale", type=float, default=None)
    parser.add_argument("--eval-f1", action="store_true")
    parser.add_argument("--autocal-arg", action="append", default=[], help="Extra flag/token passed to autocal.main")
    args = parser.parse_args()

    args.directory.mkdir(parents=True, exist_ok=True)
    scene_path, truth = _prepare_custom_scene(
        args.base_machine,
        args.directory,
        seed=args.seed,
        stiffness_scale=args.stiffness_scale,
        hysteresis=args.hysteresis,
        hysteresis_recovery_s=args.hysteresis_recovery_s,
        friction_scale=args.friction_scale,
        stiction_speed=args.stiction_speed,
        bearing_friction=args.bearing_friction,
        cogging_scale=args.cogging_scale,
    )
    os.environ["HP_SIM5_AUTOCAL_SCENE"] = str(scene_path)
    dataset_path = args.directory / "sweeps.json"
    _write_json(args.directory / "truth.json", {
        "base_machine": args.base_machine,
        "seed": args.seed,
        "stiffness_scale": args.stiffness_scale,
        "hysteresis": args.hysteresis,
        "hysteresis_recovery_s": args.hysteresis_recovery_s,
        "friction_scale": args.friction_scale,
        "stiction_speed": args.stiction_speed,
        "bearing_friction": args.bearing_friction,
        "cogging_scale": args.cogging_scale,
        "truth_anchors_mm": truth,
    })

    # Unchanged stopping criteria (--patience 8, default precision/good-fit thresholds).
    command = [
        "--headless-sim",
        "--machine-type", args.base_machine,
        "--dataset", str(dataset_path),
        "--recording-mode", "none",
        "--patience", "8",
        *args.autocal_arg,
    ]
    started = time.monotonic()
    rc = autocal.main(command)
    wall_s = time.monotonic() - started
    if rc:
        raise SystemExit(rc)

    data = json.loads(dataset_path.read_text(encoding="utf-8"))
    manifest = json.loads((dataset_path.with_suffix(".headless") / "manifest.json").read_text(encoding="utf-8"))
    bench = benchmark_metrics(dataset_path, REPO_ROOT, truth_mm=truth)

    truth_arr = np.asarray(list(truth.values()), dtype=float)
    nom_arr = np.asarray(list(nominal_anchors(args.base_machine).values()), dtype=float)
    s0 = float((data.get("config") or {}).get("m666_before_data_collection", {}).get("S", 20000.0))
    ea_true = s0 * float(args.stiffness_scale)
    m669_final = (manifest.get("firmware_final") or {}).get("M669")
    m666_final = (manifest.get("firmware_final") or {}).get("M666")
    ea_est = _parse_m666_s(m666_final)

    # Parse live applied anchors for per-anchor breakdown & sysid summary.
    from autocal.tools.anchor_errors import anchor_errors
    live_anc = np.asarray(anchor_errors(
        (manifest.get("firmware_initial") or {}).get("M669") or m669_final,
        m669_final,
    )["fitted_mm"], dtype=float)
    live_anc_stats = _anchor_error_summary(live_anc, truth_arr)

    # System identification on recorded traces (using live fitted anchors).
    sysid = identify_compliance_system(data, live_anc)

    # Live sweep-level friction sensitivity summary.
    ll = dataset_line_lengths(data)
    st_live = dataset_stretch(data, spring_k_multiplier=(ea_est / s0 if ea_est else 1.0))
    sens_summary = None
    if st_live is not None:
        sens = point_friction_sensitivity(live_anc, ll["lengths_mm"], np.zeros(len(truth_arr)), st_live)
        sens_summary = {
            "sensor_force_min_n": float(np.min(sens["sensor_force_n"])),
            "sensor_force_p10_n": float(np.percentile(sens["sensor_force_n"], 10.0)),
            "sensor_force_median_n": float(np.median(sens["sensor_force_n"])),
            "tension_amp_median": float(np.median(sens["tension_amplification"])),
            "tension_amp_max": float(np.max(sens["tension_amplification"])),
            "stretch_sens_max_mm_per_n": float(np.max(sens["stretch_sensitivity_mm_per_n"])),
        }

    # Extract final live rms_mm and sensor_force_offset_n from full_auto_log.jsonl.
    rows = [json.loads(line) for line in dataset_path.with_suffix(".full_auto_log.jsonl").read_text().splitlines() if line.strip()]
    fit_rows = [r for r in rows if "selected_run" in r]
    live_rms_mm = None
    live_sensor_force_offset_n = None
    if fit_rows:
        last_fit = fit_rows[-1]
        sel = next((r for r in last_fit["runs"] if r["id"] == last_fit["selected_run"]), None)
        if sel:
            metrics = sel.get("metrics", {})
            live_rms_mm = metrics.get("pose_fit_rms_mm")
            live_sensor_force_offset_n = metrics.get("sensor_force_offset_n")
    probe_sweeps = [
        s for s in data.get("sweeps", [])
        if isinstance((s.get("metadata") or {}).get("compliance_probes"), list)
        and len((s.get("metadata") or {}).get("compliance_probes")) > 0
    ]
    num_probe_cycles = sum(len((s.get("metadata") or {}).get("compliance_probes", [])) for s in probe_sweeps)

    summary_rows = [r for r in rows if r.get("event") == "summary"]
    m669_cmd = (summary_rows[-1].get("m669") if summary_rows else None) or _format_m669_command(live_anc, list(truth.keys()))
    m666_cmd = (summary_rows[-1].get("m666") if summary_rows else None) or m666_final

    f1_live = None
    if args.eval_f1 and m669_cmd and ea_est:
        f1_live = _evaluate_f1(
            args.directory / "f1_live.json",
            args.base_machine,
            truth,
            m669_cmd,
            ea_est,
            m666_cmd,
        )

    # Explicitly separated ORACLE offline refit using true physical EA (diagnostic only).
    oracle_fit = fit_pose_least_squares(
        data,
        nom_arr,
        fit_home_offsets=True,
        home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
        spring_k_multiplier=float(args.stiffness_scale),
        fit_sensor_force_offset=False,
    )
    oracle_fit_df = fit_pose_least_squares(
        data,
        nom_arr,
        fit_home_offsets=True,
        home_offset_prior_sigma_mm=HOME_OFFSET_PRIOR_SIGMA_MM,
        spring_k_multiplier=float(args.stiffness_scale),
        fit_sensor_force_offset=True,
    )

    result = {
        "scenario": {
            "base_machine": args.base_machine,
            "seed": args.seed,
            "stiffness_scale": args.stiffness_scale,
            "ea_true_n": ea_true,
            "hysteresis": args.hysteresis,
            "hysteresis_recovery_s": args.hysteresis_recovery_s,
            "friction_scale": args.friction_scale,
            "stiction_speed": args.stiction_speed,
            "bearing_friction": args.bearing_friction,
            "cogging_scale": args.cogging_scale,
            "autocal_args": args.autocal_arg,
        },
        "live": {
            "stop_reason": manifest.get("stop_reason"),
            "num_sweeps": len(data.get("sweeps", [])),
            "num_probed_sweeps": len(probe_sweeps),
            "num_probe_cycles": num_probe_cycles,
            "num_points": sum(len(s.get("data_points", [])) for s in data.get("sweeps", [])),
            "total_sim_s": bench.get("total_sim_s"),
            "convergence_sim_s": bench.get("convergence_sim_s"),
            "precision_mm": bench.get("precision_mm"),
            "wall_s": round(wall_s, 2),
            "rms_residual_mm": live_rms_mm,
            "sensor_force_offset_n": live_sensor_force_offset_n,
            "accuracy_mm": bench.get("accuracy_mm"),
            "anchor_errors": live_anc_stats,
            "m666_s_est_n": ea_est,
            "m666_s_err_pct": (None if ea_est is None else round(100.0 * (ea_est - ea_true) / ea_true, 2)),
            "friction_sensitivity": sens_summary,
            "f1_cartesian": f1_live,
            "system_identification": sysid,
        },
        "oracle_refit_true_ea": {
            "note": "Offline diagnostic refit at true physical EA (not used during live run).",
            "ea_true_n": ea_true,
            "rms_residual_mm": float(oracle_fit["rms_mm"]),
            "anchor_errors": _anchor_error_summary(oracle_fit["anchors"], truth_arr),
            "home_offsets_mm": [round(float(v), 4) for v in oracle_fit["home_offsets_mm"]],
            "with_sensor_force_offset": {
                "sensor_force_offset_n": float(oracle_fit_df["sensor_force_offset_n"]),
                "rms_residual_mm": float(oracle_fit_df["rms_mm"]),
                "anchor_errors": _anchor_error_summary(oracle_fit_df["anchors"], truth_arr),
                "home_offsets_mm": [round(float(v), 4) for v in oracle_fit_df["home_offsets_mm"]],
            },
        },
    }
    _write_json(args.directory / "result.json", result)
    print(json.dumps({
        "live_summary": {
            k: result["live"][k]
            for k in ("stop_reason", "num_sweeps", "total_sim_s", "rms_residual_mm", "accuracy_mm", "m666_s_est_n", "m666_s_err_pct")
        },
        "live_rms_anchor_mm": live_anc_stats["rms_anchor_mm"],
        "oracle_rms_anchor_mm": result["oracle_refit_true_ea"]["anchor_errors"]["rms_anchor_mm"],
        "oracle_df_rms_anchor_mm": result["oracle_refit_true_ea"]["with_sensor_force_offset"]["anchor_errors"]["rms_anchor_mm"],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
