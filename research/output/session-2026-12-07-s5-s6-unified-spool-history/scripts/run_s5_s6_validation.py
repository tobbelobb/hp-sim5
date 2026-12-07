#!/usr/bin/env python3
"""Reproducible validation benchmark suite for S5/S6 unified spool material history."""
import copy
from fractions import Fraction
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
OUT_DIR = Path(__file__).resolve().parents[1]
EVIDENCE_PATH = OUT_DIR / "evidence" / "validation_summary.json"
EVIDENCE_PATH.parent.mkdir(parents=True, exist_ok=True)

sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "klipper/klippy"))
sys.path.insert(0, str(ROOT / "flex-compensation-dev/hangprinter-flex-compensation"))

import chelper  # noqa: E402
from autocal.flex import FlexModel, SpoolStack, spool_trace_corrections  # noqa: E402
from autocal.pose_fit import (  # noqa: E402
    _config_anchors,
    _spool_trace,
    consistency_residuals,
    dataset_line_lengths,
    dataset_spool_corrections,
    dataset_spool_force_summary,
    dataset_stretch,
    fit_pose_least_squares,
    trace_spool_tensions,
)
from autocal.swivel_pulley import swivel_geometry_from_m669  # noqa: E402
from autocal.tools.imperfect_machine import convention_frame  # noqa: E402
from kinematics.winch import WinchFlexHelper  # noqa: E402
from scripts.build_test_artifacts import local_rrf_build, rrf_simulator  # noqa: E402

HEADER_DIR = ROOT / "klipper/klippy/chelper"
FFI, LIB = chelper.get_ffi()


def _doubles(values):
    return FFI.new("double[]", [float(v) for v in np.ravel(values)])


def _parse_rrf_config(path: Path) -> dict:
    """Parse M669/M666 fields from a Hangprinter RRF config file."""
    text = path.read_text()

    def _floats(s):
        return [float(x) for x in s.split(":")]

    anchors_map = {}
    swivel_r = []
    swivel_v = []
    anchor_letters = ("A", "B", "C", "D", "I", "J", "L", "O")
    num_anchors = 4
    anchor_mode = 0
    radius = None
    flattening = 0.0
    strained = 0
    ea = 20000.0
    mass = 0.081
    ma = []
    lines_axis = []
    gear_l = []
    gear_h = []
    full_steps = []
    min_f = []
    max_f = []
    guy = []
    home_t = []
    init_st = []
    attach = []

    for raw_line in text.splitlines():
        line = raw_line.split(";", 1)[0].strip()
        if not line:
            continue
        if line.startswith("M669 "):
            for tok in line.split()[1:]:
                k, v = tok[0], tok[1:]
                if k == "N":
                    num_anchors = int(v)
                elif k in anchor_letters and ":" in v:
                    anchors_map[k] = _floats(v)
                elif k == "R":
                    swivel_r = _floats(v)
                elif k == "V":
                    swivel_v = _floats(v)
        elif line.startswith("M666 "):
            for tok in line.split()[1:]:
                k, v = tok[0], tok[1:]
                if k == "A":
                    anchor_mode = int(v)
                elif k == "K":
                    flattening = float(v)
                elif k == "V":
                    strained = int(float(v))
                elif k == "R":
                    radius = _floats(v)
                elif k == "U":
                    ma = [int(round(x)) for x in _floats(v)]
                elif k == "N":
                    lines_axis = [int(round(x)) for x in _floats(v)]
                elif k == "L":
                    gear_l = _floats(v)
                elif k == "H":
                    gear_h = _floats(v)
                elif k == "J":
                    full_steps = _floats(v)
                elif k == "W":
                    mass = float(v)
                elif k == "S":
                    ea = float(v)
                elif k == "I":
                    min_f = _floats(v)
                elif k == "X":
                    max_f = _floats(v)
                elif k == "Y":
                    guy = _floats(v)
                elif k == "T":
                    home_t = _floats(v)
                elif k == "Z":
                    init_st = _floats(v)
                elif k == "E":
                    attach = _floats(v)

    ordered_keys = [k for k in anchor_letters if k in anchors_map][:num_anchors]
    anchors = np.array([anchors_map[k] for k in ordered_keys], dtype=float)
    attach_arr = (
        np.array(attach, dtype=float).reshape(num_anchors, 3)
        if attach else np.zeros((num_anchors, 3), dtype=float)
    )
    swivel_radii = np.array(swivel_r, dtype=float) if swivel_r else np.zeros(num_anchors)
    swivel_axes = (
        np.array(swivel_v, dtype=float).reshape(num_anchors, 3)
        if swivel_v else np.tile([0.0, 0.0, 1.0], (num_anchors, 1))
    )
    ma_arr = np.array(ma or [1] * num_anchors, dtype=int)
    n_arr = np.array(lines_axis or [1] * num_anchors, dtype=int)
    r_arr = np.array(radius or [30.0] * num_anchors, dtype=float)
    gl_arr = np.array(gear_l or [20.0] * num_anchors, dtype=float)
    gh_arr = np.array(gear_h or [20.0] * num_anchors, dtype=float)
    fs_arr = np.array(full_steps or [200.0] * num_anchors, dtype=float)
    steps_per_rev = fs_arr * 16.0 * gh_arr / gl_arr
    # Note config_copacabana uses cube_corner (3); M666 K>0, V=1 is shipped on all 4 configs.
    return {
        "num_anchors": num_anchors,
        "anchor_mode": anchor_mode,
        "anchors": anchors,
        "attachments": attach_arr,
        "swivel_radii": swivel_radii,
        "swivel_axes": swivel_axes,
        "flattening": flattening,
        "strained": strained,
        "ea": ea,
        "mass": mass,
        "ma": ma_arr,
        "lines_per_axis": n_arr,
        "spool_radii": r_arr,
        "steps_per_rev": steps_per_rev,
        "min_force": np.array(min_f or [3.0] * num_anchors, dtype=float),
        "max_force": np.array(max_f or [120.0] * num_anchors, dtype=float),
        "guy": np.array(guy or [0.0] * num_anchors, dtype=float),
        "home_tension": np.array(home_t or [0.0] * num_anchors, dtype=float),
        "initial_storage_tension": np.array(init_st or [0.0] * num_anchors, dtype=float),
    }


def _build_wf(cfg: dict, *, flattening=None, strained=None, home_tension=None, initial_storage_tension=None):
    n = cfg["num_anchors"]
    fl = cfg["flattening"] if flattening is None else flattening
    st = cfg["strained"] if strained is None else strained
    ht = cfg["home_tension"] if home_tension is None else np.asarray(home_tension, float)
    st_t = cfg["initial_storage_tension"] if initial_storage_tension is None else np.asarray(initial_storage_tension, float)
    wf = FFI.gc(LIB.winch_flex_alloc(), LIB.winch_flex_free)
    LIB.winch_flex_configure(
        wf, n, _doubles(cfg["anchors"]), _doubles(cfg["attachments"]),
        0.0, cfg["mass"], cfg["ea"],
        _doubles(cfg["min_force"]), _doubles(cfg["max_force"]), _doubles(cfg["guy"]),
        1, 0, 0,
        FFI.new("int[]", cfg["ma"].tolist()),
        FFI.new("int[]", cfg["lines_per_axis"].tolist()),
        fl, st,
    )
    LIB.winch_flex_set_swivels(
        wf, _doubles(cfg["swivel_radii"]), _doubles(cfg["swivel_axes"]), _doubles(ht)
    )
    LIB.winch_flex_set_initial_storage_tension(wf, _doubles(st_t))
    LIB.winch_flex_set_anchor_mode(wf, cfg["anchor_mode"])
    LIB.winch_flex_set_enabled(wf, 1)
    for i in range(n):
        rot_dist = 2.0 * math.pi * cfg["spool_radii"][i] / max(cfg["ma"][i], 1)
        LIB.winch_flex_set_spool_params(wf, i, rot_dist, cfg["steps_per_rev"][i])
    return wf


def _exact_inst_motor_mm(wf_rigid_no_home, cfg, model: FlexModel, pt, home_flex_mm):
    """Exact pre-fix instantaneous storage command: rest_payout / rho(F_now) for both wind and unwind."""
    n = cfg["num_anchors"]
    dists = FFI.new("double[]", n)
    flex_zh = FFI.new("double[]", n)
    LIB.winch_flex_calc_arrays(wf_rigid_no_home, float(pt[0]), float(pt[1]), float(pt[2]), dists, flex_zh)
    orig = FFI.new("double[]", n)
    orig_f = FFI.new("double[]", n)
    LIB.winch_flex_calc_arrays(wf_rigid_no_home, 0.0, 0.0, 0.0, orig, orig_f)
    d_arr = np.array(list(dists), dtype=float)
    o_arr = np.array(list(orig), dtype=float)
    f_zh = np.array(list(flex_zh), dtype=float)
    ma = cfg["ma"].astype(float)
    strands = cfg["lines_per_axis"].astype(float)
    spring_len = np.maximum(d_arr * ma + cfg["guy"], 1e-9)
    forces = np.maximum(0.0, -f_zh * (cfg["ea"] * (ma ** 2) * strands) / spring_len)
    rest_payout = (d_arr - o_arr) + (f_zh + home_flex_mm)
    rho_now = model.spool_rho_matrix(forces[None, :])[0]
    return rest_payout / rho_now


def study_a_machine_printing_and_lifecycle():
    """Quantify instantaneous vs S5/S6 printing, rehoming, and restart errors across real machine configs."""
    configs = {
        "hp3": ROOT / "RRF/run/vsd/sys/config_hp3.g",
        "hp4": ROOT / "RRF/run/vsd/sys/config_hp4.g",
        "hp5r": ROOT / "RRF/run/vsd/sys/config_hp5_pulley_reduced.g",
        "copacabana": ROOT / "RRF/run/vsd/sys/config_copacabana.g",
    }
    waypoints = np.array([
        [0.0, 0.0, 0.0],
        [450.0, -340.0, 140.0],
        [-420.0, 400.0, 320.0],
        [320.0, 260.0, 110.0],
        [-300.0, -320.0, 220.0],
        [200.0, -180.0, 90.0],
        [0.0, 0.0, 0.0],
    ], dtype=float)

    def _subdivide_path(pts, step_mm=5.0):
        out = []
        for p0, p1 in zip(pts[:-1], pts[1:]):
            d = float(np.linalg.norm(p1 - p0))
            k = max(1, int(math.ceil(d / step_mm)))
            for j in range(1, k + 1):
                out.append(p0 + (j / k) * (p1 - p0))
        return np.array(out, dtype=float)

    dense_pts = _subdivide_path(waypoints, 5.0)
    out = {}

    for name, path in configs.items():
        cfg = _parse_rrf_config(path)
        n = cfg["num_anchors"]
        wf_span_zh = _build_wf(cfg, flattening=0.0, strained=0, home_tension=np.zeros(n))
        orig_d = FFI.new("double[]", n)
        orig_f = FFI.new("double[]", n)
        LIB.winch_flex_calc_arrays(wf_span_zh, 0.0, 0.0, 0.0, orig_d, orig_f)
        orig_arr = np.array(list(orig_d), dtype=float)

        # Test both shipped K/T/Z and high-flattening/decoupled preloaded scenarios.
        variants = [("shipped", cfg["flattening"], cfg["home_tension"], cfg["initial_storage_tension"])]
        if name in ("hp4", "hp5r"):
            variants.append(("stressed_K0.05_T40_Z15", 0.05, np.full(n, 40.0), np.full(n, 15.0)))
        elif name == "copacabana":
            variants.append(("stressed_K0.25", 0.25, cfg["home_tension"], cfg["initial_storage_tension"]))
            variants.append(("decoupled_K0.25_T_home_Z0", 0.25, cfg["home_tension"], np.zeros(n)))

        cfg_out = {}
        for var_name, fl_val, ht_val, st_val in variants:
            wf_hist = _build_wf(cfg, flattening=fl_val, strained=1, home_tension=ht_val, initial_storage_tension=st_val)
            wf_conf = (
                _build_wf(cfg, flattening=fl_val, strained=1, home_tension=ht_val, initial_storage_tension=ht_val)
                if var_name == "decoupled_K0.25_T_home_Z0" else None
            )
            ma = cfg["ma"].astype(float)
            strands = cfg["lines_per_axis"].astype(float)
            home_flex_mm = ht_val * (orig_arr * ma + cfg["guy"]) / (cfg["ea"] * (ma ** 2) * strands)
            model = FlexModel.from_m666({
                "S": cfg["ea"], "U": cfg["ma"].tolist(), "N": cfg["lines_per_axis"].tolist(),
                "Y": cfg["guy"].tolist(), "R": cfg["spool_radii"].tolist(),
                "K": fl_val, "V": 1, "T": ht_val.tolist(), "Z": st_val.tolist(),
            }, num_axes=n)
            tq = FFI.gc(LIB.trapq_alloc(), LIB.trapq_free)
            sk_hist = [FFI.gc(LIB.winch_stepper_alloc(wf_hist, i), LIB.free) for i in range(n)]
            sk_conf = (
                [FFI.gc(LIB.winch_stepper_alloc(wf_conf, i), LIB.free) for i in range(n)]
                if wf_conf is not None else None
            )

            # Feed full path into hist timeline incrementally along waypoints.
            axis_errs = []
            pose_errs = []
            conf_axis_errs = []
            conf_pose_errs = []
            t_cur = 1.0
            prev = np.zeros(3)
            out_pos = FFI.new("double[3]")
            out_cost = FFI.new("double[1]")
            out_iters = FFI.new("int[1]")

            for idx_pt, pt in enumerate(dense_pts):
                m_inst = _exact_inst_motor_mm(wf_span_zh, cfg, model, pt, home_flex_mm)
                dx, dy, dz = pt - prev
                dist = float(math.hypot(dx, math.hypot(dy, dz)))
                dur = max(dist / 200.0, 0.01)
                if dist > 0:
                    LIB.trapq_append(tq, t_cur, 0.0, dur, 0.0,
                                     prev[0], prev[1], prev[2],
                                     dx / dist, dy / dist, dz / dist, 200.0, 200.0, 0.0)
                t_cur += dur
                LIB.winch_flex_prepare_flush(wf_hist, tq, t_cur, 0.0)
                if wf_conf is not None:
                    LIB.winch_flex_prepare_flush(wf_conf, tq, t_cur, 0.0)
                prev = pt.copy()
                m_hist = np.array([LIB.itersolve_calc_position_from_coord(sk, *pt) for sk in sk_hist])

                diff = m_inst - m_hist
                axis_errs.append(diff)
                if idx_pt % 20 == 0 or idx_pt == len(dense_pts) - 1:
                    ok = LIB.winch_forward_solve(
                        wf_hist, FFI.new("double[]", m_inst.tolist()),
                        FFI.new("double[3]", pt.tolist()),
                        1e-3, 1e-3, 3, 30, out_pos, out_cost, out_iters,
                    )
                    if ok:
                        pose_errs.append(float(np.linalg.norm(np.array(list(out_pos)) - pt)))
                if sk_conf is not None:
                    m_conf = np.array([LIB.itersolve_calc_position_from_coord(sk, *pt) for sk in sk_conf])
                    conf_axis_errs.append(m_conf - m_hist)
                    if idx_pt % 20 == 0 or idx_pt == len(dense_pts) - 1:
                        ok_c = LIB.winch_forward_solve(
                            wf_hist, FFI.new("double[]", m_conf.tolist()),
                            FFI.new("double[3]", pt.tolist()),
                            1e-3, 1e-3, 3, 30, out_pos, out_cost, out_iters,
                        )
                        if ok_c:
                            conf_pose_errs.append(float(np.linalg.norm(np.array(list(out_pos)) - pt)))

            axis_errs = np.array(axis_errs, dtype=float)
            axis_rms = float(np.sqrt(np.mean(axis_errs ** 2)))
            axis_max = float(np.max(np.abs(axis_errs)))
            pose_rms = float(np.sqrt(np.mean(np.square(pose_errs)))) if pose_errs else 0.0
            pose_max = float(max(pose_errs)) if pose_errs else 0.0

            # Re-initializing at origin without explicit M666 D1 / WINCH_RESET_SPOOL_HISTORY after
            # physically resetting drums (stale coils) vs after explicit drum reset (0 error):
            wf_excursion = _build_wf(cfg, flattening=fl_val, strained=1, home_tension=ht_val, initial_storage_tension=st_val)
            tq_ex = FFI.gc(LIB.trapq_alloc(), LIB.trapq_free)
            LIB.trapq_append(tq_ex, 1.0, 0.0, 2.0, 0.0, 0.0, 0.0, 0.0,
                             450.0 / 581.1, -340.0 / 581.1, 140.0 / 581.1, 290.55, 290.55, 0.0)
            LIB.winch_flex_prepare_flush(wf_excursion, tq_ex, 3.0, 0.0)
            # Rehome back without calling reset vs with reset on next leg (-200, -200, 150)
            p_check = np.array([-300.0, 320.0, 240.0])
            d1, f1 = FFI.new("double[]", n), FFI.new("double[]", n)
            LIB.winch_flex_calc_arrays(wf_excursion, *p_check, d1, f1)
            m_dirty = np.array(list(f1))
            LIB.winch_flex_reset_physics_state(wf_excursion)
            d0, f0 = FFI.new("double[]", n), FFI.new("double[]", n)
            LIB.winch_flex_calc_arrays(wf_excursion, *p_check, d0, f0)
            m_clean = np.array(list(f0))
            rehome_unreset_max_mm = float(np.max(np.abs(m_dirty - m_clean)))

            # Interrupted partial move rollback error (aborted at midpoint vs reset):
            LIB.winch_flex_save_checkpoint(wf_excursion, 0.0)
            LIB.winch_flex_commit_pose(wf_excursion, 450.0, -340.0, 140.0)
            LIB.winch_flex_calc_arrays(wf_excursion, *p_check, d1, f1)
            m_overshot = np.array(list(f1))
            LIB.winch_flex_reconcile_pose(wf_excursion, 180.0, -136.0, 56.0, 1)
            LIB.winch_flex_calc_arrays(wf_excursion, *p_check, d0, f0)
            m_reconciled = np.array(list(f0))
            interrupted_unreconciled_max_mm = float(np.max(np.abs(m_overshot - m_reconciled)))

            cfg_out[var_name] = {
                "flattening_mm2_per_n": fl_val,
                "home_tension_mean_n": float(np.mean(ht_val)),
                "initial_storage_tension_mean_n": float(np.mean(st_val)),
                "axis_rms_mm": axis_rms,
                "axis_max_mm": axis_max,
                "cartesian_rms_mm": pose_rms,
                "cartesian_max_mm": pose_max,
                "rehome_without_reset_max_mm": rehome_unreset_max_mm,
                "interrupted_without_reconcile_max_mm": interrupted_unreconciled_max_mm,
            }
            if conf_axis_errs:
                conf_axis_arr = np.array(conf_axis_errs, dtype=float)
                cfg_out[var_name].update({
                    "conflation_Z_equals_T_axis_rms_mm": float(np.sqrt(np.mean(conf_axis_arr ** 2))),
                    "conflation_Z_equals_T_axis_max_mm": float(np.max(np.abs(conf_axis_arr))),
                    "conflation_Z_equals_T_cartesian_rms_mm": float(np.sqrt(np.mean(np.square(conf_pose_errs)))) if conf_pose_errs else 0.0,
                    "conflation_Z_equals_T_cartesian_max_mm": float(max(conf_pose_errs)) if conf_pose_errs else 0.0,
                })
        out[name] = cfg_out
    return out


def study_b_closed_loop_sim_tracking():
    """Drive native Rust physics engine (copacabana.usda) using matched G1 H2 and native G1 RRF CAN captures."""
    binary = rrf_simulator()
    cfg_path = ROOT / "RRF/run/vsd/sys/config_copacabana.g"
    cfg = _parse_rrf_config(cfg_path)
    n = cfg["num_anchors"]
    waypoints = [
        [0.35, -0.28, 0.12],
        [-0.32, 0.34, 0.26],
        [0.22, 0.18, 0.09],
        [0.0, 0.0, 0.0],
    ]
    waypoints_mm = [[c * 1000.0 for c in p] for p in waypoints]

    def _run_rrf_can(gcode: str, tag: str, out_dir: Path) -> Path:
        vsd = out_dir / tag
        shutil.copytree(ROOT / "RRF/run/vsd/sys", vsd / "sys")
        (vsd / "gcodes").mkdir()
        (vsd / "logs").mkdir()
        (vsd / "gcodes/test.gcode").write_text(gcode + "\n")
        subprocess.run(
            [str(binary), "--vsd", str(vsd), "--gcode", "gcodes/test.gcode",
             "-c", "sys/config_copacabana.g", "--can-log", "logs/can.csv"],
            text=True, capture_output=True, timeout=60, check=True,
        )
        return vsd / "logs/can.csv"

    def _segmented_h2_gcode(sample_fn) -> str:
        gcode = "M666 K0 V0 Q0\nG28\nM666 F0\n"
        prev_mm = np.zeros(3)
        for tgt_mm in waypoints_mm:
            tgt = np.array(tgt_mm)
            dist = float(np.linalg.norm(tgt - prev_mm))
            sub = max(1, int(math.ceil(dist / 20.0)))
            for j in range(1, sub + 1):
                pk = prev_mm + (j / sub) * (tgt - prev_mm)
                m_cmd = sample_fn(pk)
                axes_str = " ".join(f"{ax}{val:.6f}" for ax, val in zip("XYZUVWAB", m_cmd))
                gcode += f"G1 H2 {axes_str} F6000\n"
            gcode += "M400\nG4 P250\n"
            prev_mm = tgt
        return gcode

    def _run_replay(kr_m_per_n: float, case_specs: list, *, override_initial_storage_tension=None) -> dict:
        payload = {
            "scenePath": str(ROOT / "public/usd_scenes/copacabana.usda"),
            "configPath": str(cfg_path),
            "krMPerN": kr_m_per_n,
            "strained": True,
            "overrideInitialStorageTension": override_initial_storage_tension,
            "cases": case_specs,
        }
        sim_res = subprocess.run(
            ["node", str(OUT_DIR / "scripts/replay_rrf_in_sim.mjs")],
            input=json.dumps(payload), text=True, check=True, capture_output=True, timeout=180,
        )
        return json.loads(sim_res.stdout)

    results = {}
    with tempfile.TemporaryDirectory(dir="/tmp", prefix="rrf-s5-") as tmp_name:
        tmp = Path(tmp_name)
        wf_span_zh = _build_wf(cfg, flattening=0.0, strained=0, home_tension=np.zeros(n))
        wf_rigid = _build_wf(cfg, flattening=0.0, strained=0, home_tension=cfg["home_tension"])
        sk_rigid = [FFI.gc(LIB.winch_stepper_alloc(wf_rigid, i), LIB.free) for i in range(n)]
        orig_d = FFI.new("double[]", n)
        orig_f = FFI.new("double[]", n)
        LIB.winch_flex_calc_arrays(wf_span_zh, 0.0, 0.0, 0.0, orig_d, orig_f)
        orig_arr = np.array(list(orig_d), dtype=float)
        ma = cfg["ma"].astype(float)
        strands = cfg["lines_per_axis"].astype(float)
        home_flex_mm = cfg["home_tension"] * (orig_arr * ma + cfg["guy"]) / (cfg["ea"] * (ma ** 2) * strands)

        for fl_val in (0.015, 0.25):
            kr_m_per_n = fl_val / (1000.0 * cfg["spool_radii"][0])
            model = FlexModel.from_m666({
                "S": cfg["ea"], "U": cfg["ma"].tolist(), "N": cfg["lines_per_axis"].tolist(),
                "Y": cfg["guy"].tolist(), "R": cfg["spool_radii"].tolist(),
                "K": fl_val, "V": 1, "T": cfg["home_tension"].tolist(),
                "Z": cfg["initial_storage_tension"].tolist(),
            }, num_axes=n)
            wf_hist = _build_wf(
                cfg, flattening=fl_val, strained=1,
                home_tension=cfg["home_tension"],
                initial_storage_tension=cfg["initial_storage_tension"],
            )
            sk_hist = [FFI.gc(LIB.winch_stepper_alloc(wf_hist, i), LIB.free) for i in range(n)]

            def _sample_f0(pk):
                dists, fl = FFI.new("double[]", n), FFI.new("double[]", n)
                LIB.winch_flex_calc_arrays(wf_span_zh, float(pk[0]), float(pk[1]), float(pk[2]), dists, fl)
                return np.array(list(dists), dtype=float) - orig_arr

            def _sample_rigid(pk):
                return np.array([LIB.itersolve_calc_position_from_coord(sk, *pk) for sk in sk_rigid])

            def _sample_inst(pk):
                return _exact_inst_motor_mm(wf_span_zh, cfg, model, pk, home_flex_mm)

            def _sample_s5_s6(pk):
                LIB.winch_flex_commit_pose(wf_hist, float(pk[0]), float(pk[1]), float(pk[2]))
                return np.array([LIB.itersolve_calc_position_from_coord(sk, *pk) for sk in sk_hist])

            tag_pfx = f"k{str(fl_val).replace('.', '')}"
            h2_f0_csv = _run_rrf_can(_segmented_h2_gcode(_sample_f0), f"{tag_pfx}_h2_f0", tmp)
            h2_rigid_csv = _run_rrf_can(_segmented_h2_gcode(_sample_rigid), f"{tag_pfx}_h2_rigid", tmp)
            h2_inst_csv = _run_rrf_can(_segmented_h2_gcode(_sample_inst), f"{tag_pfx}_h2_inst", tmp)
            h2_s5_csv = _run_rrf_can(_segmented_h2_gcode(_sample_s5_s6), f"{tag_pfx}_h2_s5", tmp)
            matched_res = _run_replay(kr_m_per_n, [
                {"name": "uncompensated_f0", "csvPath": str(h2_f0_csv), "targetsM": waypoints},
                {"name": "rigid_drum_flex", "csvPath": str(h2_rigid_csv), "targetsM": waypoints},
                {"name": "instantaneous_storage", "csvPath": str(h2_inst_csv), "targetsM": waypoints},
                {"name": "unified_s5_s6", "csvPath": str(h2_s5_csv), "targetsM": waypoints},
            ])

            # Separate native Cartesian G1 suite (native RRF segmentation vs segmented H2):
            g_common = f"M666 K{fl_val} V1 Q0\nG28\nM666 F1\n"
            g_rigid = "M666 K0 V0 Q0\nG28\nM666 F1\n"
            g_f0 = "M666 K0 V0 Q0\nG28\nM666 F0\n"
            for x, y, z in waypoints_mm:
                seg = f"G1 X{x:.3f} Y{y:.3f} Z{z:.3f} F6000\nM400\nG4 P250\nM114\n"
                g_common += seg
                g_rigid += seg
                g_f0 += seg
            nat_f0_csv = _run_rrf_can(g_f0, f"{tag_pfx}_nat_f0", tmp)
            nat_rigid_csv = _run_rrf_can(g_rigid, f"{tag_pfx}_nat_rigid", tmp)
            nat_s5_csv = _run_rrf_can(g_common, f"{tag_pfx}_nat_s5", tmp)
            native_res = _run_replay(kr_m_per_n, [
                {"name": "uncompensated_f0", "csvPath": str(nat_f0_csv), "targetsM": waypoints},
                {"name": "rigid_drum_flex", "csvPath": str(nat_rigid_csv), "targetsM": waypoints},
                {"name": "unified_s5_s6", "csvPath": str(nat_s5_csv), "targetsM": waypoints},
            ])

            results[f"K_{fl_val}"] = {
                "matched_segmented_g1_h2": matched_res,
                "native_cartesian_g1": native_res,
            }

        # Decoupled G5 (T=home_tension) vs S6 (Z=0 N) at K=0.25: quantify error of conflating Z=T.
        kr_dec = 0.25 / (1000.0 * cfg["spool_radii"][0])
        wf_dec = _build_wf(
            cfg, flattening=0.25, strained=1,
            home_tension=cfg["home_tension"], initial_storage_tension=np.zeros(n),
        )
        sk_dec = [FFI.gc(LIB.winch_stepper_alloc(wf_dec, i), LIB.free) for i in range(n)]
        wf_conf = _build_wf(
            cfg, flattening=0.25, strained=1,
            home_tension=cfg["home_tension"], initial_storage_tension=cfg["home_tension"],
        )
        sk_conf = [FFI.gc(LIB.winch_stepper_alloc(wf_conf, i), LIB.free) for i in range(n)]

        def _sample_dec_z0(pk):
            LIB.winch_flex_commit_pose(wf_dec, float(pk[0]), float(pk[1]), float(pk[2]))
            return np.array([LIB.itersolve_calc_position_from_coord(sk, *pk) for sk in sk_dec])

        def _sample_conf_zt(pk):
            LIB.winch_flex_commit_pose(wf_conf, float(pk[0]), float(pk[1]), float(pk[2]))
            return np.array([LIB.itersolve_calc_position_from_coord(sk, *pk) for sk in sk_conf])

        h2_dec_csv = _run_rrf_can(_segmented_h2_gcode(_sample_dec_z0), "dec_h2_z0", tmp)
        h2_conf_csv = _run_rrf_can(_segmented_h2_gcode(_sample_conf_zt), "dec_h2_zt", tmp)
        dec_matched_res = _run_replay(kr_dec, [
            {"name": "decoupled_Z0", "csvPath": str(h2_dec_csv), "targetsM": waypoints},
            {"name": "conflated_Z_equals_T", "csvPath": str(h2_conf_csv), "targetsM": waypoints},
        ], override_initial_storage_tension=0.0)

        g_dec = "M666 K0.25 V1 Q0 Z0:0:0:0:0:0:0:0 D1\nG28\nM666 F1\n"
        g_conf = "M666 K0.25 V1 Q0\nG28\nM666 F1\n"
        for x, y, z in waypoints_mm:
            seg = f"G1 X{x:.3f} Y{y:.3f} Z{z:.3f} F6000\nM400\nG4 P250\nM114\n"
            g_dec += seg
            g_conf += seg
        nat_dec_csv = _run_rrf_can(g_dec, "dec_nat_z0", tmp)
        nat_conf_csv = _run_rrf_can(g_conf, "dec_nat_zt", tmp)
        dec_native_res = _run_replay(kr_dec, [
            {"name": "decoupled_Z0", "csvPath": str(nat_dec_csv), "targetsM": waypoints},
            {"name": "conflated_Z_equals_T", "csvPath": str(nat_conf_csv), "targetsM": waypoints},
        ], override_initial_storage_tension=0.0)

        results["decoupled_K_0.25_T_home_Z0"] = {
            "matched_segmented_g1_h2": dec_matched_res,
            "native_cartesian_g1": dec_native_res,
        }
    return results


def _fraction_lifo_reference(enc_seq, omr_seq, omr0: float) -> np.ndarray:
    """Exact rational (fractions.Fraction) LIFO spool storage reference without float roundoff or merges."""
    coils = []
    cur_e = Fraction(0)
    cur_r = Fraction(0)
    rho0 = Fraction(1) - Fraction(str(float(omr0)))
    corrs = []
    for e_val, o_val in zip(enc_seq, omr_seq):
        e = Fraction(str(float(e_val)))
        o = Fraction(str(float(o_val)))
        if o < 0:
            o = Fraction(0)
        elif o > Fraction("0.999999"):
            o = Fraction("0.999999")
        rho = Fraction(1) - o
        de = e - cur_e
        if de < 0:
            add_g = -de
            add_d = add_g * o
            cur_r += de * rho
            if coils and abs(coils[-1][1] / coils[-1][0] - o) <= Fraction(1, 10**6):
                coils[-1][0] += add_g
                coils[-1][1] += add_d
            else:
                coils.append([add_g, add_d])
        elif de > 0:
            rem = de
            while rem > 0 and coils:
                g, d = coils[-1]
                r = g - d
                if rem < g:
                    frac = (g - rem) / g
                    cur_r += r * (rem / g)
                    coils[-1][0] = g * frac
                    coils[-1][1] = d * frac
                    rem = Fraction(0)
                else:
                    cur_r += r
                    rem -= g
                    coils.pop()
            if rem > 0:
                cur_r += rem * rho0
        cur_e = e
        corrs.append(float(cur_r - cur_e))
    return np.array(corrs, dtype=float)


def study_c_capacity_merge_and_float32():
    """Unconfounded capacity, merge-policy, float32 representation, Fraction ref, and adversarial bound."""
    steps = 20000
    t = np.linspace(0.0, 40.0 * math.pi, steps)
    enc = -80.0 - 75.0 * np.sin(t) - 25.0 * np.cos(0.37 * t)
    forces = np.maximum(0.0, 60.0 + 55.0 * np.sin(3.1 * t) + 15.0 * np.cos(7.3 * t))
    omr = np.clip((forces / 20000.0 + 0.05 * forces / 900.0) / (1.0 + forces / 20000.0), 0.0, 0.999999)
    omr0 = float(omr[0])

    c_src = r'''
#include <stdio.h>
#include <stdlib.h>
#include "spool_history.h"
int main(void) {
    double omr0;
    if (scanf("%lf", &omr0) != 1) return 2;
    hp_spool_axis_state st;
    hp_spool_axis_init(&st, omr0, 1);
    double e, o;
    while (scanf("%lf %lf", &e, &o) == 2) {
        double r = hp_spool_commit_enc(&st, e, o);
        printf("%.17g\n", r - e);
    }
    return 0;
}
'''
    # Parameterized float32 (geom, rest) with IDENTICAL closest_rho merge and configurable CAP!
    c_rest_rep = r'''
#include <stdio.h>
#include <math.h>
#ifndef REST_CAP
#define REST_CAP 64
#endif
int main(void) {
    double omr0, cur_e = 0.0, cur_r = 0.0;
    if (scanf("%lf", &omr0) != 1) return 2;
    float cg[REST_CAP], cr[REST_CAP];
    int cnt = 0;
    double e, o;
    while (scanf("%lf %lf", &e, &o) == 2) {
        if (o < 0.0) o = 0.0;
        if (o > 0.999999) o = 0.999999;
        double rho = 1.0 - o;
        double de = e - cur_e;
        if (de < 0.0) {
            double add_g = -de, add_r = add_g * rho;
            cur_r += de * rho;
            if (cnt > 0 && fabs((1.0 - ((double)cr[cnt-1]/(double)cg[cnt-1])) - o) <= 1e-6) {
                cg[cnt-1] = (float)((double)cg[cnt-1] + add_g);
                cr[cnt-1] = (float)((double)cr[cnt-1] + add_r);
            } else if (cnt < REST_CAP) {
                cg[cnt] = (float)add_g; cr[cnt] = (float)add_r; cnt++;
            } else {
                int best = 0;
                double best_diff = 1e30;
                double prev_omr = 1.0 - ((double)cr[0] / (double)cg[0]);
                for (int k = 0; k + 1 < REST_CAP; ++k) {
                    double next_omr = 1.0 - ((double)cr[k+1] / (double)cg[k+1]);
                    double diff = fabs(prev_omr - next_omr);
                    if (diff < best_diff) { best_diff = diff; best = k; }
                    prev_omr = next_omr;
                }
                if (fabs(prev_omr - o) < best_diff) best = REST_CAP - 1;
                if (best + 1 == REST_CAP) {
                    cg[REST_CAP-1] = (float)((double)cg[REST_CAP-1] + add_g);
                    cr[REST_CAP-1] = (float)((double)cr[REST_CAP-1] + add_r);
                } else {
                    cg[best] = (float)((double)cg[best] + (double)cg[best+1]);
                    cr[best] = (float)((double)cr[best] + (double)cr[best+1]);
                    for (int k = best + 1; k + 1 < REST_CAP; ++k) { cg[k] = cg[k+1]; cr[k] = cr[k+1]; }
                    cg[REST_CAP-1] = (float)add_g; cr[REST_CAP-1] = (float)add_r;
                }
            }
        } else if (de > 0.0) {
            double rem = de;
            while (rem > 0.0 && cnt > 0) {
                double g = (double)cg[cnt-1], r = (double)cr[cnt-1];
                if (rem < g) {
                    double frac = (g - rem) / g;
                    cur_r += r * (rem / g);
                    cg[cnt-1] = (float)(g * frac); cr[cnt-1] = (float)(r * frac);
                    rem = 0.0;
                } else {
                    cur_r += r; rem -= g; cnt--;
                }
            }
            if (rem > 0.0) cur_r += rem * (1.0 - omr0);
        }
        cur_e = e;
        printf("%.17g\n", cur_r - cur_e);
    }
    return 0;
}
'''
    stdin_text = f"{omr0:.17g}\n" + "\n".join(f"{float(e):.17g} {float(o):.17g}" for e, o in zip(enc, omr)) + "\n"
    frac_steps = 2000
    frac_ref = _fraction_lifo_reference(enc[:frac_steps], omr[:frac_steps], omr0)

    cc = shutil.which("cc") or shutil.which("gcc")
    profile_results = {}
    double_capacity_ablation = {}
    repr_ablation = {}

    with tempfile.TemporaryDirectory(dir=ROOT / ".pytest_cache") as tmp_dir:
        tmp = Path(tmp_dir)
        (tmp / "test.c").write_text(c_src)
        (tmp / "rest.c").write_text(c_rest_rep)

        def _run_c(name, defs, src_file="test.c", inp=stdin_text):
            exe = tmp / name
            subprocess.run([cc, *defs, "-O2", "-I", str(HEADER_DIR), str(tmp / src_file), "-lm", "-o", str(exe)], check=True)
            res = subprocess.run([str(exe)], input=inp, text=True, check=True, capture_output=True)
            return np.array([float(x) for x in res.stdout.split()], dtype=float)

        # Unbounded double (cap=4096, 0 merges on this oscillatory trace) vs exact rational Fraction on first 2k steps:
        truth = _run_c("double4096", ["-DHP_SPOOL_MAX_COILS=4096"])
        frac_err = truth[:frac_steps] - frac_ref

        for cap in (4096, 256, 128, 64, 32, 16, 8):
            arr = truth if cap == 4096 else _run_c(f"double_{cap}", [f"-DHP_SPOOL_MAX_COILS={cap}"])
            err = arr - truth
            double_capacity_ablation[f"cap_{cap}"] = {
                "rms_mm": float(np.sqrt(np.mean(err ** 2))),
                "max_mm": float(np.max(np.abs(err))),
                "final_mm": float(abs(err[-1])),
            }

        for name, defs in [
            ("float256", ["-DHP_SPOOL_MAX_COILS=256", "-DHP_SPOOL_COIL_SCALAR=float"]),
            ("float128", ["-DHP_SPOOL_MAX_COILS=128", "-DHP_SPOOL_COIL_SCALAR=float"]),
            ("float64_rrf", ["-DHP_SPOOL_MAX_COILS=64", "-DHP_SPOOL_COIL_SCALAR=float"]),
            ("float32", ["-DHP_SPOOL_MAX_COILS=32", "-DHP_SPOOL_COIL_SCALAR=float"]),
            ("float16", ["-DHP_SPOOL_MAX_COILS=16", "-DHP_SPOOL_COIL_SCALAR=float"]),
            ("float8", ["-DHP_SPOOL_MAX_COILS=8", "-DHP_SPOOL_COIL_SCALAR=float"]),
        ]:
            arr = _run_c(name, defs)
            err = arr - truth
            profile_results[name] = {
                "rms_mm": float(np.sqrt(np.mean(err ** 2))),
                "max_mm": float(np.max(np.abs(err))),
                "final_mm": float(abs(err[-1])),
            }

        # Unconfounded representation ablation: float(geom, deficit) vs float(geom, rest) at identical cap & merge rule
        for cap in (4096, 256, 64):
            a_def = _run_c(f"fdef_{cap}", [f"-DHP_SPOOL_MAX_COILS={cap}", "-DHP_SPOOL_COIL_SCALAR=float"])
            a_rst = _run_c(f"frst_{cap}", [f"-DREST_CAP={cap}"], src_file="rest.c")
            e_def = a_def - truth
            e_rst = a_rst - truth
            repr_ablation[f"cap_{cap}_{'unbounded' if cap == 4096 else 'closest_rho'}"] = {
                "float_geom_deficit": {"rms_mm": float(np.sqrt(np.mean(e_def ** 2))), "max_mm": float(np.max(np.abs(e_def)))},
                "float_geom_rest": {"rms_mm": float(np.sqrt(np.mean(e_rst ** 2))), "max_mm": float(np.max(np.abs(e_rst)))},
            }

        # Adversarial worst-case stratified staircase for cap=64: 256 strictly distinct layers wound & unwound
        layers = 256
        omr_min, omr_max = 0.0005, 0.012
        layer_len = 2.0
        adv_omr = np.linspace(omr_min, omr_max, layers)
        adv_wind = [(-(k + 1) * layer_len, float(adv_omr[k])) for k in range(layers)]
        # Unwind smoothly in 128 sub-steps through half the stack so interior merged layers are exercised
        n_unw = 128
        adv_unw = [(-(layers * layer_len) + (k + 1) * 2.0, float(omr_min)) for k in range(n_unw)]
        adv_seq = adv_wind + adv_unw
        adv_stdin = f"{omr_min:.17g}\n" + "\n".join(f"{e:.17g} {o:.17g}" for e, o in adv_seq) + "\n"
        adv_truth = _run_c("double4096", ["-DHP_SPOOL_MAX_COILS=4096"], inp=adv_stdin)
        adv_d64 = _run_c("double_64", ["-DHP_SPOOL_MAX_COILS=64"], inp=adv_stdin)
        adv_f64 = _run_c("float64_rrf", ["-DHP_SPOOL_MAX_COILS=64", "-DHP_SPOOL_COIL_SCALAR=float"], inp=adv_stdin)
        l_tot = layers * layer_len
        analytical_bound_mm = 0.5 * l_tot * (omr_max - omr_min) / (64 - 1)
        adversarial_staircase = {
            "layers": layers,
            "layer_len_mm": layer_len,
            "total_wound_mm": l_tot,
            "omr_range": [omr_min, omr_max],
            "double64_max_err_mm": float(np.max(np.abs(adv_d64 - adv_truth))),
            "double64_rms_err_mm": float(np.sqrt(np.mean((adv_d64 - adv_truth) ** 2))),
            "float64_rrf_max_err_mm": float(np.max(np.abs(adv_f64 - adv_truth))),
            "analytical_cap64_staircase_bound_mm": float(analytical_bound_mm),
        }

    # Pure merge policy comparison at cap=64 in Python float64 (`closest_rho` vs `oldest` vs `newest`)
    def _run_policy(policy: str, cap: int = 64):
        coils = []
        cur_e, cur_r = 0.0, 0.0
        corrs = []
        rho0 = 1.0 - omr0
        for e, o in zip(enc, omr):
            rho = 1.0 - float(o)
            de = float(e) - cur_e
            if de < 0.0:
                add_g = -de
                cur_r += de * rho
                if coils and abs(coils[-1][1] - rho) <= 1e-6:
                    a, r = coils[-1]
                    coils[-1] = [a + add_g, (a * r + add_g * rho) / (a + add_g)]
                elif len(coils) < cap:
                    coils.append([add_g, rho])
                else:
                    if policy == "closest_rho":
                        idx = min(range(cap), key=lambda k: abs(coils[k][1] - (coils[k + 1][1] if k + 1 < cap else rho)))
                    elif policy == "oldest":
                        idx = 0
                    else:
                        idx = cap - 1
                    if idx + 1 == cap:
                        a, r = coils[cap - 1]
                        coils[cap - 1] = [a + add_g, (a * r + add_g * rho) / (a + add_g)]
                    else:
                        a0, r0 = coils[idx]
                        a1, r1 = coils[idx + 1]
                        coils[idx] = [a0 + a1, (a0 * r0 + a1 * r1) / (a0 + a1)]
                        del coils[idx + 1]
                        coils.append([add_g, rho])
            elif de > 0.0:
                rem = de
                while rem > 0.0 and coils:
                    g, cr = coils[-1]
                    taken = min(rem, g)
                    cur_r += taken * cr
                    rem -= taken
                    if taken < g:
                        coils[-1][0] = g - taken
                    else:
                        coils.pop()
                cur_r += rem * rho0
            cur_e = float(e)
            corrs.append(cur_r - cur_e)
        err = np.array(corrs) - truth
        return {"rms_mm": float(np.sqrt(np.mean(err ** 2))), "max_mm": float(np.max(np.abs(err)))}

    policy_results = {p: _run_policy(p, 64) for p in ("closest_rho", "oldest", "newest")}
    return {
        "steps": steps,
        "fraction_reference_2000_steps": {
            "double_unbounded_max_err_mm": float(np.max(np.abs(frac_err))),
            "double_unbounded_rms_err_mm": float(np.sqrt(np.mean(frac_err ** 2))),
        },
        "double_capacity_ablation": double_capacity_ablation,
        "representation_ablation": repr_ablation,
        "profiles": profile_results,
        "merge_policies_cap64": policy_results,
        "adversarial_staircase_cap64": adversarial_staircase,
    }


def _decimate_trace(ds: dict, thresh_deg: float) -> dict:
    d = copy.deepcopy(ds)
    for seg in d["spool_trace"]:
        reads = seg["read"]
        angles = np.asarray(seg["angles_deg"], dtype=float)
        keep = [0]
        last = angles[:, 0]
        for c in range(1, len(reads)):
            if np.nanmax(np.abs(angles[:, c] - last)) >= thresh_deg:
                keep.append(c)
                last = angles[:, c]
        seg["read"] = [seg["read"][i] for i in keep]
        seg["time_ms"] = [seg["time_ms"][i] for i in keep]
        seg["angles_deg"] = [[row[i] for i in keep] for row in seg["angles_deg"]]
        seg["forces_n"] = [[row[i] for i in keep] for row in seg["forces_n"]]
    return d


def _points_only_trace(ds: dict) -> dict:
    d = copy.deepcopy(ds)
    pts_reads = {pt["spool_trace_reads"] for sw in d["sweeps"] for pt in sw["data_points"]}
    for seg in d["spool_trace"]:
        reads = seg["read"]
        keep = {0}
        for pr in sorted(pts_reads):
            idx = int(np.searchsorted(reads, pr, side="left")) - 1
            if 0 <= idx < len(reads):
                keep.add(idx)
        idxs = sorted(keep)
        seg["read"] = [seg["read"][i] for i in idxs]
        seg["time_ms"] = [seg["time_ms"][i] for i in idxs]
        seg["angles_deg"] = [[row[i] for i in idxs] for row in seg["angles_deg"]]
        seg["forces_n"] = [[row[i] for i in idxs] for row in seg["forces_n"]]
    return d


def study_d_parity_and_sensitivity():
    """Keep ideal per-step parity strictly separate from collector trace ablation on real archived HP5r datasets."""
    out = subprocess.run(
        ["node", str(ROOT / "autocal/tests/spool_end_trajectory.mjs"), "2e-5", "20.0"],
        cwd=ROOT, check=True, capture_output=True, text=True, timeout=120,
    ).stdout
    run = json.loads(out.splitlines()[-1])
    geom, stored, tension = np.array(run["rows"]).T
    radius_mm = run["radius"] * 1000.0
    model = FlexModel.from_m666(
        {"S": run["stiffness"], "U": [1.0], "N": [1.0], "R": [radius_mm],
         "K": 2e-5 * 1000.0 * radius_mm, "V": 1, "T": [65.0], "Z": [20.0]}, num_axes=1)
    lengths = (geom[0] - geom) * 1000.0
    material = (stored[0] - stored) * 1000.0
    truth_corr = material - lengths
    tensions = np.r_[np.nan, tension[:-1]]
    t_clean = np.where(np.isfinite(tensions), tensions, 20.0)
    # Row 0 is stationary (de == 0), so strict NaN winding check passes directly on `tensions`!
    ac_corr = spool_trace_corrections(model, lengths[:, None], tensions[:, None], np.arange(1, len(lengths) + 1))[:, 0]

    stride_sens = {}
    for stride in (5, 15, 30):
        idx = np.unique(np.r_[np.arange(0, len(lengths), stride), len(lengths) - 1])
        sub_corr = spool_trace_corrections(
            model, lengths[idx, None], np.r_[np.nan, t_clean[idx[:-1]]][:, None], np.arange(1, len(idx) + 1)
        )[:, 0]
        err = sub_corr - truth_corr[idx]
        stride_sens[f"stride_{stride}"] = {
            "rms_mm": float(np.sqrt(np.mean(err ** 2))),
            "max_mm": float(np.max(np.abs(err))),
        }
    rng = np.random.default_rng(160)
    noise_sens = {}
    for sigma in (0.5, 1.0, 2.0):
        noisy_t = np.maximum(0.0, t_clean + rng.normal(0.0, sigma, size=len(t_clean)))
        n_corr = spool_trace_corrections(model, lengths[:, None], noisy_t[:, None], np.arange(1, len(lengths) + 1))[:, 0]
        err = n_corr - truth_corr
        noise_sens[f"sigma_{sigma}N"] = {
            "rms_mm": float(np.sqrt(np.mean(err ** 2))),
            "max_mm": float(np.max(np.abs(err))),
        }
    rho_inst = model.spool_rho(t_clean, axis=0)
    inst_err = lengths * (rho_inst - 1.0) - truth_corr

    # Realistic collector end-to-end autocal on archived full-auto HP5r datasets:
    realistic = {}
    for name in ("b1-default-clean-head-9252c6bf", "b1-cap-clean-seed1-20261205-continued"):
        exp_dir = ROOT / "output/experiments" / name
        ds = json.loads((exp_dir / "sweeps.json").read_text())
        truth = json.loads((exp_dir / "truth.json").read_text())
        ea_scale = float(truth["stiffness_scale"])
        truth_arr = np.array([truth["truth_anchors_mm"][k] for k in "ABCDI"], dtype=float)
        truth_frame, _ = convention_frame(truth_arr)
        cfg_anchors = _config_anchors(ds["config"], ds["num_anchors"])
        m666 = ds["config"]["m666_before_data_collection"]
        hp5_model = FlexModel.from_m666(m666, num_axes=5, spring_k_multiplier=ea_scale)
        force_summary = dataset_spool_force_summary(ds)

        c_prod = dataset_spool_corrections(ds, hp5_model)
        pts = [(sw, pt) for sw in ds["sweeps"] for pt in sw["data_points"]]
        tr_lengths, tr_forces, tr_ends = _spool_trace(ds, pts)
        swivel = swivel_geometry_from_m669(ds["config"].get("m669"), 5)
        t_solved = trace_spool_tensions(tr_lengths, tr_forces, cfg_anchors, swivel, float(m666["W"]) * 9.81)
        pt_idx = np.clip(tr_ends - 1, 0, len(tr_lengths) - 1)
        c_inst = tr_lengths[pt_idx] * (hp5_model.spool_rho_matrix(t_solved[pt_idx]) - 1.0)

        ds_nospool = copy.deepcopy(ds)
        ds_nospool["config"]["m666_before_data_collection"]["K"] = 0.0
        ds_nospool["config"]["m666_before_data_collection"]["V"] = 0
        variants = {
            "production_0p05deg": (ds, c_prod),
            "decimated_0p5deg": (_decimate_trace(ds, 0.5), None),
            "decimated_2p0deg": (_decimate_trace(ds, 2.0), None),
            "points_only": (_points_only_trace(ds), None),
            "instantaneous_rho": (None, c_inst),
            "no_spool_correction": (ds_nospool, np.zeros_like(c_prod)),
        }
        ds_out = {
            "has_home_tension": bool(hp5_model.has_home_tension),
            "has_initial_storage_tension": bool(hp5_model.has_initial_storage_tension),
            "force_summary": force_summary,
            "prod_max_correction_mm": float(np.max(np.abs(c_prod))),
            "variants": {},
        }
        lengths_mm = dataset_line_lengths(ds)["lengths_mm"]
        for v_name, (v_ds, v_corr) in variants.items():
            corr = v_corr if v_corr is not None else dataset_spool_corrections(v_ds, hp5_model)
            corr_diff = corr - c_prod
            entry = {
                "corr_rms_vs_prod_mm": float(np.sqrt(np.mean(corr_diff ** 2))),
                "corr_max_vs_prod_mm": float(np.max(np.abs(corr_diff))),
            }
            if v_ds is not None:
                entry["trace_rows"] = int(sum(len(seg["read"]) for seg in v_ds["spool_trace"]))
                st = dataset_stretch(v_ds, spring_k_multiplier=ea_scale)
                res_truth = consistency_residuals(truth_arr, lengths_mm, np.zeros(5), stretch=st)
                entry["truth_consistency_rms_mm"] = float(np.sqrt(np.mean(res_truth ** 2)))
                if v_name in ("production_0p05deg", "decimated_0p5deg", "decimated_2p0deg", "points_only", "no_spool_correction"):
                    fit = fit_pose_least_squares(
                        v_ds, cfg_anchors, fit_home_offsets=True,
                        home_offset_prior_sigma_mm=5.0, spring_k_multiplier=ea_scale,
                    )
                    est_frame, _ = convention_frame(np.asarray(fit["anchors"], dtype=float))
                    a_err = est_frame - truth_frame
                    entry["fit_rms_mm"] = float(fit["rms_mm"])
                    entry["anchor_rms_mm"] = float(np.sqrt(np.mean(a_err ** 2)))
                    entry["anchor_max_mm"] = float(np.max(np.abs(a_err)))
                    entry["top_home_offset_mm"] = float(fit["home_offsets_mm"][4])
            ds_out["variants"][v_name] = entry
        realistic[name] = ds_out

    return {
        "ideal_autocal_vs_sim_max_mm": float(np.max(np.abs(ac_corr - truth_corr))),
        "instantaneous_on_sim_trajectory": {
            "rms_mm": float(np.sqrt(np.mean(inst_err ** 2))),
            "max_mm": float(np.max(np.abs(inst_err))),
        },
        "sampled_encoder_sensitivity": stride_sens,
        "tension_noise_sensitivity": noise_sens,
        "realistic_collector_autocal": realistic,
    }


def study_e_darus5171_hardware():
    """Evaluate compiled spool_history.h (double256 & RRF float64) on held-out DaRUS-5171 experiments."""
    import csv as pycsv

    RADIUS_MM = 50.18
    SQRT2 = math.sqrt(2.0)

    def _fit_plane(x1, x2, y):
        A = np.column_stack([np.ones(len(x1)), x1, x2])
        coef, *_ = np.linalg.lstsq(A, y, rcond=None)
        return coef

    ident_rows = list(pycsv.DictReader((ROOT / "tests/fixtures/reference_data/darus5171_fdp_fc_map.csv").open()))
    valid_rows = list(pycsv.DictReader((ROOT / "tests/fixtures/reference_data/darus5171_stat_valid.csv").open()))

    cc = shutil.which("cc") or shutil.which("gcc")
    c_eval = r'''
#include <stdio.h>
#include "spool_history.h"
int main(void) {
    double omr_init, ea, kr_mm2_n, radius;
    int strained;
    if (scanf("%lf %lf %lf %lf %d", &omr_init, &ea, &kr_mm2_n, &radius, &strained) != 5) return 2;
    hp_spool_axis_state st;
    hp_spool_axis_init(&st, omr_init, 1);
    double enc, f_axis;
    while (scanf("%lf %lf", &enc, &f_axis) == 2) {
        double omr_now = hp_spool_axis_omr(f_axis, 1.0, 1.0, radius, kr_mm2_n, strained, ea);
        double rest = hp_spool_commit_enc(&st, enc, omr_now);
        printf("%.17g\n", rest);
    }
    return 0;
}
'''
    stat_summary = {}
    replay_summary = {}
    with tempfile.TemporaryDirectory(dir=ROOT / ".pytest_cache") as tmp_dir:
        tmp = Path(tmp_dir)
        (tmp / "eval.c").write_text(c_eval)
        exes = {}
        for prof, defs in [("double256", []), ("float64_rrf", ["-DHP_SPOOL_MAX_COILS=64", "-DHP_SPOOL_COIL_SCALAR=float"])]:
            exe = tmp / prof
            subprocess.run([cc, *defs, "-O2", "-I", str(HEADER_DIR), str(tmp / "eval.c"), "-lm", "-o", str(exe)], check=True)
            exes[prof] = exe

        def _eval_c_seq(exe, omr0, ea, kr_mm2_n, strained, seq):
            lines = [f"{omr0:.17g} {ea:.17g} {kr_mm2_n:.17g} {RADIUS_MM:.17g} {1 if strained else 0}"]
            lines.extend(f"{e:.17g} {f:.17g}" for e, f in seq)
            res = subprocess.run([str(exe)], input="\n".join(lines) + "\n", text=True, check=True, capture_output=True)
            return np.array([float(x) for x in res.stdout.split()], dtype=float)

        rope_params = {}
        for rope in ("LIROS_D-Pro", "Trowis_VectranHT_T190PU", "Trowis_PolyTropFOX"):
            sub_id = [r for r in ident_rows if r["rope"] == rope]
            fs = np.array([float(r["f_wind"]) * SQRT2 for r in sub_id])
            fl = np.array([float(r["f_unwind"]) * SQRT2 for r in sub_id])
            y_ppm = np.array([(float(r["lsv_ratio"]) - 1.0) * 1e6 for r in sub_id])
            b0_ppm, c_fs, c_fl = _fit_plane(fs, fl, y_ppm)
            ea = 1e6 / c_fl
            kr_m_n = -(c_fs + c_fl) * 1e-6 * (RADIUS_MM / 1000.0)
            kr_mm2_n = kr_m_n * 1000.0 * RADIUS_MM
            rope_params[rope] = (b0_ppm, ea, kr_mm2_n)

            sub_val = [r for r in valid_rows if r["rope"] == rope]
            res_rope = {"ea_n": float(ea), "k_mm2_per_n": float(kr_mm2_n), "frozen_b0_ppm": float(b0_ppm)}
            for mode_name, prof_key, instant_only in [
                ("instantaneous_baseline", "double256", True),
                ("spool_history_double256", "double256", False),
                ("spool_history_float64_rrf", "float64_rrf", False),
            ]:
                errs_raw, errs_froz = [], []
                for row in sub_val:
                    f_s = float(row["f_s_nom"]) * SQRT2
                    f_l = float(row["f_unwind"]) * SQRT2
                    meas_ppm = (float(row["lsv_ratio"]) - 1.0) * 1e6
                    omr_s = (f_s / ea + min(0.5, kr_mm2_n * f_s / RADIUS_MM**2)) / (1.0 + f_s / ea)
                    omr_l = (f_l / ea + min(0.5, kr_mm2_n * f_l / RADIUS_MM**2)) / (1.0 + f_l / ea)
                    if instant_only:
                        # Instantaneous storage: unwind assumes stored tension equals live unwind tension -> rho(f_l), canceling to (1 - sink(f_l))!
                        pred_ratio = (1.0 - omr_l) * (1.0 + f_l / ea)
                    else:
                        rest_arr = _eval_c_seq(exes[prof_key], omr_s, ea, kr_mm2_n, True, [(-10500.0, f_s), (-500.0, f_l)])
                        rest_unwound = rest_arr[1] - rest_arr[0]
                        pred_ratio = (rest_unwound * (1.0 + f_l / ea)) / 10000.0
                    pred_ppm = (pred_ratio - 1.0) * 1e6
                    errs_raw.append(meas_ppm - pred_ppm)
                    errs_froz.append(meas_ppm - (pred_ppm + b0_ppm))
                mean_raw = float(np.mean(errs_raw))
                res_rope[mode_name] = {
                    "frozen_rmse_ppm": float(np.sqrt(np.mean(np.square(errs_froz)))),
                    "centered_rmse_ppm": float(np.sqrt(np.mean(np.square(np.array(errs_raw) - mean_raw)))),
                    "bias_shift_ppm": mean_raw - float(b0_ppm),
                }
            stat_summary[rope] = res_rope

        # WC180/DP75 measured motor-trajectory replay using compiled spool_history.h
        b0_dpro, ea_dpro, kr_dpro = rope_params["LIROS_D-Pro"]
        wc_rows = list(pycsv.DictReader((ROOT / "tests/fixtures/reference_data/darus5171_replay_wc180_dp75.csv").open()))
        xt = np.array([float(r["x_t"]) for r in wc_rows])
        xl = np.array([float(r["x_l"]) for r in wc_rows])
        ft = np.array([float(r["f_t"]) * SQRT2 for r in wc_rows])
        fl = np.array([float(r["f_l"]) * SQRT2 for r in wc_rows])
        xlsv = np.array([float(r["x_lsv"]) for r in wc_rows])
        trig = np.array([float(r["trig_rec"]) for r in wc_rows])
        rec_idx = np.where(trig > 0.5)[0]
        i0, i1 = int(rec_idx[0]), int(rec_idx[-1])
        meas_lsv_ratio = float((xlsv[i1] - xlsv[i0]) / (xt[i1] - xt[i0]))
        meas_dx_t_mm = float(abs(xt[i1] - xt[i0]) * 1000.0)
        meas_dx_l_mm = float(abs(xl[i1] - xl[i0]) * 1000.0)
        meas_diff_drum_mm = meas_dx_l_mm - meas_dx_t_mm  # darus5171_ropes.rs:450-451 opposite sign convention

        # Determine winding sign from xt direction between start and extremum before unwind window:
        pre = xt[:i0 + 1]
        turn_idx = int(np.argmax(np.abs(pre - xt[0])))
        wind_dir = 1.0 if xt[turn_idx] >= xt[0] else -1.0
        # Winding moves enc negative (-mm), unwinding moves enc positive (+mm):
        enc_seq = -wind_dir * (xt - xt[0]) * 1000.0
        omr0_wc = (ft[0] / ea_dpro + kr_dpro * ft[0] / RADIUS_MM**2) / (1.0 + ft[0] / ea_dpro)

        wc_out = {
            "measured_lsv_ratio": meas_lsv_ratio,
            "measured_dx_t_mm": meas_dx_t_mm,
            "measured_dx_l_mm": meas_dx_l_mm,
            "measured_load_minus_test_drum_mm": meas_diff_drum_mm,
            "wind_mean_tension_n": float(np.mean(ft[10:turn_idx])),
            "unwind_mean_tension_n": float(np.mean(ft[i0:i1 + 1])),
        }
        seq = list(zip(enc_seq, ft))
        for label, prof_key in [("double256", "double256"), ("float64_rrf", "float64_rrf")]:
            rest_seq = _eval_c_seq(exes[prof_key], omr0_wc, ea_dpro, kr_dpro, True, seq)
            # Integrate stretched payout along [i0, i1] (d_rest * (1 + f_t/ea)) and account for span stretch delta -> load drum uptake:
            rope_travel_mm = float(np.sum(np.diff(rest_seq[i0:i1 + 1]) * (1.0 + ft[i0 + 1:i1 + 1] / ea_dpro)))
            pred_lsv_ratio = rope_travel_mm / meas_dx_t_mm
            pred_lsv_plus_b0 = pred_lsv_ratio + b0_dpro * 1e-6
            # Approximate load drum uptake at unwind rho(fl) (rest pulled from test drum wound onto load drum at f_l minus span elongation change):
            span_mm = 2000.0
            d_span_stretch_mm = span_mm * (ft[i1] - ft[i0]) / ea_dpro
            rho_load_mean = float(np.mean([(1.0 - kr_dpro * f / RADIUS_MM**2) / (1.0 + f / ea_dpro) for f in fl[i0:i1 + 1]]))
            pred_dx_l_mm = float((rest_seq[i1] - rest_seq[i0] - d_span_stretch_mm) / rho_load_mean)
            wc_out[label] = {
                "pred_lsv_ratio": pred_lsv_ratio,
                "pred_lsv_plus_b0": pred_lsv_plus_b0,
                "lsv_err_ppm": float((pred_lsv_plus_b0 - meas_lsv_ratio) * 1e6),
                "pred_load_minus_test_drum_mm": pred_dx_l_mm - meas_dx_t_mm,
                "drum_diff_err_mm": float((pred_dx_l_mm - meas_dx_t_mm) - meas_diff_drum_mm),
            }
        # Identical per-step observation model for instantaneous_baseline (uses live unwind omr(ft[k]) instead of stored coils).
        omr_inst = np.array([
            max(0.0, min(0.999999, (float(f) / ea_dpro + min(0.5, kr_dpro * float(f) / RADIUS_MM**2)) / (1.0 + float(f) / ea_dpro)))
            for f in ft
        ])
        d_rest_inst = np.diff(enc_seq) * (1.0 - omr_inst[1:])
        inst_rest_seq = np.concatenate([[0.0], np.cumsum(d_rest_inst)])
        inst_travel_mm = float(np.sum(np.diff(inst_rest_seq[i0:i1 + 1]) * (1.0 + ft[i0 + 1:i1 + 1] / ea_dpro)))
        inst_lsv_ratio = inst_travel_mm / meas_dx_t_mm
        inst_lsv_plus_b0 = inst_lsv_ratio + b0_dpro * 1e-6
        span_mm = 2000.0
        d_span_stretch_wc = span_mm * (ft[i1] - ft[i0]) / ea_dpro
        rho_load_inst = float(np.mean([(1.0 - kr_dpro * f / RADIUS_MM**2) / (1.0 + f / ea_dpro) for f in fl[i0:i1 + 1]]))
        inst_dx_l_mm = float((inst_rest_seq[i1] - inst_rest_seq[i0] - d_span_stretch_wc) / rho_load_inst)
        wc_out["instantaneous_baseline"] = {
            "pred_lsv_ratio": inst_lsv_ratio,
            "pred_lsv_plus_b0": inst_lsv_plus_b0,
            "lsv_err_ppm": float((inst_lsv_plus_b0 - meas_lsv_ratio) * 1e6),
            "pred_load_minus_test_drum_mm": inst_dx_l_mm - meas_dx_t_mm,
            "drum_diff_err_mm": float((inst_dx_l_mm - meas_dx_t_mm) - meas_diff_drum_mm),
        }
        replay_summary = wc_out
    return {"stat_compensation_valid": stat_summary, "wc180_dp75_replay": replay_summary}


def study_f_computational_cost():
    """Measure live RRF RAM sizes / plan replay latency and Klipper timeline flush/lookup latency."""
    # 1. RRF probe metrics
    rrf_metrics = {}
    with tempfile.TemporaryDirectory(dir=ROOT / ".pytest_cache") as tmp_dir:
        tmp = Path(tmp_dir)
        exe = tmp / "probe_s5"
        with local_rrf_build() as build:
            target = build / "CMakeFiles/rrf_simulator.dir"
            flags = (target / "flags.make").read_text().splitlines()
            args = [arg for line in flags if line.startswith(("CXX_DEFINES =", "CXX_INCLUDES ="))
                    for arg in shlex.split(line.split("=", 1)[1])]
            obj = tmp / "probe_s5.o"
            subprocess.run(["c++", "-std=gnu++20", *args, "-UNDEBUG", "-c",
                            str(ROOT / "tests/fixtures/kinematics/rrf_spool_history.cpp"), "-o", str(obj)], check=True)
            link = [arg for arg in shlex.split((target / "link.txt").read_text())
                    if not arg.startswith("-Wl,--dependency-file")]
            link[link.index("-o") + 1] = str(exe)
            subprocess.run([*link, "-Wl,--wrap=_ZN4Move4ExitEv", str(obj)], cwd=build, check=True)
        vsd = tmp / "vsd"
        shutil.copytree(ROOT / "RRF/run/vsd/sys", vsd / "sys")
        (vsd / "gcodes").mkdir()
        (vsd / "logs").mkdir()
        (vsd / "gcodes/test.gcode").write_text("M666 Q0 K0.05 V1 T40:40:40:40 Z10:10:10:10\nG28\nM666 F1\n")
        res = subprocess.run([str(exe), "--vsd", str(vsd), "--gcode", "gcodes/test.gcode",
                              "-c", "sys/config_hp4.g", "--can-log", "disable"],
                             text=True, capture_output=True, check=True)
        m = re.search(
            r"RRF_METRICS axis=(\d+) physics=(\d+) transition=(\d+) dda=(\d+) kin=(\d+) plan_replay_us=([\d.]+) max_coils=(\d+)",
            res.stdout,
        )
        rrf_metrics = {
            "axis_bytes": int(m.group(1)),
            "physics_state_bytes": int(m.group(2)),
            "transition_bytes": int(m.group(3)),
            "dda_bytes": int(m.group(4)),
            "kinematics_bytes": int(m.group(5)),
            "plan_replay_us": float(m.group(6)),
            "max_coils": int(m.group(7)),
        }

    # 2. Klipper prepare_flush + itersolve timeline lookup benchmark (500 moves across HP4)
    cfg = _parse_rrf_config(ROOT / "RRF/run/vsd/sys/config_hp4.g")
    wf = _build_wf(
        cfg, flattening=0.05, strained=1,
        home_tension=np.full(cfg["num_anchors"], 40.0),
        initial_storage_tension=np.full(cfg["num_anchors"], 15.0),
    )
    steppers = [FFI.gc(LIB.winch_stepper_alloc(wf, i), LIB.free) for i in range(cfg["num_anchors"])]
    tq = FFI.gc(LIB.trapq_alloc(), LIB.trapq_free)
    rng = np.random.default_rng(7)
    pts = rng.uniform([-400.0, -400.0, 50.0], [400.0, 400.0, 350.0], (100, 3))
    prev = np.zeros(3)
    t_cur = 0.0
    for pt in pts:
        d = pt - prev
        dist = float(np.linalg.norm(d))
        dur = dist / 200.0
        LIB.trapq_append(tq, t_cur, 0.0, dur, 0.0,
                         prev[0], prev[1], prev[2],
                         d[0] / dist, d[1] / dist, d[2] / dist, 200.0, 200.0, 0.0)
        t_cur += dur
        prev = pt

    t0 = time.perf_counter()
    LIB.winch_flex_prepare_flush(wf, tq, t_cur, 0.0)
    flush_ms = (time.perf_counter() - t0) * 1000.0

    # Time speculative & stepgen lookup via steppersyncmgr across 100 moves
    ssm = FFI.gc(LIB.steppersyncmgr_alloc(), LIB.steppersyncmgr_free)
    ss = LIB.steppersyncmgr_alloc_steppersync(ssm)
    LIB.steppersync_set_time(ss, 0.0, 1_000_000.0)
    for idx, stp in enumerate(steppers):
        LIB.itersolve_set_trapq(stp, tq, 0.02)
        LIB.itersolve_set_position(stp, 0.0, 0.0, 0.0)
        se = LIB.steppersync_alloc_syncemitter(ss, f"s{idx}".encode(), 1)
        LIB.syncemitter_set_stepper_kinematics(se, stp)
    t1 = time.perf_counter()
    LIB.steppersyncmgr_gen_steps(ssm, max(0.0, t_cur - 0.1), t_cur, 0.0)
    stepgen_ms = (time.perf_counter() - t1) * 1000.0

    # 1b. Worst-case forced-merge benchmark on compiled float64_rrf (cap=64, 10,000 strictly distinct layers)
    c_bench = r'''
#include <stdio.h>
#include <time.h>
#include "spool_history.h"
int main(void) {
    hp_spool_axis_state st;
    hp_spool_axis_init(&st, 0.001, 1);
    const int N = 10000;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    double sink = 0.0;
    for (int k = 1; k <= N; ++k) {
        double omr = 0.001 + 0.05 * ((double)k / (double)N);
        sink += hp_spool_commit_enc(&st, -2.0 * (double)k, omr);
    }
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ns = ((double)(t1.tv_sec - t0.tv_sec) * 1e9 + (double)(t1.tv_nsec - t0.tv_nsec)) / (double)N;
    printf("FORCED_MERGE_NS=%.2f COUNT=%u SINK=%.6f\n", ns, (unsigned)st.count, sink);
    return 0;
}
'''
    cc = shutil.which("cc") or shutil.which("gcc")
    with tempfile.TemporaryDirectory(dir="/tmp", prefix="bench-s5-") as bdir:
        bpath = Path(bdir)
        (bpath / "bench.c").write_text(c_bench)
        exe_b = bpath / "bench_f64"
        subprocess.run([cc, "-O2", "-DHP_SPOOL_MAX_COILS=64", "-DHP_SPOOL_COIL_SCALAR=float",
                        "-I", str(HEADER_DIR), str(bpath / "bench.c"), "-lm", "-o", str(exe_b)], check=True)
        out_b = subprocess.run([str(exe_b)], text=True, check=True, capture_output=True).stdout
        m_b = re.search(r"FORCED_MERGE_NS=([\d.]+) COUNT=(\d+)", out_b)
        assert int(m_b.group(2)) == 64
        ns_forced = float(m_b.group(1))
        rrf_metrics["forced_merge_float64_cap64"] = {
            "commits": 10000,
            "ns_per_forced_merge_commit": ns_forced,
            "projected_64_forced_merges_us": (ns_forced * 64.0) / 1000.0,
        }

    klipper_metrics = {
        "moves_flushed": 100,
        "prepare_flush_total_ms": flush_ms,
        "prepare_flush_us_per_move": (flush_ms * 1000.0) / 100.0,
        "steppersync_gen_steps_total_ms": stepgen_ms,
        "hp_spool_axis_state_double256_bytes": FFI.sizeof("double") * 4 + 8 + 256 * 16,
    }
    return {"rrf": rrf_metrics, "klipper": klipper_metrics}


def main():
    rev = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    summary = {
        "source_revision": rev,
        "generated_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "study_a_machines": study_a_machine_printing_and_lifecycle(),
        "study_b_closed_loop_sim": study_b_closed_loop_sim_tracking(),
        "study_c_capacity_float32": study_c_capacity_merge_and_float32(),
        "study_d_parity_and_sensitivity": study_d_parity_and_sensitivity(),
        "study_e_darus5171": study_e_darus5171_hardware(),
        "study_f_computational_cost": study_f_computational_cost(),
    }
    EVIDENCE_PATH.write_text(json.dumps(summary, indent=2) + "\n")
    print(f"Wrote {EVIDENCE_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()

