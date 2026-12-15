#!/usr/bin/env python3
"""Shared helpers for the modular autocal stack."""
from __future__ import annotations

import argparse
import contextlib
import json
import os
import re
import shlex
import socket
import subprocess
import sys
import time
import urllib.request
from abc import ABC, abstractmethod
from contextlib import redirect_stderr, redirect_stdout
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import minimize, minimize_scalar

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import machines
from autocal.active_learning import (
    SweepConfig,
    dataset_sweep_configs,
    generate_candidate_sweeps,
    l2_scale_for_machine,
    rank_candidates_d_optimal,
    total_information_matrix,
)
from autocal.anchor_format import _format_anchor_stats, format_anchor_matrix_plain, m669_anchor_labels
from autocal.anchor_seed import _expand_to_num_axes, _extract_m666, build_anchor_initial_guess
from autocal.compliance import EXPORTABLE_M666_S_PROVENANCES
from autocal.dataset_roles import normalize_dataset_point_roles as _normalize_dataset_point_roles
from autocal.ellipse_fitting import fit_ellipse_from_sweep
from autocal.flex import supports_strained_storage
from autocal.json_schema import append_jsonl_line, load_json_file, write_json_file
from autocal.projection_mode import resolve_projection_mode
from autocal.slideprinter_2d.calibrate import calibrate_elliptical
from autocal.slideprinter_2d.ellipse_cost import EllipseCostFunction
from autocal.spool_model import (
    SpoolModelParams,
    build_spool_model_params,
    dataset_with_modeled_lengths,
    sweep_configs_with_modeled_lengths,
    validate_dataset_has_raw_angles,
)
from autocal.sweep_config_generator import generate_sweep_configs, select_representative_configs
from autocal.sweep_types import MachineConfig, MachineType

DEFAULT_RRF_PORT = 8081
RRF_SIM_VSD_PATH = "RRF/run/vsd"
RRF_SIM_DEFAULT_CONFIG = "sys/config_slideprinter.g"
RRF_SIM_LINE_LAYER_CONFIG = "sys/config_slideprinter_w_line_layers.g"
DEFAULT_NOISE_SIGMA_FLOOR_DEG = 0.01
DEFAULT_NOISE_MIN_SAMPLES = 10
DEFAULT_LAYER_LINE_WIDTH_MM = 1.0
FULL_AUTO_STOP_REASON_PATIENCE = "patience"
STABLE_STOP_REASON = "stable-estimate"
BOOTSTRAP_VALIDATION_STOP_REASON = "bootstrap-validation"
JOINT_VALIDATION_STOP_REASON = "joint-validation"
NORMAL_STOP_REASONS = (
    FULL_AUTO_STOP_REASON_PATIENCE,
    STABLE_STOP_REASON,
    "good-fit",
    "workspace-exhausted",
    BOOTSTRAP_VALIDATION_STOP_REASON,
    JOINT_VALIDATION_STOP_REASON,
)
_MIN_RADIUS_SCALE = 0.2
_MAX_RADIUS_SCALE = 5.0
_DEFAULT_B_BOUNDS = (0.0, 1.0)
_DEFAULT_B_PRIOR_SIGMA = 0.1
_DEFAULT_RADIUS_PAIR_SIGMA_MM = 2.0
_SPOOL_PREFIT_GLOBAL_R_GRID_POINTS = 9
_SPOOL_FIND_MODE_CHOICES = ("off", "global", "per-anchor")
_SOLVE_OPTIMIZER_CHOICES = ("lbfgsb", "lm", "trf")
_OPTIMIZER_MODE_CHOICES = ("fast", "fast-fd", "legacy")
_THETA0_MODE_CHOICES = ("infer", "zero")
_FILTER_SCHEDULE_PASS_CHOICES = ("warmup", "dynamic", "constant")
_DEFAULT_FILTER_SCHEDULE = ("warmup", "warmup", "warmup", "dynamic")
_NOISE_MODEL_CONFIG_KEY = "noise_model"
_TAU_MAD_SCALE = 1.4826
_SCORE_UI_LAYERED_TAU_MAD_REF_MM = 1.0
_SCORE_UI_LAYERED_TAU_MAD_WEIGHT = 0.15
_SCORE_UI_LAYERED_N_TRIM_REF = 40.0
_SCORE_UI_LAYERED_N_TRIM_WEIGHT = 0.10
_SCORE_UI_LAYERED_RISK_BLEND_WEIGHT = 0.5
_SPOOL_ANCHOR_STEP_IMPROVE_REL = 1e-4
SPOOL_TRACE_JOIN_TOLERANCE_MM = 1.0
SHAPE_FITS = {"ellipse": ("point", "ellipse"), "ellipsoid": ("ellipsoid", "point")}

GeometryWeights = Tuple[float, float, float]
_MACHINE_TYPE_ALIASES = {
    "hp3": "hangprinter_3",
    "hp4": "hangprinter_4",
    "hp5": "hangprinter_5",
    "hp5_pulley_reduced": "hangprinter_5_pulley_reduced",
    "v3": "hangprinter_3",
    "v4": "hangprinter_4",
    "four_high_anchors": "skycam",
    "cube_corners": "cubecorners",
}
MACHINE_TYPE_CHOICES = tuple(machine.value for machine in MachineType)
MACHINE_TYPE_INPUT_CHOICES = tuple(dict.fromkeys((*MACHINE_TYPE_CHOICES, *_MACHINE_TYPE_ALIASES.keys())))
MACHINE_TYPE_CHOICES_STR = " | ".join(MACHINE_TYPE_INPUT_CHOICES)

_GCODE_ERROR_RE = re.compile(r"\b(?:error|failed|cannot|unable)\b", re.IGNORECASE)
_M669_CMD_ANCHOR_RE = re.compile(r"\b([A-Z])([-+\d.eE]+):([-+\d.eE]+):([-+\d.eE]+)")
_M669_REPLY_ANCHOR_RE = re.compile(r"(?:^|\s)([A-Z]):\s*([-+\d.eE]+),\s*([-+\d.eE]+),\s*([-+\d.eE]+)", re.MULTILINE)


def _float_or_none(value: object) -> Optional[float]:
    try:
        out = float(value)
    except (TypeError, ValueError):
        return None
    return out if np.isfinite(out) else None


def _fmt_float(value: object, *, fmt: str = ".4g", suffix: str = "") -> str:
    val = _float_or_none(value)
    return f"{val:{fmt}}{suffix}" if val is not None else "n/a"


def _fmt_int(value: object) -> str:
    val = _float_or_none(value)
    return str(int(val)) if val is not None else "n/a"


def _normalize_machine_type(machine_type: Optional[str]) -> Optional[str]:
    if machine_type is None:
        return None
    normalized = str(machine_type).strip().lower()
    return _MACHINE_TYPE_ALIASES.get(normalized, normalized) if normalized else normalized


def _require_machine_type(
    dataset: dict, *, expected: Optional[str] = None, context: str = "dataset", mismatch: str = "error"
) -> str:
    raw = dataset.get("machine_type")
    if not raw:
        raise ValueError(f"{context} missing machine_type. Expected one of: {MACHINE_TYPE_CHOICES_STR}")
    machine_type = _normalize_machine_type(str(raw))
    if machine_type not in MACHINE_TYPE_CHOICES:
        raise ValueError(
            f"{context} machine_type '{machine_type}' is not supported. Expected one of: {MACHINE_TYPE_CHOICES_STR}"
        )
    exp = _normalize_machine_type(expected)
    if exp is not None and exp != machine_type:
        msg = (
            f"{context} machine_type '{machine_type}' does not match --machine-type '{expected}'. "
            f"Using '{machine_type}'. Expected one of: {MACHINE_TYPE_CHOICES_STR}"
        )
        if mismatch == "warn":
            print(f"; warning: {msg}", file=sys.stderr)
        else:
            raise ValueError(msg)
    return machine_type


def _load_json(path: Path) -> dict:
    return load_json_file(path, schema="sweep_dataset")


def _write_json(path: Path, payload: dict) -> None:
    write_json_file(path, payload, schema="sweep_dataset")


def _resolve_length_model_base_params(
    dataset: dict, *, num_anchors: int, base_radii_override: Optional[Sequence[float]]
) -> Dict[str, np.ndarray]:
    config = dataset.get("config") if isinstance(dataset.get("config"), dict) else {}
    m666 = _extract_m666(config)
    n = int(num_anchors)
    raw_r = list(base_radii_override) if base_radii_override else (m666.get("R") if isinstance(m666, dict) else None)
    base_radii = np.asarray(_expand_to_num_axes(raw_r, n, float("nan")), dtype=float)
    if base_radii.size != n or not np.all(np.isfinite(base_radii)) or np.any(base_radii <= 0.0):
        raise ValueError(
            "--find-radii requires positive base radii for all axes "
            "(use --base-radii or provide m666_adjusted_by_data_collector/m666_before_data_collection R in dataset config)."
        )

    def _m666_vec(key: str) -> np.ndarray:
        arr = np.asarray(_expand_to_num_axes(m666.get(key) if isinstance(m666, dict) else None, n, 1.0), dtype=float)
        return np.where(np.isfinite(arr) & (np.abs(arr) > 1e-12), arr, 1.0)

    return {
        "base_radii_mm": base_radii,
        "mechanical_advantage": _m666_vec("U"),
        "lines_per_spool": _m666_vec("O"),
        "spool_to_motor_gearing_factor": _m666_vec("H") / _m666_vec("L"),
    }


def _extract_first_finite_float(value: object) -> Optional[float]:
    if isinstance(value, (int, float)):
        return _float_or_none(value)
    if isinstance(value, (list, tuple)):
        for entry in value:
            if isinstance(entry, (int, float)) and (val := _float_or_none(entry)) is not None:
                return val
    return None


def _resolve_buildup_factor_seed(dataset: dict, *, buildup_factor_override: Optional[float]) -> float:
    if (override_val := _float_or_none(buildup_factor_override)) is not None:
        return override_val
    config = dataset.get("config")
    m666 = _extract_m666(config) if isinstance(config, dict) else None
    q_val = _extract_first_finite_float(m666.get("Q")) if isinstance(m666, dict) else None
    return q_val if q_val is not None else 0.0


def _arg_has_flag(args: Sequence[str], *flags: str) -> bool:
    return any(isinstance(a, str) and (a == f or a.startswith(f + "=")) for a in args for f in flags)


def _arg_value(args: Sequence[str], *flags: str) -> Optional[str]:
    for idx, arg in enumerate(args):
        if not isinstance(arg, str):
            continue
        for flag in flags:
            if arg == flag:
                return str(args[idx + 1]) if idx + 1 < len(args) else None
            if arg.startswith(flag + "="):
                return arg[len(flag) + 1 :]
    return None


def _noise_settings_from_dataset(dataset: Optional[dict]) -> Tuple[float, int]:
    cfg = dataset.get("config") if isinstance(dataset, dict) else None
    noise_cfg = cfg.get("encoder_noise") if isinstance(cfg, dict) else None
    if not isinstance(noise_cfg, dict):
        return float(DEFAULT_NOISE_SIGMA_FLOOR_DEG), int(DEFAULT_NOISE_MIN_SAMPLES)
    floor = _float_or_none(noise_cfg.get("sigma_floor_deg"))
    min_s = _float_or_none(noise_cfg.get("min_samples"))
    return (
        floor if floor is not None else float(DEFAULT_NOISE_SIGMA_FLOOR_DEG),
        int(min_s) if min_s is not None else int(DEFAULT_NOISE_MIN_SAMPLES),
    )


def _summarize_encoder_noise(dataset: Optional[dict]) -> Optional[dict]:
    sweeps = dataset.get("sweeps") if isinstance(dataset, dict) else None
    if not isinstance(sweeps, list):
        return None
    sigma_floor, min_samples = _noise_settings_from_dataset(dataset)
    total_points = points_with_sigma = low_samples = sigma_low = sigma_nonfinite = 0
    sigma_values: List[float] = []
    for sweep in sweeps:
        if not isinstance(sweep, dict) or not isinstance(sweep.get("data_points"), list):
            continue
        for point in sweep["data_points"]:
            if not isinstance(point, dict):
                continue
            total_points += 1
            sigmas = point.get("sigma")
            if not isinstance(sigmas, list):
                continue
            points_with_sigma += 1
            finite_s = [float(v) for v in sigmas if isinstance(v, (int, float)) and np.isfinite(v)]
            if len(finite_s) < len(sigmas):
                sigma_nonfinite += 1
            if any(v < sigma_floor for v in finite_s):
                sigma_low += 1
            sc = _float_or_none(point.get("sample_count"))
            if sc is not None and sc < min_samples:
                low_samples += 1
            sigma_values.extend(finite_s)
    if points_with_sigma == 0:
        return (
            {"total_points": total_points, "points_with_sigma": 0, "sigma_floor": sigma_floor, "min_samples": min_samples}
            if total_points > 0
            else None
        )
    return {
        "total_points": total_points,
        "points_with_sigma": points_with_sigma,
        "median_sigma": float(np.median(sigma_values)) if sigma_values else float("nan"),
        "sigma_floor": sigma_floor,
        "min_samples": min_samples,
        "low_samples": low_samples,
        "sigma_low": sigma_low,
        "sigma_nonfinite": sigma_nonfinite,
    }


def _resolve_rrf_target(collector_args: Sequence[str]) -> Tuple[str, bool, Optional[int]]:
    env_server = os.environ.get("RRF_SERVER_URL")
    server_arg = _arg_value(collector_args, "--server", "--rrf")
    server = server_arg or env_server or "http://localhost:8080"
    server_explicit = bool(server_arg or env_server)
    port = None
    if port_arg := _arg_value(collector_args, "--port"):
        try:
            parsed = int(port_arg)
            if parsed > 0:
                port = parsed
        except ValueError:
            pass
    if not server_explicit:
        port = port or DEFAULT_RRF_PORT
        server = f"http://localhost:{int(port)}"
    return server, server_explicit, port


def _apply_simulation_defaults(collector_args: Sequence[str], *, sim: bool) -> List[str]:
    args = list(collector_args)
    if sim:
        if not _arg_has_flag(args, "--sim", "--simulation"):
            args.append("--sim")
    elif not _arg_has_flag(args, "--no-ws"):
        args.append("--no-ws")
    if not _arg_has_flag(args, "--no-spawn-rrf-simulator"):
        args.append("--no-spawn-rrf-simulator")
    return args


def _collector_has_buildup_override(args: Sequence[str]) -> bool:
    return _arg_has_flag(
        args, "--preserve-buildup-factor", "--preserveBuildupFactor", "--force-buildup-factor", "--forceBuildupFactor"
    )


def _collector_has_base_radii_override(args: Sequence[str]) -> bool:
    return _arg_has_flag(args, "--force-base-radii", "--forceBaseRadii", "--base-radii")


def _format_csv_float_list(values: Sequence[float]) -> str:
    return ",".join(f"{float(v):.12g}" for v in values)


def _inject_spool_collection_args(
    collector_args: Sequence[str],
    *,
    find_radii_mode: str,
    find_buildup_mode: str,
    base_radii: Optional[Sequence[float]] = None,
    buildup_factor: Optional[float] = None,
) -> Tuple[List[str], bool]:
    _, _ = find_radii_mode, find_buildup_mode
    args, changed = list(collector_args), False
    if base_radii and not _collector_has_base_radii_override(args):
        radii_vals = [v for e in base_radii if (v := _float_or_none(e)) is not None]
        if radii_vals:
            args.extend(["--force-base-radii", _format_csv_float_list(radii_vals)])
            changed = True
    if buildup_factor is not None and not _collector_has_buildup_override(args):
        if (k_val := _float_or_none(buildup_factor)) is not None:
            args.extend(["--force-buildup-factor", f"{k_val:.12g}"])
            changed = True
    return args, changed


def catalogued_machine(machine_type: str) -> dict:
    """Return the machine catalogue entry named by an autocal machine type or alias."""
    return machines.machine(_normalize_machine_type(machine_type))


def _resolve_sim_config(
    *,
    machine_type: str,
    find_radii_mode: str,
    find_buildup_mode: str,
    firmware: str = "rrf",
    config: Optional[str] = None,
    rrf_config: Optional[str] = None,
    klipper_config: Optional[str] = None,
    layering: bool = False,
) -> str:
    env_name = "AUTOCAL_KLIPPER_SIM_CONFIG" if firmware == "klipper" else "AUTOCAL_RRF_SIM_CONFIG"
    override = (klipper_config if firmware == "klipper" else rrf_config) or config or os.environ.get(env_name)
    if override and override.strip():
        return override.strip()
    try:
        machine = catalogued_machine(machine_type)
    except ValueError as error:
        raise ValueError(f"No catalogued {firmware} simulator config for {machine_type}; specify --config") from error
    layered = (
        machine["line_layering"]
        or layering
        or _spool_mode_enabled(find_radii_mode)
        or _spool_mode_enabled(find_buildup_mode)
    )
    machine = machines.line_layering_variant(machine, layered)
    return machine["klipper_config"] if firmware == "klipper" else str(Path(machine["rrf_config"]).relative_to(RRF_SIM_VSD_PATH))


def _effective_hp_sim_reset(
    *, sim: bool, hp_sim_reset: bool, find_radii_mode: str, find_buildup_mode: str
) -> bool:
    """Reset hp-sim before collection when --sim is paired with explicit reset or spool search."""
    return bool(sim) and (
        bool(hp_sim_reset) or _spool_mode_enabled(find_radii_mode) or _spool_mode_enabled(find_buildup_mode)
    )


def _send_rrf_gcode(server: str, gcode: str, *, timeout_s: float = 5.0) -> str:
    req = urllib.request.Request(
        f"{server.rstrip('/')}/machine/code",
        data=gcode.encode("utf-8"),
        headers={"Content-Type": "text/plain"},
    )
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return resp.read().decode("utf-8", errors="replace")


def _wait_for_rrf_server(server: str, *, timeout_s: float = 7.0) -> None:
    deadline = time.monotonic() + max(0.1, float(timeout_s))
    while time.monotonic() < deadline:
        try:
            _send_rrf_gcode(server, "M115", timeout_s=1.5)
            return
        except Exception:
            time.sleep(0.25)
    raise RuntimeError(f"rrf_simulator at {server} did not become ready in time")


def _start_rrf_simulator(port: int, *, sim_config: Optional[str] = None) -> subprocess.Popen:
    from scripts.build_test_artifacts import rrf_simulator

    args = [str(rrf_simulator()), "--vsd", RRF_SIM_VSD_PATH, "-c", str(sim_config or RRF_SIM_DEFAULT_CONFIG), "--server", "-p", str(int(port))]
    return subprocess.Popen(args, cwd=str(REPO_ROOT), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def _stop_process(proc: Optional[subprocess.Popen]) -> None:
    if not proc or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        proc.kill()


def _format_m669_command(anchors: np.ndarray, machine_type: str) -> Optional[str]:
    _ = machine_type
    arr = np.asarray(anchors, dtype=float)
    if arr.ndim != 2 or arr.shape[0] == 0:
        return None
    if arr.shape[1] < 3:
        pad = np.zeros((arr.shape[0], 3), dtype=float)
        pad[:, : arr.shape[1]] = arr
        arr = pad
    return "M669 " + " ".join(
        f"{label}{a[0]:.2f}:{a[1]:.2f}:{a[2]:.2f}" for label, a in zip(m669_anchor_labels(arr.shape[0]), arr)
    )


def _m669_from_plan(plan: Dict[str, object]) -> Optional[str]:
    cal = plan.get("calibration")
    if isinstance(cal, dict) and isinstance(cal.get("gcode"), str) and cal["gcode"].strip().startswith("M669"):
        return cal["gcode"].strip()
    anchors = plan.get("anchors")
    return _format_m669_command(np.asarray(anchors, dtype=float), str(plan.get("machine_type", ""))) if anchors is not None else None


def _format_m666_vector(values: np.ndarray, *, fmt: str = ".4g") -> Optional[str]:
    arr = np.asarray(values, dtype=float).reshape(-1)
    return ":".join(f"{float(v):{fmt}}" for v in arr.tolist()) if arr.size and np.all(np.isfinite(arr)) else None


def _format_m666_from_length_model(length_model: object, *, measured_stiffness: object = None) -> Optional[str]:
    radii_spec = q_spec = s_spec = None
    buildup_vals = np.zeros(0, dtype=float)
    if isinstance(length_model, dict):
        radii = np.asarray(length_model.get("effective_radii_mm", length_model.get("modeled_radii_mm", [])), dtype=float).reshape(-1)
        radii_spec = _format_m666_vector(radii, fmt=".4g")
        buildup_vals = np.asarray(length_model.get("modeled_buildup_factor", []), dtype=float).reshape(-1)
        if not buildup_vals.size or not np.all(np.isfinite(buildup_vals)):
            k_scalar = _float_or_none(length_model.get("buildup_factor_k"))
            buildup_vals = np.asarray([k_scalar], dtype=float) if k_scalar is not None else np.zeros(0, dtype=float)
        if buildup_vals.size and np.all(np.isfinite(buildup_vals)):
            if buildup_vals.size > 1 and np.max(np.abs(buildup_vals - float(buildup_vals[0]))) > 1e-9:
                q_spec = _format_m666_vector(buildup_vals, fmt=".6g")
            else:
                q_spec = f"{float(buildup_vals[0]):.6g}"

    if isinstance(measured_stiffness, dict) and bool(measured_stiffness.get("export_m666_s", False)):
        provenance = measured_stiffness.get("stiffness_provenance")
        if provenance not in EXPORTABLE_M666_S_PROVENANCES:
            raise ValueError(
                f"Cannot export M666 S with stiffness_provenance={provenance!r}; "
                f"expected one of {sorted(EXPORTABLE_M666_S_PROVENANCES)} "
                "(M666 S is intrinsic L1 rope EA; see physics/semantic_registry.md)"
            )
        s_val = _float_or_none(measured_stiffness.get("intrinsic_rope_stiffness_n"))
        if s_val is None or s_val <= 0.0:
            raise ValueError(
                "Cannot export M666 S without a positive finite intrinsic_rope_stiffness_n "
                "(no fallback to ambiguous stiffness_n; see physics/semantic_registry.md)"
            )
        s_spec = f"{s_val:.1f}"

    if radii_spec is None and q_spec is None and s_spec is None:
        return None
    parts = ["M666"]
    if radii_spec is not None:
        parts.append(f"R{radii_spec}")
    if q_spec is not None:
        parts.append(f"Q{q_spec}")
        if np.any(buildup_vals != 0):
            parts.extend(("K0", "V0"))
    if s_spec is not None:
        parts.append(f"S{s_spec}")
    return " ".join(parts)


def _m666_from_plan(plan: Dict[str, object]) -> Optional[str]:
    command = _format_m666_from_length_model(plan.get("length_model"), measured_stiffness=plan.get("measured_stiffness"))
    dataset = plan.get("dataset") or {}
    m666 = (dataset.get("config") or {}).get("m666_before_data_collection") or {}
    if (
        command
        and dataset.get("spool_trace")
        and (_read_m666_value(command, "S") or 0) > 0
        and _read_m666_value(command, "V") is None
        and supports_strained_storage(m666)
    ):
        return command + " V1"
    return command


def _format_m666_1_from_measured_stiffness(measured_stiffness: object) -> Optional[str]:
    if not isinstance(measured_stiffness, dict) or not bool(measured_stiffness.get("export_m666_1_c", False)):
        return None
    raw_c = measured_stiffness.get("structural_compliance_mm_per_n")
    if raw_c is None:
        return None
    arr = np.asarray(raw_c, dtype=float).reshape(-1)
    if not arr.size or not np.all(np.isfinite(arr)) or np.any(arr < 0.0):
        return None
    return "M666.1 C" + ":".join(f"{float(v):.6f}" for v in arr.tolist())


def _m666_1_from_plan(plan: Dict[str, object]) -> Optional[str]:
    return _format_m666_1_from_measured_stiffness(plan.get("measured_stiffness"))


def _gcode_reply_error(reply: object) -> Optional[str]:
    if isinstance(reply, str) and (text := reply.strip()) and _GCODE_ERROR_RE.search(text):
        return text
    return None


def _read_m666_value(reply: str, letter: str) -> Optional[float]:
    match = re.search(rf"\b{letter}([-+\d.eE]+)(?=\s|$)", reply)
    return _float_or_none(match[1]) if match else None


def _enable_calibrated_flex(
    command: Optional[str], reply: str, *, known_rope_ea: Optional[float], fitted_storage: bool
) -> Optional[str]:
    """Apply supported compensation only after selecting the fit."""
    intrinsic_export = (_read_m666_value(command or "", "S") or 0) > 0
    live_ea = _read_m666_value(reply, "S")
    if not (intrinsic_export or (live_ea is not None and live_ea > 0 and live_ea == known_rope_ea)):
        return command
    parts = [command or "M666"]
    if (
        fitted_storage
        and _read_m666_value(reply, "Q") == 0
        and _read_m666_value(reply, "V") == 0
        and _read_m666_value(command or "", "V") is None
    ):
        parts.append("V1")
    if _read_m666_value(reply, "F") == 0:
        parts.append("F1")
    return " ".join(parts) if command or len(parts) > 1 else None


def _verify_applied_firmware_parameters(
    applied_commands: Sequence[str],
    *,
    m669_reply: Optional[str] = None,
    m666_reply: Optional[str] = None,
    m666_1_reply: Optional[str] = None,
) -> None:
    """Verify via readback that firmware accepted every sent M669/M666/M666.1 parameter."""
    replies = {"M669": (m669_reply or "").strip(), "M666": (m666_reply or "").strip(), "M666.1": (m666_1_reply or "").strip()}

    def _check_vec(command: str, text: str, prefix_re: str, letter: str, tol_fn, *, exact_len: bool = False, scalar_ok: bool = False) -> None:
        wanted = re.search(rf"^{prefix_re}\b.*\b{letter}([-+\d.eE:]+)", command)
        if not wanted:
            return
        reported = re.search(rf"\b{letter}([-+\d.eE:]+)", text)
        if not reported:
            raise RuntimeError(f"Firmware did not accept {command}: {text}")
        rep = [float(v) for v in reported.group(1).split(":")]
        want = [float(v) for v in wanted.group(1).split(":")]
        if scalar_ok and len(rep) == 1:
            ok = all(abs(rep[0] - w) <= tol_fn(w) for w in want)
        else:
            len_ok = (len(rep) == len(want)) if exact_len else (len(rep) >= len(want))
            ok = len_ok and all(abs(r - w) <= tol_fn(w) for r, w in zip(rep, want))
        if not ok:
            raise RuntimeError(f"Firmware did not accept {command}: {text}")

    for raw_cmd in applied_commands:
        command = str(raw_cmd or "").strip()
        if not command:
            continue
        if command.startswith("M669"):
            text = replies["M669"]
            if _gcode_reply_error(text):
                raise RuntimeError(f"Firmware reported error reading M669 after {command}: {text}")
            wanted = {m.group(1): tuple(float(m.group(i)) for i in (2, 3, 4)) for m in _M669_CMD_ANCHOR_RE.finditer(command)}
            if not wanted:
                continue
            reported = {m.group(1): tuple(float(m.group(i)) for i in (2, 3, 4)) for m in _M669_REPLY_ANCHOR_RE.finditer(text)} or {
                m.group(1): tuple(float(m.group(i)) for i in (2, 3, 4)) for m in _M669_CMD_ANCHOR_RE.finditer(text)
            }
            for label, coords in wanted.items():
                got = reported.get(label)
                if got is None or any(abs(a - b) > 0.05 for a, b in zip(coords, got)):
                    raise RuntimeError(f"Firmware did not accept {command}: {text}")
        elif command.startswith("M666.1"):
            text = replies["M666.1"]
            if _gcode_reply_error(text):
                raise RuntimeError(f"Firmware reported error reading M666.1 after {command}: {text}")
            _check_vec(command, text, r"M666\.1", "C", lambda w: max(1e-4, 1e-3 * abs(w)))
        elif command.startswith("M666"):
            text = replies["M666"]
            if _gcode_reply_error(text):
                raise RuntimeError(f"Firmware reported error reading M666 after {command}: {text}")
            _check_vec(command, text, "M666", "Q", lambda _: 1e-4, exact_len=True, scalar_ok=True)
            _check_vec(command, text, "M666", "R", lambda _: 0.05, scalar_ok=True)
            _check_vec(command, text, "M666", "S", lambda w: max(1.0, 1e-3 * abs(w)))
            for flag in "KVF":
                w = _read_m666_value(command, flag)
                if w is None:
                    continue
                r = _read_m666_value(text, flag)
                if flag in "KV" and w == 0 and r is None:
                    continue
                if r is None or abs(r - w) > (0.00005 if flag == "K" else 0):
                    raise RuntimeError(f"Firmware did not accept {command}: {text}")


def _estimate_anchor_covariance(info: np.ndarray, *, regularization: float) -> np.ndarray:
    mat = np.asarray(info, dtype=float)
    reg = float(regularization)
    if np.isfinite(reg) and reg > 0.0:
        mat = mat + reg * np.eye(mat.shape[0], dtype=float)
    return np.linalg.pinv(mat)


def _covariance_diag_std(cov: np.ndarray) -> Optional[np.ndarray]:
    arr = np.asarray(cov, dtype=float)
    if arr.ndim != 2 or arr.shape[0] != arr.shape[1] or not arr.shape[0]:
        return None
    std = np.sqrt(np.maximum(np.diag(arr), 0.0))
    return std if np.any(np.isfinite(std)) else None


def _covariance_report(cov: np.ndarray, *, top: int = 6, prefix: str = "std") -> str:
    std = _covariance_diag_std(cov)
    if std is None:
        return "covariance: n/a"
    parts = [f"p{i}={float(std[i]):.3g}mm" for i in np.argsort(-std)[: max(0, int(top))] if np.isfinite(std[i])]
    return f"{str(prefix) if prefix else 'std'}(" + ", ".join(parts) + ")"


def _covariance_scale_from_noise(noise_metrics: Optional[dict]) -> Tuple[Optional[float], Optional[str]]:
    if not isinstance(noise_metrics, dict):
        return None, None
    for key in ("chi2_red", "J"):
        scale = _float_or_none(noise_metrics.get(key))
        if scale is not None and scale > 0.0:
            return scale, key
    return None, None


def _scale_covariance(cov: np.ndarray, noise_metrics: Optional[dict]) -> Tuple[np.ndarray, Optional[float], Optional[str]]:
    arr = np.asarray(cov, dtype=float)
    if arr.ndim != 2 or arr.shape[0] != arr.shape[1]:
        return arr, None, None
    scale, label = _covariance_scale_from_noise(noise_metrics)
    return (arr * scale, scale, label) if scale is not None else (arr, None, None)


def _confidence_intervals(cov: np.ndarray, *, z_value: float = 1.96) -> Optional[Dict[str, object]]:
    std = _covariance_diag_std(cov)
    if std is None:
        return None
    z = float(z_value) if np.isfinite(z_value) and z_value > 0.0 else 1.96
    finite = np.isfinite(std)
    if not np.any(finite):
        return None
    ci_half = z * std
    return {
        "z": z,
        "std_mm": std.tolist(),
        "ci_half_mm": ci_half.tolist(),
        "max_std_mm": float(np.max(std[finite])),
        "max_ci_half_mm": float(np.max(ci_half[finite])),
    }


def _workspace_diag_mm(
    dataset: Optional[dict],
    anchors: Optional[np.ndarray],
    *,
    machine_type: Optional[str],
    num_anchors: Optional[int],
    dimensions: Optional[int],
) -> Optional[float]:
    dims = int(dimensions) if isinstance(dimensions, int) and dimensions > 0 else None
    cfg = dataset.get("config") if isinstance(dataset, dict) else None
    if isinstance(cfg, dict) and (travel := _float_or_none(cfg.get("max_travel_mm"))) is not None and travel > 0.0:
        return float(2.0 * travel * (np.sqrt(dims) if dims else 1.0))
    if anchors is not None:
        arr = np.asarray(anchors, dtype=float)
        if arr.ndim == 2 and arr.shape[0] >= 2:
            dists = np.linalg.norm(arr[:, None, :] - arr[None, :, :], axis=-1)
            finite = dists[np.isfinite(dists)]
            if finite.size and float(np.max(finite)) > 0.0:
                return float(np.max(finite))
    if machine_type is not None and num_anchors is not None and dimensions is not None:
        try:
            scale = float(np.sqrt(l2_scale_for_machine(str(machine_type), int(num_anchors), int(dimensions))))
            if np.isfinite(scale) and scale > 0.0:
                return scale
        except Exception:
            pass
    return None


def _build_ellipse_cost_function(
    dataset: dict,
    *,
    pointwise_residual_mode: str,
    pointwise_filtering: bool,
    pointwise_global_mad: bool,
    sweep_wise_filtering: bool,
    sweep_metric: str,
    use_noise_mean: bool,
    noise_normalized: bool,
    sigma_source: str,
) -> EllipseCostFunction:
    return EllipseCostFunction(
        dataset,
        pointwise_residual_mode=str(pointwise_residual_mode),
        pointwise_filtering=bool(pointwise_filtering),
        pointwise_global_mad=bool(pointwise_global_mad),
        sweep_wise_filtering=bool(sweep_wise_filtering),
        sweep_metric=str(sweep_metric),
        pointwise_filter_stage=2 if bool(pointwise_filtering) else 0,
        use_noise_mean=bool(use_noise_mean),
        noise_normalized=bool(noise_normalized),
        sigma_source=str(sigma_source),
    )


def _compute_tau_mad_rescore_from_rows(
    rows: Sequence[dict],
    *,
    cost_noise_normalized_old: Optional[float],
    chi2_red_old: Optional[float],
    sigma_model_mm: Optional[float],
    params_count: Optional[float] = None,
) -> Dict[str, object]:
    sigma_model = _float_or_none(sigma_model_mm)
    sigma_pos = sigma_model if (sigma_model is not None and sigma_model > 0.0) else None
    p_count = int(_float_or_none(params_count) or 0.0)

    def _mad_pair(vals: np.ndarray) -> Tuple[Optional[float], Optional[float]]:
        fin = vals[np.isfinite(vals)]
        if not fin.size:
            return None, None
        mad = float(np.median(np.abs(fin - float(np.median(fin)))))
        madn = float(_TAU_MAD_SCALE * mad)
        return (mad if np.isfinite(mad) else None), (madn if np.isfinite(madn) and madn >= 0.0 else None)

    def _mean_and_chi2(sq_vals: np.ndarray) -> Tuple[Optional[float], Optional[float]]:
        if not sq_vals.size:
            return None, None
        dof = int(sq_vals.size) - p_count
        return float(np.mean(sq_vals)), (float(np.sum(sq_vals) / dof) if dof > 0 else None)

    def _linear_slope(x_vals: np.ndarray, y_vals: np.ndarray) -> Optional[float]:
        fin = np.isfinite(x_vals) & np.isfinite(y_vals)
        if int(np.sum(fin)) < 2:
            return None
        xc = x_vals[fin] - float(np.mean(x_vals[fin]))
        denom = float(np.dot(xc, xc))
        if not np.isfinite(denom) or denom <= 0.0:
            return None
        return _float_or_none(float(np.dot(xc, y_vals[fin] - float(np.mean(y_vals[fin]))) / denom))

    def _robust_line_fit(x_vals: np.ndarray, y_vals: np.ndarray) -> Tuple[Optional[float], Optional[float]]:
        fin = np.isfinite(x_vals) & np.isfinite(y_vals)
        x, y = x_vals[fin], y_vals[fin]
        if not x.size:
            return None, None
        if x.size == 1:
            return float(y[0]), 0.0
        design = np.column_stack([np.ones_like(x), x])
        try:
            beta = np.linalg.lstsq(design, y, rcond=None)[0]
        except np.linalg.LinAlgError:
            return None, None
        if beta.size != 2 or not np.all(np.isfinite(beta)):
            return None, None
        for _ in range(6):
            resid = y - design @ beta
            _, scale = _mad_pair(resid)
            if scale is None or scale <= 1e-12:
                break
            cutoff = 1.345 * scale
            abs_r = np.abs(resid)
            w = np.where(abs_r > cutoff, cutoff / np.maximum(abs_r, 1e-12), 1.0)
            try:
                beta_new = np.linalg.lstsq(design * w[:, None], y * w, rcond=None)[0]
            except np.linalg.LinAlgError:
                break
            if beta_new.size != 2 or not np.all(np.isfinite(beta_new)):
                break
            converged = np.linalg.norm(beta_new - beta) <= 1e-9 * max(1.0, float(np.linalg.norm(beta)))
            beta = beta_new
            if converged:
                break
        return float(beta[0]), float(beta[1])

    inlier_tau_mm: List[float] = []
    inlier_cutoffs: List[float] = []
    d_list, r_list, r_abs_list, z_list, sig_list = [], [], [], [], []
    inlier_z_by_sweep: Dict[str, List[float]] = {}
    inlier_mm_by_sweep: Dict[str, List[float]] = {}
    inlier_abs_z_by_sweep: Dict[str, List[float]] = {}
    clipped_by_sweep: Dict[str, int] = {}
    total_by_sweep: Dict[str, int] = {}
    total_rows = 0

    for row in rows:
        if not isinstance(row, dict):
            continue
        total_rows += 1
        sid = str(row.get("sweep_id", ""))
        total_by_sweep[sid] = total_by_sweep.get(sid, 0) + 1
        res_mm = _float_or_none(row.get("residual_mm"))
        if res_mm is None:
            continue
        cutoff_mm = _float_or_none(row.get("cutoff_mm"))
        if cutoff_mm is not None and res_mm > cutoff_mm + 1e-12:
            clipped_by_sweep[sid] = clipped_by_sweep.get(sid, 0) + 1
            continue
        clipped_by_sweep.setdefault(sid, 0)
        if cutoff_mm is not None:
            inlier_cutoffs.append(cutoff_mm)
        res_mm_s = _float_or_none(row.get("residual_mm_signed"))
        if res_mm_s is None:
            res_mm_s = res_mm
        res_z_s = _float_or_none(row.get("residual_z_signed"))
        if res_z_s is None and (rz := _float_or_none(row.get("residual_z"))) is not None:
            res_z_s = abs(rz)
        if res_z_s is None and sigma_pos is not None:
            res_z_s = res_mm_s / sigma_pos
        if res_z_s is not None:
            inlier_z_by_sweep.setdefault(sid, []).append(res_z_s)
            inlier_abs_z_by_sweep.setdefault(sid, []).append(abs(res_z_s))
        inlier_mm_by_sweep.setdefault(sid, []).append(res_mm_s)
        inlier_tau_mm.append(res_mm_s)
        ld, ls = _float_or_none(row.get("l_drive_mm")), _float_or_none(row.get("l_sensor_mm"))
        if ld is None or ls is None:
            continue
        dist = 0.5 * (ld + ls)
        if np.isfinite(dist):
            d_list.append(dist)
            r_list.append(res_mm_s)
            r_abs_list.append(abs(res_mm))
            sig_pt = (
                _float_or_none(abs(res_mm_s / res_z_s))
                if (res_z_s is not None and abs(res_z_s) > 1e-12)
                else None
            )
            if sig_pt is None or sig_pt <= 0.0:
                sig_pt = sigma_pos
            z_list.append(res_z_s if res_z_s is not None else float("nan"))
            sig_list.append(sig_pt if sig_pt is not None else float("nan"))

    inlier_cutoff_mm = float(np.median(inlier_cutoffs)) if inlier_cutoffs else None
    _, tau_mad_mm = _mad_pair(np.asarray(inlier_tau_mm, dtype=float))
    d_arr = np.asarray(d_list, dtype=float)
    r_arr = np.asarray(r_list, dtype=float)
    r_abs_arr = np.asarray(r_abs_list, dtype=float)
    z_arr = np.asarray(z_list, dtype=float)
    sigma_arr = np.asarray(sig_list, dtype=float)

    slope_signed = _linear_slope(d_arr, r_arr)
    slope_abs = _linear_slope(d_arr, r_abs_arr)
    slope_sq = _linear_slope(d_arr, r_arr * r_arr)

    bins = ("near", "mid", "far")
    bin_counts = {k: 0 for k in bins}
    bin_mad: Dict[str, Optional[float]] = {k: None for k in bins}
    bin_madn: Dict[str, Optional[float]] = {k: None for k in bins}
    bin_mad_deb: Dict[str, Optional[float]] = {k: None for k in bins}
    bin_madn_deb: Dict[str, Optional[float]] = {k: None for k in bins}
    tau_bin_deb: Dict[str, Optional[float]] = {k: None for k in bins}
    tau_d_centers, tau_d_spreads = [], []
    bin_masks: Dict[str, np.ndarray] = {k: np.zeros(0, dtype=bool) for k in bins}

    if d_arr.size:
        q1, q2 = np.quantile(d_arr, [1.0 / 3.0, 2.0 / 3.0])
        bin_masks = {"near": d_arr <= q1, "mid": (d_arr > q1) & (d_arr <= q2), "far": d_arr > q2}
        for key, mask in bin_masks.items():
            cnt = int(np.sum(mask))
            bin_counts[key] = cnt
            if cnt <= 0:
                continue
            mad, madn = _mad_pair(r_arr[mask])
            bin_mad[key], bin_madn[key] = mad, madn
            if cnt >= 2 and madn is not None and (dc := _float_or_none(np.median(d_arr[mask]))) is not None:
                tau_d_centers.append(dc)
                tau_d_spreads.append(madn)

    bias_int = bias_slope = cost_after_bias = chi2_after_bias = None
    cost_3bin = chi2_3bin = scale_3bin = None
    if d_arr.size:
        bias_int, bias_slope = _robust_line_fit(d_arr, r_arr)
        if bias_int is not None and bias_slope is not None:
            r_deb = r_arr - (bias_int + bias_slope * d_arr)
            sig_eff = np.where(np.isfinite(sigma_arr) & (sigma_arr > 0.0), sigma_arr, sigma_pos or np.nan)
            valid_sig = np.isfinite(sig_eff) & (sig_eff > 0.0)
            z_deb = np.where(valid_sig, r_deb / np.where(valid_sig, sig_eff, 1.0), np.nan)
            z_fin = z_deb[np.isfinite(z_deb)]
            cost_after_bias, chi2_after_bias = _mean_and_chi2(z_fin**2)
            for key, mask in bin_masks.items():
                if mask.size == r_deb.size and int(np.sum(mask)) > 0:
                    mad, madn = _mad_pair(r_deb[mask])
                    bin_mad_deb[key], bin_madn_deb[key], tau_bin_deb[key] = mad, madn, madn
            if sigma_pos is not None:
                _, tau_global_deb = _mad_pair(r_deb)
                tau_pt = np.full_like(r_deb, tau_global_deb if tau_global_deb is not None else np.nan)
                for key, mask in bin_masks.items():
                    if mask.size == tau_pt.size and tau_bin_deb[key] is not None:
                        tau_pt[mask] = float(tau_bin_deb[key])
                valid = np.isfinite(tau_pt) & (tau_pt >= 0.0) & np.isfinite(z_deb)
                if np.any(valid):
                    sig_sq = sigma_pos**2 + tau_pt[valid] ** 2
                    good = np.isfinite(sig_sq) & (sig_sq > 0.0)
                    if np.any(good):
                        weighted = (z_deb[valid][good] ** 2) * (sigma_pos**2 / sig_sq[good])
                        cost_3bin, chi2_3bin = _mean_and_chi2(weighted)
                        if cost_3bin is not None and cost_after_bias is not None and cost_after_bias > 0.0:
                            scale_3bin = float(cost_3bin / cost_after_bias)

    per_sweep_summary: Dict[str, Dict[str, object]] = {}
    per_sweep_bias_medians: Dict[str, float] = {}
    per_sweep_medians, per_sweep_mads, per_sweep_tails, demeaned_mm, demeaned_z = [], [], [], [], []
    for sid in sorted(set(total_by_sweep) | set(inlier_mm_by_sweep) | set(inlier_z_by_sweep)):
        rmm = np.asarray(inlier_mm_by_sweep.get(sid, []), dtype=float)
        rz = np.asarray(inlier_z_by_sweep.get(sid, []), dtype=float)
        raz = np.asarray(inlier_abs_z_by_sweep.get(sid, []), dtype=float)
        med = mad = p95 = mean_az = tail_f = None
        if rmm.size:
            med = float(np.median(rmm))
            per_sweep_bias_medians[sid] = med
            if np.isfinite(med):
                per_sweep_medians.append(med)
            mad = _float_or_none(np.median(np.abs(rmm - med)))
            if mad is not None and mad > 0.0:
                per_sweep_mads.append(mad)
            p95 = _float_or_none(np.percentile(np.abs(rmm), 95))
            if p95 is not None and mad is not None and mad > 0.0 and (tf := _float_or_none(p95 / mad)) is not None:
                tail_f = tf
                per_sweep_tails.append(tf)
            demeaned_mm.extend((rmm - med).tolist())
        if rz.size:
            demeaned_z.extend((rz - float(np.median(rz))).tolist())
        if raz.size:
            mean_az = _float_or_none(np.mean(raz))
        per_sweep_summary[sid] = {
            "median_residual_mm": med,
            "mad_residual_mm": mad,
            "p95_abs_residual_mm": p95,
            "mean_abs_z": mean_az,
            "tail_factor": tail_f,
            "clipped_points": int(clipped_by_sweep.get(sid, 0)),
            "inlier_points": int(rmm.size),
            "total_points": int(total_by_sweep.get(sid, 0)),
        }

    per_sweep_demean: Dict[str, object] = {}
    eps = float(np.finfo(float).eps)
    if demeaned_mm:
        dmm = np.asarray(demeaned_mm, dtype=float)
        mad_raw, madn_raw = _mad_pair(dmm)
        p95_dm = float(np.percentile(np.abs(dmm), 95))
        if madn_raw is not None and madn_raw + eps > 0.0:
            per_sweep_demean["tail_ratio"] = float(p95_dm / (madn_raw + eps))
        per_sweep_demean.update(p95_abs_residual_mm=p95_dm, mad_abs_residual_mm=mad_raw, madn_residual_mm=madn_raw)
    if per_sweep_medians and per_sweep_mads:
        med_mad = _float_or_none(np.median(per_sweep_mads))
        if med_mad is not None and med_mad > 0.0:
            if (nsb := _float_or_none(abs(float(np.mean(per_sweep_medians))) / (med_mad + eps))) is not None:
                per_sweep_demean["normalized_sweep_bias"] = nsb
    if per_sweep_tails and (tfm := _float_or_none(np.median(per_sweep_tails))) is not None:
        per_sweep_demean["tail_factor_median"] = tfm
    if len(per_sweep_bias_medians) >= 2:
        vals = np.asarray(list(per_sweep_bias_medians.values()), dtype=float)
        per_sweep_demean["sweep_bias_span_mm"] = float(np.max(vals) - np.min(vals))
    if demeaned_z:
        z_fin = np.asarray(demeaned_z, dtype=float)
        z_fin = z_fin[np.isfinite(z_fin)]
        if z_fin.size:
            c_dm, chi2_dm = _mean_and_chi2(z_fin**2)
            per_sweep_demean["cost_noise_normalized_demeaned"] = c_dm
            if chi2_dm is not None:
                per_sweep_demean["chi2_red_demeaned"] = chi2_dm
            per_sweep_demean["n_obs_demeaned"] = int(z_fin.size)

    cost_old, chi2_old = _float_or_none(cost_noise_normalized_old), _float_or_none(chi2_red_old)
    sigma_eff_mm = rescore_scale = cost_rescored = chi2_rescored = None
    tau0 = tau1 = tau_d_scale = cost_tau_d = chi2_tau_d = cost_tau_d_dir = chi2_tau_d_dir = None
    if sigma_pos is not None and tau_mad_mm is not None:
        se = _float_or_none(np.sqrt(sigma_pos**2 + tau_mad_mm**2))
        if se is not None and se > 0.0:
            sigma_eff_mm = se
            sc = _float_or_none((sigma_pos**2) / (se**2))
            if sc is not None and sc > 0.0:
                rescore_scale = sc
                cost_rescored = cost_old * sc if cost_old is not None else None
                chi2_rescored = chi2_old * sc if chi2_old is not None else None

    if sigma_pos is not None:
        t0_sq = t1_sq = None
        if len(tau_d_centers) >= 2:
            x, y = np.asarray(tau_d_centers, dtype=float) ** 2, np.asarray(tau_d_spreads, dtype=float) ** 2
            fin = np.isfinite(x) & np.isfinite(y)
            if int(np.sum(fin)) >= 2:
                coeffs, *_ = np.linalg.lstsq(np.column_stack([np.ones(int(np.sum(fin))), x[fin]]), y[fin], rcond=None)
                t0_sq, t1_sq = max(float(coeffs[0]), 0.0), max(float(coeffs[1]), 0.0)
        if t0_sq is None and tau_mad_mm is not None:
            t0_sq, t1_sq = max(tau_mad_mm**2, 0.0), 0.0
        if t0_sq is not None and t1_sq is not None:
            tau0, tau1 = _float_or_none(np.sqrt(t0_sq)), _float_or_none(np.sqrt(t1_sq))
            if tau0 is not None and tau1 is not None and d_arr.size:
                sig_d_sq = sigma_pos**2 + tau0**2 + (tau1 * d_arr) ** 2
                valid = np.isfinite(sig_d_sq) & (sig_d_sq > 0.0)
                if np.any(valid):
                    sc_arr = (sigma_pos**2) / sig_d_sq[valid]
                    ratio = float(np.mean(sc_arr))
                    if z_arr.size == d_arr.size:
                        z2 = z_arr[valid] ** 2
                        fin_z = np.isfinite(z2)
                        if np.any(fin_z):
                            weighted = z2[fin_z] * sc_arr[fin_z]
                            cost_tau_d_dir, chi2_tau_d_dir = _mean_and_chi2(weighted)
                            base = _float_or_none(np.mean(z2[fin_z]))
                            if base is not None and base > 0.0 and cost_tau_d_dir is not None:
                                ratio = float(cost_tau_d_dir / base)
                    if np.isfinite(ratio) and ratio > 0.0:
                        tau_d_scale = ratio
                        cost_tau_d = cost_old * ratio if cost_old is not None else None
                        chi2_tau_d = chi2_old * ratio if chi2_old is not None else None

    coh_ratio = (
        float(chi2_tau_d_dir / chi2_3bin)
        if (chi2_tau_d_dir is not None and chi2_3bin is not None and abs(chi2_3bin) > 0.0)
        else None
    )

    return {
        "tau_mad_mm": tau_mad_mm,
        "tau_mad_inlier_points": len(inlier_tau_mm),
        "tau_mad_total_points": total_rows,
        "inlier_cutoff_mm": inlier_cutoff_mm,
        "n_inlier_rows_used_for_tau": len(inlier_tau_mm),
        "cost_noise_normalized_old": cost_old,
        "cost_noise_normalized_rescored": cost_rescored,
        "chi2_red_old": chi2_old,
        "chi2_red_rescored": chi2_rescored,
        "sigma_model_rescore_mm": sigma_model,
        "sigma_eff_mm": sigma_eff_mm,
        "noise_rescore_scale": rescore_scale,
        "residual_vs_distance_slope_inliers": slope_signed,
        "residual_vs_distance_slope": slope_signed,
        "residual_abs_vs_distance_slope": slope_abs,
        "residual_sq_vs_distance_slope": slope_sq,
        "distance_bin_mad_mm": bin_mad,
        "distance_bin_madn_mm": bin_madn,
        "distance_bin_mad_debiased_mm": bin_mad_deb,
        "distance_bin_madn_debiased_mm": bin_madn_deb,
        "distance_bin_counts": bin_counts,
        "bias_vs_distance_intercept_mm": bias_int,
        "bias_vs_distance_slope_inliers": bias_slope,
        "bias_vs_distance_slope_mm_per_mm": bias_slope,
        "cost_after_bias_diagnostic": cost_after_bias,
        "chi2_red_after_bias_diagnostic": chi2_after_bias,
        "tau_d_tau0_mm": tau0,
        "tau_d_tau1_per_mm": tau1,
        "tau_d_rescore_scale": tau_d_scale,
        "cost_noise_normalized_tau_d": cost_tau_d,
        "chi2_red_tau_d": chi2_tau_d,
        "cost_noise_normalized_rescored_tau_d": cost_tau_d,
        "chi2_red_rescored_tau_d": chi2_tau_d,
        "cost_noise_normalized_tau_d_trimmed_direct": cost_tau_d_dir,
        "chi2_red_tau_d_trimmed_direct": chi2_tau_d_dir,
        "tau_3bin_debiased_mm": tau_bin_deb,
        "tau_3bin_debiased_rescore_scale": scale_3bin,
        "chi2_red_tau_3bin_debiased_trimmed_direct": chi2_3bin,
        "cost_noise_normalized_rescored_tau_3bin_debiased": cost_3bin,
        "chi2_red_rescored_tau_3bin_debiased": chi2_3bin,
        "trimmed_coherence_ratio_tau_d_over_tau_3bin_debiased": coh_ratio,
        "tail_ratio": per_sweep_demean.get("tail_ratio"),
        "normalized_sweep_bias": per_sweep_demean.get("normalized_sweep_bias"),
        "tail_factor_median": per_sweep_demean.get("tail_factor_median"),
        "per_sweep_residual_summary": per_sweep_summary,
        "per_sweep_bias_medians_mm": per_sweep_bias_medians,
        "per_sweep_demean": per_sweep_demean,
    }


def _evaluate_cost_at_anchors(
    dataset: dict,
    anchors: np.ndarray,
    *,
    pointwise_residual_mode: str,
    pointwise_filtering: bool,
    pointwise_global_mad: bool,
    sweep_wise_filtering: bool,
    sweep_metric: str,
    use_noise_mean: bool,
    noise_normalized: bool,
    sigma_source: str,
) -> float:
    cost_fn = _build_ellipse_cost_function(
        dataset,
        pointwise_residual_mode=pointwise_residual_mode,
        pointwise_filtering=pointwise_filtering,
        pointwise_global_mad=pointwise_global_mad,
        sweep_wise_filtering=sweep_wise_filtering,
        sweep_metric=sweep_metric,
        use_noise_mean=use_noise_mean,
        noise_normalized=noise_normalized,
        sigma_source=sigma_source,
    )
    return float(cost_fn.evaluate(np.asarray(anchors, dtype=float).ravel()))


_DEFAULT_EVALUATE_COST_AT_ANCHORS = _evaluate_cost_at_anchors


def _unique_path(path: Path) -> Path:
    if not path.exists():
        return path
    for idx in range(1, 10_000):
        candidate = path.with_name(f"{path.stem}_{idx}{path.suffix}")
        if not candidate.exists():
            return candidate
    raise RuntimeError(f"Could not find available filename for {path}")


def _merge_sweep_datasets(base: dict, new: dict, *, check_archive_readings=None) -> dict:
    if not isinstance(base, dict) or not isinstance(new, dict):
        raise TypeError("datasets must be dicts")
    for key in ("machine_type", "num_anchors", "dimensions"):
        if base.get(key) != new.get(key):
            raise ValueError(f"Cannot merge datasets with different {key}: {base.get(key)!r} vs {new.get(key)!r}")
    base_sweeps, new_sweeps = base.get("sweeps"), new.get("sweeps")
    if not isinstance(base_sweeps, list) or not isinstance(new_sweeps, list):
        raise ValueError("Invalid sweep datasets (missing sweeps list)")
    rejections = [*base.get("acquisition_rejections", []), *new.get("acquisition_rejections", [])]
    trace = (
        {"spool_trace": _merge_spool_traces(base.get("spool_trace"), new.get("spool_trace"), check_archive_readings=check_archive_readings)}
        if base.get("spool_trace") or new.get("spool_trace")
        else {}
    )
    if not new_sweeps and new.get("acquisition_rejections"):
        return {**base, "acquisition_rejections": rejections, **trace}
    base_proj, new_proj = resolve_projection_mode(base), resolve_projection_mode(new)
    if base_proj is not None and new_proj is not None and base_proj != new_proj:
        raise ValueError("Cannot merge projected and nonprojected sweep datasets")
    merged_sweeps = [s for s in (*base_sweeps, *new_sweeps) if isinstance(s, dict)]
    _renumber_sweeps(merged_sweeps)
    merged = {**base, "timestamp": datetime.now().isoformat(), "sweeps": merged_sweeps, **trace}
    if rejections:
        merged["acquisition_rejections"] = rejections
    if isinstance(new.get("config"), dict):
        if not isinstance(merged.get("config"), dict):
            merged["config"] = dict(new["config"])
        else:
            updated = dict(merged["config"])
            for key in (
                "m666_adjusted_by_data_collector", "m666_before_data_collection", "m666",
                "m666_after", "m666_before", "m669", "m92", "mm_per_degree", "notes",
            ):
                if key in new["config"]:
                    updated[key] = new["config"][key]
            if "force_tuning" in new["config"] or "torque_tuning" in new["config"]:
                updated["force_tuning"] = new["config"].get("force_tuning") or new["config"].get("torque_tuning")
            merged["config"] = updated
    resolved_proj = base_proj if base_proj is not None else new_proj
    if resolved_proj is not None:
        cfg = dict(merged.get("config") or {})
        cfg["noise_model"] = {**(cfg.get("noise_model") if isinstance(cfg.get("noise_model"), dict) else {}), "project_zero_tension": resolved_proj}
        merged["config"] = cfg
    return merged


def _merge_spool_traces(base: Optional[list], new: Optional[list], *, check_archive_readings=None) -> list:
    """Merge collector spool-trace sessions in order, checking continuity across sessions."""
    from autocal.spool_replay import check_observation_snapshot_extends

    if not all(isinstance(trace, list) for trace in (base or [], new or [])):
        raise ValueError("spool_trace predates collector sessions; delete it to merge")
    merged = list(base or [])
    for segment in new or []:
        sessions = [prev.get("session_id") for prev in merged]
        if segment.get("session_id") in sessions:
            idx = sessions.index(segment["session_id"])
            short, long = sorted((merged[idx], segment), key=lambda trace: trace["read_count"])
            check_observation_snapshot_extends(short, long)
            if check_archive_readings is not None:
                check_archive_readings(short, long)
            merged[idx] = long
            continue
        before = next((prev for prev in reversed(merged) if prev["read"]), None)
        if before and segment["read"]:
            if before["mm_per_degree"] != segment["mm_per_degree"]:
                raise ValueError("spool_trace sessions use different mm_per_degree")
            jump = [
                abs(b[-1] - a[0]) * scale
                for b, a, scale in zip(before["angles_deg"], segment["angles_deg"], segment["mm_per_degree"])
                if b[-1] is not None and a[0] is not None
            ]
            if max(jump, default=0.0) > SPOOL_TRACE_JOIN_TOLERANCE_MM:
                raise ValueError(
                    f"spool_trace session {segment['session_id']!r} starts {max(jump):.2f} mm from where "
                    "the previous one stopped: the encoders were re-referenced or the machine moved outside the collector"
                )
        merged.append(segment)
    return merged


def _renumber_sweeps(sweeps: Sequence[dict]) -> None:
    for idx, sweep in enumerate(sweeps, start=1):
        if isinstance(sweep, dict):
            sweep["id"] = f"sweep_{idx:03d}"


def _write_sweep_config_file(path: Path, cfg: SweepConfig) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"[{','.join(str(i) for i in cfg.fixed_anchors)}] {int(cfg.drive_anchor)} {int(cfg.sensor_anchor)}\n", encoding="utf-8")


def _write_bootstrap_sweep_config(path: Path, *, machine_type: str, max_sweeps: int = 3) -> int:
    mt = _normalize_machine_type(machine_type) or str(machine_type)
    config = MachineConfig.from_type(MachineType(str(mt)))
    selected = select_representative_configs(generate_sweep_configs(config), config, max_sweeps=max(1, int(max_sweeps)))
    if not selected:
        raise ValueError(f"Unable to generate bootstrap sweep config for machine type '{mt}'")
    lines = [
        f"[{','.join(str(int(v)) for v in cfg['fixed_anchors'])}] {int(cfg['drive_anchor'])} {int(cfg['sensor_anchor'])}"
        for cfg in selected
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(lines)


def _fixed_targets_spec(cfg: SweepConfig) -> str:
    return ",".join(str(float(v)) for v in cfg.fixed_deltas_mm)


def _suggested_collect_command(
    cfg_path: Path,
    cfg: SweepConfig,
    *,
    machine_type: str,
    output_file: Optional[Path] = None,
    completed_sweeps: Optional[int] = None,
    extra_args: Sequence[str] = (),
) -> List[str]:
    cmd = [
        "node", "autocal/control/cli/collect_sweep_data.mjs",
        "--machineType", str(machine_type),
        "--sweep-config-file", str(cfg_path),
        "--fixed-targets", _fixed_targets_spec(cfg),
    ]
    owned = {"--machineType", "--machine-type", "--sweep-config-file", "--sweep-config", "--sweepFile", "--fixed-targets", "--fixedTargets", "--fixed-target"}
    if output_file is not None:
        cmd.extend(["--output-file", str(output_file)])
        owned.update(("--output-file", "--output", "--out"))
    if completed_sweeps is not None:
        cmd.extend(["--completed-sweeps", str(int(completed_sweeps))])
        owned.add("--completed-sweeps")
    forwarded = iter(extra_args)
    for arg in forwarded:
        s = str(arg)
        if s.split("=", 1)[0] in owned:
            if "=" not in s:
                next(forwarded, None)
        elif s != "--hp-sim-reset":
            cmd.append(s)
    return cmd


def _parse_csv_floats(spec: Optional[str]) -> Optional[List[float]]:
    if spec is None:
        return None
    out = [v for p in str(spec).split(",") if p.strip() and (v := _float_or_none(p.strip())) is not None]
    return out or None


def _parse_min_max_bounds(spec: Optional[str], *, label: str) -> Optional[Tuple[float, float]]:
    if spec is None or not (text := str(spec).strip()):
        return None
    parts = [p.strip() for p in text.split(",")]
    if len(parts) != 2:
        raise ValueError(f"{label} must be 'min,max'")
    try:
        lo, hi = float(parts[0]), float(parts[1])
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must contain numeric min,max") from exc
    if not (np.isfinite(lo) and np.isfinite(hi)):
        raise ValueError(f"{label} min/max must be finite")
    if hi <= lo:
        raise ValueError(f"{label} requires max > min")
    return lo, hi


def _normalize_choice(value: Optional[str], default: str, choices: Sequence[str], name: str, aliases: Dict[str, str] = {}) -> str:
    text = str(value or default).strip().lower()
    text = aliases.get(text, text)
    if text not in choices:
        raise ValueError(f"invalid {name} '{value}', expected one of: {', '.join(choices)}")
    return text


def _normalize_spool_find_mode(mode: Optional[str]) -> str:
    return _normalize_choice(
        mode, "off", _SPOOL_FIND_MODE_CHOICES, "spool find mode",
        {"none": "off", "false": "off", "0": "off", "true": "per-anchor", "1": "per-anchor", "on": "per-anchor", "yes": "per-anchor"},
    )


def _spool_mode_enabled(mode: str) -> bool:
    return _normalize_spool_find_mode(mode) != "off"


def _normalize_theta0_mode(mode: Optional[str]) -> str:
    return _normalize_choice(mode, "zero", _THETA0_MODE_CHOICES, "theta0 mode")


def _normalize_optimizer_mode(mode: Optional[str]) -> str:
    return _normalize_choice(mode, "fast", _OPTIMIZER_MODE_CHOICES, "optimizer mode")


def _apply_optimizer_mode_env(mode: Optional[str]) -> str:
    """Map CLI optimizer mode to solver/JAX environment settings."""
    mode_norm = _normalize_optimizer_mode(mode)
    os.environ["AUTOCAL_OPTIMIZER_MODE"] = mode_norm
    if mode_norm == "legacy":
        os.environ["AUTOCAL_DISABLE_JAX_OBJECTIVE"] = "1"
    else:
        os.environ.pop("AUTOCAL_DISABLE_JAX_OBJECTIVE", None)
    os.environ["AUTOCAL_JAX_LBFGSB_MODE"] = "jac" if mode_norm == "fast" else "fun"
    return mode_norm


def _normalize_filter_schedule_pass(pass_name: object, *, label: str = "--filter-schedule") -> str:
    mapping = {"0": "warmup", "warmup": "warmup", "1": "dynamic", "dynamic": "dynamic", "2": "constant", "constant": "constant"}
    norm = mapping.get(str(pass_name or "").strip().lower())
    if norm is None:
        raise ValueError(f"{label} allows only warmup,dynamic,constant or 0,1,2; got '{pass_name}'")
    return norm


def _parse_filter_schedule(spec: Optional[Any], *, label: str = "--filter-schedule") -> Tuple[str, ...]:
    if spec is None:
        return tuple(_DEFAULT_FILTER_SCHEDULE)
    parts = [str(v).strip() for v in spec] if isinstance(spec, (list, tuple, set)) else [p.strip() for p in str(spec).strip().split(",")]
    out: List[str] = []
    mask_ready = False
    for idx, raw_part in enumerate(parts, start=1):
        if not raw_part:
            continue
        p = _normalize_filter_schedule_pass(raw_part, label=label)
        if p == "warmup":
            mask_ready = False
        elif p == "dynamic":
            mask_ready = True
        elif not mask_ready:
            raise ValueError(
                f"{label} pass {idx} cannot be constant without a prior dynamic pass "
                "since the most recent warmup. At least one dynamic pass is required "
                "between a warmup pass and a constant pass."
            )
        out.append(p)
    if not out:
        raise ValueError(f"{label} must list one or more passes. Example: warmup,warmup,warmup,dynamic")
    return tuple(out)


def _mode_opt_dim(mode: str, *, num_anchors: int) -> int:
    norm = _normalize_spool_find_mode(mode)
    return 0 if norm == "off" else (1 if norm == "global" else int(num_anchors))


def _resolve_r0_bounds(
    base_radii_mm: np.ndarray, *, find_radii_mode: str, r0_bounds: Optional[Tuple[float, float]]
) -> Tuple[np.ndarray, np.ndarray]:
    base = np.asarray(base_radii_mm, dtype=float).reshape(-1)
    if not base.size:
        raise ValueError("missing base_radii_mm")
    mode = _normalize_spool_find_mode(find_radii_mode)
    if mode == "global":
        lo, hi = (float(r0_bounds[0]), float(r0_bounds[1])) if r0_bounds is not None else (float(np.max(base)), float(np.max(base)) * 1.5)
        lo = max(lo, 1e-6)
        if not (np.isfinite(lo) and np.isfinite(hi) and hi > lo):
            raise ValueError("invalid global r0 bounds")
        return np.asarray([lo], dtype=float), np.asarray([hi], dtype=float)
    lo = np.full(base.shape, max(float(r0_bounds[0]), 1e-6)) if r0_bounds is not None else np.maximum(base, 1e-6)
    hi = np.full(base.shape, float(r0_bounds[1])) if r0_bounds is not None else np.maximum(base * 1.5, lo + 1e-6)
    if np.any(~np.isfinite(lo)) or np.any(~np.isfinite(hi)) or np.any(hi <= lo):
        raise ValueError("invalid per-anchor r0 bounds")
    return lo, hi


def _resolve_b_bounds(
    modeled_buildup_factor: np.ndarray, *, find_buildup_mode: str, b_bounds: Optional[Tuple[float, float]]
) -> Tuple[np.ndarray, np.ndarray]:
    mode = _normalize_spool_find_mode(find_buildup_mode)
    base = np.asarray(modeled_buildup_factor, dtype=float).reshape(-1)
    if mode == "off":
        return np.zeros(0, dtype=float), np.zeros(0, dtype=float)
    if not base.size:
        raise ValueError("missing modeled_buildup_factor")
    lo_raw, hi_raw = (float(b_bounds[0]), float(b_bounds[1])) if b_bounds is not None else _DEFAULT_B_BOUNDS
    if not (np.isfinite(lo_raw) and np.isfinite(hi_raw) and hi_raw > lo_raw):
        raise ValueError("invalid buildup-factor bounds")
    shape = (1,) if mode == "global" else base.shape
    return np.full(shape, lo_raw, dtype=float), np.full(shape, hi_raw, dtype=float)


def _pack_axis_opt_vector(values: np.ndarray, mode: str) -> np.ndarray:
    norm = _normalize_spool_find_mode(mode)
    arr = np.asarray(values, dtype=float).reshape(-1)
    if norm == "off":
        return np.zeros(0, dtype=float)
    return np.asarray([float(np.median(arr))], dtype=float) if norm == "global" else arr


def _unpack_axis_opt_vector(opt_vec: np.ndarray, *, num_anchors: int, mode: str, label: str) -> np.ndarray:
    norm = _normalize_spool_find_mode(mode)
    vals = np.asarray(opt_vec, dtype=float).reshape(-1)
    if norm == "off":
        return np.zeros(int(num_anchors), dtype=float)
    if norm == "global":
        if vals.size != 1:
            raise ValueError(f"global {label} mode expects one optimization variable")
        return np.full(int(num_anchors), float(vals[0]), dtype=float)
    if vals.size != int(num_anchors):
        raise ValueError(f"per-anchor {label} mode expects one variable per anchor")
    return vals


def _pack_radii_opt_vector(radii_mm: np.ndarray, *, find_radii_mode: str) -> np.ndarray:
    return _pack_axis_opt_vector(radii_mm, find_radii_mode)


def _unpack_radii_opt_vector(opt_vec: np.ndarray, *, num_anchors: int, find_radii_mode: str) -> np.ndarray:
    return _unpack_axis_opt_vector(opt_vec, num_anchors=num_anchors, mode=find_radii_mode, label="radius")


def _pack_buildup_opt_vector(buildup_factor: np.ndarray, *, find_buildup_mode: str) -> np.ndarray:
    return _pack_axis_opt_vector(buildup_factor, find_buildup_mode)


def _unpack_buildup_opt_vector(opt_vec: np.ndarray, *, num_anchors: int, find_buildup_mode: str) -> np.ndarray:
    return _unpack_axis_opt_vector(opt_vec, num_anchors=num_anchors, mode=find_buildup_mode, label="buildup-factor")


def _default_modeled_buildup_values(
    *, num_anchors: int, find_buildup_factor_mode: str, buildup_factor: Optional[float]
) -> np.ndarray:
    _normalize_spool_find_mode(find_buildup_factor_mode)
    k = _float_or_none(buildup_factor)
    return np.full(int(num_anchors), k if k is not None else 0.0, dtype=float)


def _pack_spool_opt_vector(
    *, radii_mm: np.ndarray, buildup_factor: np.ndarray, find_radii_mode: str, find_buildup_mode: str
) -> np.ndarray:
    parts = [
        p
        for p in (
            _pack_radii_opt_vector(radii_mm, find_radii_mode=find_radii_mode) if _spool_mode_enabled(find_radii_mode) else None,
            _pack_buildup_opt_vector(buildup_factor, find_buildup_mode=find_buildup_mode) if _spool_mode_enabled(find_buildup_mode) else None,
        )
        if p is not None
    ]
    return np.concatenate(parts).astype(float) if parts else np.zeros(0, dtype=float)


def _unpack_spool_opt_vector(
    opt_vec: np.ndarray,
    *,
    num_anchors: int,
    find_radii_mode: str,
    find_buildup_mode: str,
    fixed_radii_mm: np.ndarray,
    fixed_buildup_factor: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    vals = np.asarray(opt_vec, dtype=float).reshape(-1)
    dim_r = _mode_opt_dim(find_radii_mode, num_anchors=num_anchors)
    dim_b = _mode_opt_dim(find_buildup_mode, num_anchors=num_anchors)
    if dim_r + dim_b != vals.size:
        raise ValueError("spool optimization vector length mismatch")
    radii = (
        _unpack_radii_opt_vector(vals[:dim_r], num_anchors=num_anchors, find_radii_mode=find_radii_mode)
        if dim_r
        else np.asarray(fixed_radii_mm, dtype=float).reshape(-1)
    )
    buildup = (
        _unpack_buildup_opt_vector(vals[dim_r:], num_anchors=num_anchors, find_buildup_mode=find_buildup_mode)
        if dim_b
        else np.asarray(fixed_buildup_factor, dtype=float).reshape(-1)
    )
    return np.asarray(radii, dtype=float), np.asarray(buildup, dtype=float)


def _spool_opt_kinds(*, num_anchors: int, find_radii_mode: str, find_buildup_mode: str) -> List[str]:
    return ["r"] * _mode_opt_dim(find_radii_mode, num_anchors=num_anchors) + ["k"] * _mode_opt_dim(
        find_buildup_mode, num_anchors=num_anchors
    )


def _initial_spool_steps(x: np.ndarray, lo: np.ndarray, hi: np.ndarray, kinds: Sequence[str]) -> np.ndarray:
    out = np.zeros_like(x, dtype=float)
    for idx, kind in enumerate(kinds):
        xi = float(x[idx])
        span = float(hi[idx] - lo[idx]) if idx < hi.size else float("nan")
        span_term = 0.02 * span if np.isfinite(span) and span > 0.0 else 0.0
        step = max(0.015 * max(abs(xi), 1.0), span_term, 0.25) if kind == "r" else max(0.08 * max(abs(xi), 1e-3), span_term, 1e-3)
        if np.isfinite(span) and span > 0.0:
            step = min(step, 0.5 * span)
        out[idx] = max(step, 1e-8)
    return out


def _spool_step_tolerances(kinds: Sequence[str]) -> np.ndarray:
    return np.asarray([1e-3 if kind == "r" else 1e-5 for kind in kinds], dtype=float)


def _grown_spool_step_after_success(step: float, *, move: float, lo: float, hi: float) -> float:
    cur, mag = float(step), abs(float(move))
    if not (np.isfinite(cur) and cur > 0.0 and np.isfinite(mag) and mag > 0.0):
        return max(cur, 1e-8)
    grown = max(cur, 1.5 * mag)
    span = float(hi - lo)
    if np.isfinite(span) and span > 0.0:
        grown = min(grown, 0.5 * span)
    return max(grown, 1e-8)


def _add_unique_clipped(candidates: List[np.ndarray], vec: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> None:
    v = np.clip(np.asarray(vec, dtype=float).reshape(-1), lo, hi)
    if not any(c.shape == v.shape and np.allclose(c, v, atol=1e-12, rtol=0.0) for c in candidates):
        candidates.append(v)


def _spool_seed_candidates(x_seed: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> List[np.ndarray]:
    seed = np.asarray(x_seed, dtype=float).reshape(-1)
    if not seed.size or lo.size != seed.size or hi.size != seed.size:
        return [seed]
    span = np.asarray(hi - lo, dtype=float)
    if np.any(~np.isfinite(span)) or np.any(span <= 0.0):
        return [np.clip(seed, lo, hi)]
    candidates: List[np.ndarray] = []
    for vec in (seed, lo + 0.50 * span, lo + 0.75 * span, lo + 0.25 * span):
        _add_unique_clipped(candidates, vec, lo, hi)
    return candidates


def _spool_prefit_seed_candidates(
    x_seed: np.ndarray, lo: np.ndarray, hi: np.ndarray, *, kinds: Sequence[str]
) -> List[np.ndarray]:
    candidates = list(_spool_seed_candidates(x_seed, lo, hi))
    seed = np.asarray(x_seed, dtype=float).reshape(-1)
    r_indices = [idx for idx, kind in enumerate(kinds) if str(kind) == "r"]
    if not seed.size or lo.size != seed.size or hi.size != seed.size or len(kinds) != seed.size or len(r_indices) != 1:
        return candidates
    r_idx = r_indices[0]
    lo_r, hi_r = float(lo[r_idx]), float(hi[r_idx])
    span = hi_r - lo_r
    if not (np.isfinite(lo_r) and np.isfinite(hi_r) and span > 0.0):
        return candidates
    for frac in np.linspace(0.0, 1.0, max(5, int(_SPOOL_PREFIT_GLOBAL_R_GRID_POINTS))):
        vec = seed.copy()
        vec[r_idx] = lo_r + frac * span
        _add_unique_clipped(candidates, vec, lo, hi)
    return candidates


def _bounded_axis_line_search(
    x: np.ndarray, idx: int, *, lo: np.ndarray, hi: np.ndarray, step: float, xatol: float, objective: Any, current_cost: float
) -> Tuple[float, float, int]:
    x_arr = np.asarray(x, dtype=float).reshape(-1)
    xi = float(x_arr[idx])
    left, right = max(float(lo[idx]), xi - max(float(step), 0.0)), min(float(hi[idx]), xi + max(float(step), 0.0))
    min_width = max(float(xatol), 1e-12)
    if not (np.isfinite(left) and np.isfinite(right) and right - left > min_width):
        return xi, float(current_cost), 0

    evals = 0
    cache: Dict[float, float] = {}

    def _eval(val: float) -> float:
        nonlocal evals
        cand = float(np.clip(val, left, right))
        key = float(np.round(cand, 12))
        if key in cache and np.isfinite(cache[key]):
            return cache[key]
        x_try = x_arr.copy()
        x_try[idx] = cand
        score = float(objective(x_try))
        evals += 1
        cache[key] = score if np.isfinite(score) else 1e12
        return cache[key]

    best_val, best_cost = xi, float(current_cost)
    cache[float(np.round(xi, 12))] = best_cost
    if not np.isfinite(best_cost):
        best_cost = _eval(xi)

    samples, midpoints = [xi], set()
    for bound in (left, right):
        if abs(bound - xi) > 1e-12:
            mid = float(np.round(0.5 * (bound + xi), 12))
            midpoints.add(mid)
            samples.extend([mid, bound])
    samples = sorted({float(np.round(v, 12)) for v in samples})

    best_idx = 0
    for s_idx, cand in enumerate(samples):
        score = _eval(cand)
        if np.isfinite(score) and score + 1e-12 < best_cost:
            best_cost, best_val, best_idx = score, cand, s_idx

    if float(np.round(best_val, 12)) in midpoints and np.isfinite(best_cost) and best_cost + 1e-12 < float(current_cost):
        lo_ref, hi_ref = samples[max(0, best_idx - 1)], samples[min(len(samples) - 1, best_idx + 1)]
        if hi_ref - lo_ref > min_width:
            try:
                res = minimize_scalar(_eval, bounds=(lo_ref, hi_ref), method="bounded", options={"xatol": min_width, "maxiter": 40})
                if getattr(res, "success", False):
                    cand = float(np.clip(float(getattr(res, "x", best_val)), lo_ref, hi_ref))
                    score = _eval(cand)
                    if np.isfinite(score) and score + 1e-12 < best_cost:
                        best_cost, best_val = score, cand
            except Exception:
                pass
    return best_val, best_cost, evals


def _coordinate_descent_spool(
    x0: np.ndarray, *, lo: np.ndarray, hi: np.ndarray, kinds: Sequence[str], max_iters: int, objective: Any
) -> Tuple[np.ndarray, Dict[str, object]]:
    x = np.clip(np.asarray(x0, dtype=float).reshape(-1), lo, hi)
    start_cost = float(objective(x))
    if not x.size:
        return x, {"success": True, "message": "no spool parameters selected for fitting", "nfev": 1, "nit": 0, "start_cost": start_cost, "fitted_cost": start_cost, "step_final": []}

    steps, tol = _initial_spool_steps(x, lo, hi, kinds), _spool_step_tolerances(kinds)
    best, nfev, nit, stall_rounds = start_cost, 1, 0, 0
    improved_any = converged_by_stall = False

    for outer in range(max(1, int(max_iters))):
        nit, best_before, improved_round = outer + 1, best, False
        for idx in range(x.size):
            if steps[idx] <= tol[idx]:
                continue
            val, cost, ev = _bounded_axis_line_search(
                x, idx, lo=lo, hi=hi, step=float(steps[idx]), xatol=float(tol[idx]), objective=objective, current_cost=best
            )
            nfev += ev
            if np.isfinite(cost) and cost + 1e-12 < best and abs(val - float(x[idx])) > 1e-12:
                prev = float(x[idx])
                x[idx], best = val, cost
                steps[idx] = _grown_spool_step_after_success(float(steps[idx]), move=val - prev, lo=float(lo[idx]), hi=float(hi[idx]))
                improved_round = improved_any = True
            else:
                steps[idx] *= 0.5
        if improved_round:
            stall_rounds = stall_rounds + 1 if (best_before - best) <= max(1e-6, 1e-4 * max(1.0, abs(best_before))) else 0
            if stall_rounds >= 3:
                converged_by_stall = True
                break
        elif np.all(steps <= tol):
            break

    msg = "coordinate descent converged" if np.all(steps <= tol) else ("coordinate descent plateaued" if converged_by_stall else "coordinate descent reached iteration limit")
    return x, {"success": improved_any, "message": msg, "nfev": nfev, "nit": nit, "start_cost": start_cost, "fitted_cost": best, "step_final": [float(v) for v in steps.tolist()]}


def _default_delta_range(*, max_travel_mm: Optional[float], observed_deltas: Sequence[float]) -> Optional[Tuple[float, float]]:
    mt = _float_or_none(max_travel_mm)
    if mt is not None and mt > 0.0:
        span = mt
    else:
        fin = [abs(v) for raw in observed_deltas if (v := _float_or_none(raw)) is not None]
        span = max(fin) if fin else float("nan")
    if not np.isfinite(span) or span <= 0.0:
        return None
    span = max(span, 10.0)
    return -span, span


def _annotate_dataset_noise_model(
    dataset: Optional[dict],
    *,
    line_width_mm: float,
    sigma_floor_mm: Optional[float],
    find_radii_mode: str,
    find_buildup_mode: str,
    project_zero_tension: bool,
) -> None:
    if not isinstance(dataset, dict):
        return
    config = dataset.setdefault("config", {}) if isinstance(dataset.get("config"), dict) else {}
    dataset["config"] = config
    mode_r, mode_b = _normalize_spool_find_mode(find_radii_mode), _normalize_spool_find_mode(find_buildup_mode)
    lw = _float_or_none(line_width_mm)
    lw = lw if (lw is not None and lw >= 0.0) else float(DEFAULT_LAYER_LINE_WIDTH_MM)
    nm = dict(config.get(_NOISE_MODEL_CONFIG_KEY)) if isinstance(config.get(_NOISE_MODEL_CONFIG_KEY), dict) else {}
    nm.update(
        line_width_mm=lw,
        find_radii_mode=mode_r,
        find_buildup_mode=mode_b,
        solver_mode=f"{mode_r}/{mode_b}",
        layered=bool(_spool_mode_enabled(mode_r) or _spool_mode_enabled(mode_b)),
        project_zero_tension=bool(project_zero_tension),
    )
    if (sf := _float_or_none(sigma_floor_mm)) is not None and sf > 0.0:
        nm["sigma_floor_mm"] = sf
    nm.pop("sigma_used_mm", None)
    config[_NOISE_MODEL_CONFIG_KEY] = nm


def _dataset_force_tuning(dataset: Optional[dict]) -> Optional[dict]:
    cfg = dataset.get("config") if isinstance(dataset, dict) else None
    tuning = (cfg.get("force_tuning") or cfg.get("torque_tuning")) if isinstance(cfg, dict) else None
    if not isinstance(tuning, dict):
        return None
    vals = {
        k: next((v for alias in (k, k.replace("force_", "torque_")) if (v := _float_or_none(tuning.get(alias))) is not None), None)
        for k in ("force_low_n", "force_mid_n", "force_max_n")
    }
    return {**tuning, **vals} if all(v is not None for v in vals.values()) else None


def _collector_has_force_overrides(args: Sequence[str]) -> bool:
    return _arg_has_flag(
        args,
        "--force-low", "--forceLow", "--force-mid", "--forceMid", "--force-max", "--forceMax",
        "--auto-tune-force", "--autoTuneForce", "--no-auto-tune-force", "--noAutoTuneForce",
    )


def _inject_force_args(dataset: dict, collector_args: Sequence[str]) -> Tuple[List[str], Optional[dict], bool]:
    ft = _dataset_force_tuning(dataset)
    args = list(collector_args)
    if ft is None or _collector_has_force_overrides(args):
        return args, ft, False
    args.extend(["--force-low", str(ft["force_low_n"]), "--force-mid", str(ft["force_mid_n"]), "--force-max", str(ft["force_max_n"]), "--no-auto-tune-force"])
    return args, ft, True


def _print_ellipse_plan(
    plan: Dict[str, object], *, top_n: int = 5, print_command: bool = True, output_with_explanations: bool = False
) -> None:
    cal = plan.get("calibration") or {}
    anchors = np.asarray(plan.get("anchors"), dtype=float)
    cost = float(plan.get("cost_noise_normalized", plan.get("cost", float("nan"))))
    info = np.asarray(plan.get("info"), dtype=float)
    cov = np.asarray(plan.get("covariance"), dtype=float)
    cov_scaled = np.asarray(plan.get("covariance_scaled", cov), dtype=float)
    cov_scale, cov_scale_label = plan.get("covariance_scale"), plan.get("covariance_scale_label")
    point_primary = plan.get("fit_model") == "point"

    print("; Active point calibration" if point_primary else "; Active ellipse calibration (reference fit)")
    gcode = str(cal.get("gcode", "")) if isinstance(cal, dict) else ""
    anchor_line = f"; Anchors: {format_anchor_matrix_plain(anchors)}" if anchors.size else ""
    if anchor_line and gcode.strip() != anchor_line:
        print(anchor_line)
    if ripple := plan.get("force_ripple"):
        print(f"; Sensor force ripple: {ripple['periods_per_turn']} periods/turn, {ripple['cv_sse_gain']:.1%} lower held-out squared residual")
    if gcode:
        print(gcode)
    print(f"; cost={_fmt_float(plan.get('cost_raw'))} cost_noise_normalized={_fmt_float(cost)} {_format_anchor_stats(anchors)}")

    if isinstance(pf := plan.get("pose_fit"), dict):
        if point_primary:
            print(f"; point_fit: rms={pf['rms_mm']:.4f}mm points={pf['num_points']} rejected={len(pf.get('rejected_points', []))}")
        else:
            pa = np.asarray(pf["anchors"], dtype=float)
            print(
                f"; pose_fit: anchors={format_anchor_matrix_plain(pa)} rms={pf['rms_mm']:.4f}mm "
                f"points={pf['num_points']} max_diff_vs_ellipse_fit={float(np.max(np.abs(pa - anchors))):.2f}mm"
            )
    home_offsets = np.asarray(plan.get("home_offsets_mm", []), dtype=float)
    if np.any(home_offsets != 0.0):
        print("; home_offsets_mm: [" + ", ".join(f"{float(v):.3f}" for v in home_offsets.tolist()) + "]")

    if isinstance(lm := plan.get("length_model"), dict):
        base = np.asarray(lm.get("base_radii_mm", []), dtype=float)
        eff = np.asarray(lm.get("effective_radii_mm", []), dtype=float)
        k_arr = np.asarray(lm.get("modeled_buildup_factor", []), dtype=float)
        if k_arr.size and np.all(np.isfinite(k_arr)):
            k_str = "[" + ",".join(f"{float(v):.4g}" for v in k_arr.tolist()) + "]" if (k_arr.size > 1 and np.max(np.abs(k_arr - k_arr[0])) > 1e-9) else _fmt_float(k_arr[0])
        else:
            k_str = _fmt_float(lm.get("buildup_factor_k", 0.0))
        b_s = ",".join(f"{float(v):.4g}" for v in base.tolist()) if base.size else "n/a"
        e_s = ",".join(f"{float(v):.4g}" for v in eff.tolist()) if eff.size else "n/a"
        print(
            f"; line_model: planning=L_base_mm estimation=L_model_mm find_radii={lm.get('find_radii_mode', 'off')} "
            f"find_buildup_factor={lm.get('find_buildup_factor_mode', 'off')} k={k_str} base=[{b_s}] effective=[{e_s}]"
        )
        if m666_lm := _format_m666_from_length_model(lm):
            print(f"; line_model_params (M666): {m666_lm}")
        if isinstance(rf := lm.get("radii_fit"), dict):
            if isinstance(pf_d := rf.get("prefit"), dict):
                print(
                    f"; line_model_prefit: enabled={bool(pf_d.get('enabled'))} success={bool(pf_d.get('success'))} "
                    f"guarded={bool(pf_d.get('guarded'))} seed={pf_d.get('seed_choice', '')} "
                    f"start={_fmt_float(pf_d.get('start_cost'))} fit={_fmt_float(pf_d.get('fitted_cost'))} "
                    f"start_data={_fmt_float(pf_d.get('start_data_cost'))} start_prior={_fmt_float(pf_d.get('start_prior_cost'))} "
                    f"start_total={_fmt_float(pf_d.get('start_total_cost', pf_d.get('start_cost')))} "
                    f"fit_data={_fmt_float(pf_d.get('fitted_data_cost'))} fit_prior={_fmt_float(pf_d.get('fitted_prior_cost'))} "
                    f"fit_total={_fmt_float(pf_d.get('fitted_total_cost', pf_d.get('fitted_cost')))} "
                    f"valid_sweeps={_fmt_float(pf_d.get('valid_sweeps'), fmt='.0f')} invalid_sweeps={_fmt_float(pf_d.get('invalid_sweeps'), fmt='.0f')}"
                )
            if isinstance(hist := rf.get("history"), list) and hist:
                last = hist[-1] if isinstance(hist[-1], dict) else {}
                print(
                    f"; line_model_fit: mode={rf.get('mode', 'n/a')} outer_iters={_fmt_float(rf.get('outer_iters'), fmt='.0f')} "
                    f"inner_iters={_fmt_float(rf.get('inner_iters'), fmt='.0f')} best_cost={_fmt_float(rf.get('best_cost'))} "
                    f"last_start={_fmt_float(last.get('start_cost'))} last_fit={_fmt_float(last.get('fitted_cost'))} "
                    f"last_cal={_fmt_float(last.get('cal_cost'))} last_data={_fmt_float(last.get('cal_data_cost', last.get('cal_cost')))} "
                    f"last_prior={_fmt_float(last.get('cal_prior_cost'))} last_total={_fmt_float(last.get('cal_total_cost'))} "
                    f"nfev={_fmt_float(last.get('nfev'), fmt='.0f')} nit={_fmt_float(last.get('nit'), fmt='.0f')}"
                )
            else:
                print(
                    f"; line_model_fit: success={bool(rf.get('success'))} start_cost={_fmt_float(rf.get('start_cost'))} "
                    f"fitted_cost={_fmt_float(rf.get('fitted_cost'))} nfev={_fmt_float(rf.get('nfev'), fmt='.0f')} nit={_fmt_float(rf.get('nit'), fmt='.0f')}"
                )
            if isinstance(fsh := rf.get("filter_schedule_history"), list) and fsh:
                last_fp = fsh[-1] if isinstance(fsh[-1], dict) else {}
                req = rf.get("filter_schedule_requested")
                sched_s = ",".join(str(v) for v in req) if isinstance(req, list) and req else ""
                print(
                    f"; line_model_filter_schedule: passes={_fmt_float(len(fsh), fmt='.0f')} "
                    f"schedule=[{sched_s}] last_cost={_fmt_float(last_fp.get('cost_noise_normalized'))}"
                )

    nm = _plan_noise_metrics(plan)
    if isinstance(nm, dict):
        print(
            f"; noise_cost: J={_fmt_float(nm.get('J'))} chi2_red={_fmt_float(nm.get('chi2_red'))} "
            f"|z|_med={_fmt_float(nm.get('median_abs_z'))} |z|_p95={_fmt_float(nm.get('p95_abs_z'))} "
            f"outlier_ratio={_fmt_float(nm.get('outlier_ratio'))} N={_fmt_int(nm.get('n_obs'))} "
            f"mode={nm.get('norm_mode') if nm.get('norm_mode') is not None else 'n/a'} "
            f"lengths={nm.get('lengths_mode') if nm.get('lengths_mode') is not None else 'n/a'} "
            f"J_trim={_fmt_float(nm.get('J_trimmed'))} chi2_red_trim={_fmt_float(nm.get('chi2_red_trimmed'))} N_trim={_fmt_int(nm.get('n_obs_trimmed'))}"
        )
        rescore_vals = {
            "tau_MAD": (nm.get("tau_mad_mm"), "mm", ".4g"),
            "cost_noise_normalized_old": (nm.get("cost_noise_normalized_old", cost), "", ".4g"),
            "cost_noise_normalized_new": (nm.get("cost_noise_normalized_rescored"), "", ".4g"),
            "chi2_red_old": (nm.get("chi2_red_old", nm.get("chi2_red")), "", ".4g"),
            "chi2_red_new": (nm.get("chi2_red_rescored"), "", ".4g"),
            "residual_vs_distance_slope_inliers": (nm.get("residual_vs_distance_slope_inliers", nm.get("residual_vs_distance_slope")), "", ".4g"),
            "slope(|r|,d)": (nm.get("residual_abs_vs_distance_slope"), "", ".4g"),
            "slope(r^2,d)": (nm.get("residual_sq_vs_distance_slope"), "", ".4g"),
            "inlier_cutoff_mm": (nm.get("inlier_cutoff_mm"), "mm", ".4g"),
            "n_inlier_rows_used_for_tau": (nm.get("n_inlier_rows_used_for_tau"), "", ".0f"),
            "tau_d_tau0": (nm.get("tau_d_tau0_mm"), "mm", ".4g"),
            "tau_d_tau1": (nm.get("tau_d_tau1_per_mm"), "", ".4g"),
            "cost_noise_normalized_tau_d": (nm.get("cost_noise_normalized_tau_d", nm.get("cost_noise_normalized_rescored_tau_d")), "", ".4g"),
            "chi2_red_tau_d": (nm.get("chi2_red_tau_d", nm.get("chi2_red_rescored_tau_d")), "", ".4g"),
            "cost_noise_normalized_tau_d_trimmed_direct": (nm.get("cost_noise_normalized_tau_d_trimmed_direct"), "", ".4g"),
            "chi2_red_tau_d_trimmed_direct": (nm.get("chi2_red_tau_d_trimmed_direct"), "", ".4g"),
            "chi2_red_tau_3bin_debiased_trimmed_direct": (nm.get("chi2_red_tau_3bin_debiased_trimmed_direct"), "", ".4g"),
            "trimmed_coherence_ratio_tau_d_over_tau_3bin_debiased": (nm.get("trimmed_coherence_ratio_tau_d_over_tau_3bin_debiased"), "", ".4g"),
        }
        bias_vals = (
            nm.get("bias_vs_distance_intercept_mm"),
            nm.get("bias_vs_distance_slope_inliers", nm.get("bias_vs_distance_slope_mm_per_mm")),
            nm.get("cost_after_bias_diagnostic"),
            nm.get("chi2_red_after_bias_diagnostic"),
        )
        t3_vals = (
            nm.get("tau_3bin_debiased_mm"),
            nm.get("cost_noise_normalized_rescored_tau_3bin_debiased"),
            nm.get("chi2_red_rescored_tau_3bin_debiased"),
        )
        if any(v[0] is not None for k, v in rescore_vals.items() if k not in ("cost_noise_normalized_old", "chi2_red_old")) or any(
            v is not None for v in (*bias_vals, t3_vals[1], t3_vals[2])
        ):
            print("; noise_rescore: " + " ".join(f"{k}={_fmt_float(v, fmt=fmt, suffix=suf)}" for k, (v, suf, fmt) in rescore_vals.items()))
        if any(v is not None for v in bias_vals):
            print(
                f"; noise_bias_diagnostic: bias_vs_distance_intercept={_fmt_float(bias_vals[0], suffix='mm')} "
                f"bias_vs_distance_slope_inliers={_fmt_float(bias_vals[1])} "
                f"cost_after_bias_diagnostic={_fmt_float(bias_vals[2])} chi2_red_after_bias_diagnostic={_fmt_float(bias_vals[3])}"
            )
        if isinstance(dbm := nm.get("distance_bin_mad_mm"), dict):
            dbc = nm.get("distance_bin_counts") if isinstance(nm.get("distance_bin_counts"), dict) else {}
            print(
                f"; noise_rescore_bins: near_MAD={_fmt_float(dbm.get('near'), suffix='mm')} "
                f"mid_MAD={_fmt_float(dbm.get('mid'), suffix='mm')} far_MAD={_fmt_float(dbm.get('far'), suffix='mm')} "
                f"N=[{_fmt_int(dbc.get('near'))},{_fmt_int(dbc.get('mid'))},{_fmt_int(dbc.get('far'))}]"
            )
        if isinstance(dbmd := nm.get("distance_bin_mad_debiased_mm"), dict):
            print(
                f"; noise_rescore_bins_debiased: near_MAD={_fmt_float(dbmd.get('near'), suffix='mm')} "
                f"mid_MAD={_fmt_float(dbmd.get('mid'), suffix='mm')} far_MAD={_fmt_float(dbmd.get('far'), suffix='mm')}"
            )
        if any(v is not None for v in t3_vals):
            tb = t3_vals[0] if isinstance(t3_vals[0], dict) else {}
            print(
                f"; noise_rescore_tau_3bin_debiased: tau_near={_fmt_float(tb.get('near'), suffix='mm')} "
                f"tau_mid={_fmt_float(tb.get('mid'), suffix='mm')} tau_far={_fmt_float(tb.get('far'), suffix='mm')} "
                f"cost_noise_normalized_tau_3bin_debiased={_fmt_float(t3_vals[1])} "
                f"chi2_red_tau_3bin_debiased={_fmt_float(t3_vals[2])} "
                f"chi2_red_tau_3bin_debiased_trimmed_direct={_fmt_float(nm.get('chi2_red_tau_3bin_debiased_trimmed_direct'))}"
            )
        if isinstance(pss := nm.get("per_sweep_residual_summary"), dict) and pss:
            ranked_sweeps = sorted(
                (
                    (
                        abs(med) if (med := _float_or_none(st.get("median_residual_mm"))) is not None else (_float_or_none(st.get("p95_abs_residual_mm")) or 0.0),
                        str(sid),
                        st,
                    )
                    for sid, st in pss.items()
                    if isinstance(st, dict)
                ),
                key=lambda item: item[0],
                reverse=True,
            )
            limit = max(1, int(top_n))
            for _, sid, st in ranked_sweeps[:limit]:
                c_s, t_s = _fmt_int(st.get("clipped_points")), _fmt_int(st.get("total_points"))
                print(
                    f"; sweep_residual: id={sid} median={_fmt_float(st.get('median_residual_mm'), suffix='mm')} "
                    f"MAD={_fmt_float(st.get('mad_residual_mm'), suffix='mm')} p95_abs={_fmt_float(st.get('p95_abs_residual_mm'), suffix='mm')} "
                    f"mean|z|={_fmt_float(st.get('mean_abs_z'))} clipped={'n/a' if 'n/a' in (c_s, t_s) else f'{c_s}/{t_s}'}"
                )
            if len(ranked_sweeps) > limit:
                print(f"; sweep_residual: +{len(ranked_sweeps) - limit} more sweeps")
        if isinstance(psd := nm.get("per_sweep_demean"), dict) and psd:
            print(
                f"; noise_demean_by_sweep: cost_noise_normalized_demeaned={_fmt_float(psd.get('cost_noise_normalized_demeaned'))} "
                f"chi2_red_demeaned={_fmt_float(psd.get('chi2_red_demeaned'))} tail_ratio={_fmt_float(psd.get('tail_ratio'))} "
                f"normalized_sweep_bias={_fmt_float(psd.get('normalized_sweep_bias'))} "
                f"tail_factor_median={_fmt_float(psd.get('tail_factor_median'))} "
                f"sweep_bias_span={_fmt_float(psd.get('sweep_bias_span_mm'), suffix='mm')} n_obs={_fmt_int(psd.get('n_obs_demeaned'))}"
            )
        floor_keys = ("sigma_min_mm", "sigma_model_mm", "sigma_used_mm", "sigma_floor_deg", "sigma_source")
        if any(nm.get(k) is not None for k in floor_keys):
            print(
                f"; noise_norm_floor: min_sigma={_fmt_float(nm.get('sigma_min_mm'), suffix='mm')} "
                f"model_sigma={_fmt_float(nm.get('sigma_model_mm'), suffix='mm')} used_sigma={_fmt_float(nm.get('sigma_used_mm'), suffix='mm')} "
                f"floor_deg={_fmt_float(nm.get('sigma_floor_deg'), suffix='deg')} source={nm.get('sigma_source') if nm.get('sigma_source') is not None else 'n/a'}"
            )
        sigma_mm_keys = (
            ("encoder", "sigma_encoder_mm", "mm"), ("friction_cogging", "sigma_friction_cogging_mm", "mm"),
            ("flex", "sigma_flex_mm", "mm"), ("floor", "sigma_floor_term_mm", "mm"),
            ("non_layered", "sigma_non_layered_mm", "mm"), ("layer_changes", "sigma_layer_changes_mm", "mm"),
            ("mode_add", "sigma_mode_addition_mm", "mm"), ("total", "sigma_total_mm", "mm"),
            ("model", "sigma_model_mm", "mm"), ("used", "sigma_used_mm", "mm"),
        )
        sigma_extra_keys = ("sigma_solver_mode", "sigma_solver_mode_factor", "sigma_line_width_mm", "sigma_base_radius_mm", "sigma_layered_enabled")
        if any(nm.get(k) is not None for _, k, _ in sigma_mm_keys) or any(nm.get(k) is not None for k in sigma_extra_keys):
            layered_v = nm.get("sigma_layered_enabled")
            layered_s = ("true" if layered_v else "false") if isinstance(layered_v, bool) else "n/a"
            parts = [f"{lbl}={_fmt_float(nm.get(k), suffix=suf)}" for lbl, k, suf in sigma_mm_keys]
            parts.extend([
                f"layered={layered_s}",
                f"mode={nm.get('sigma_solver_mode') if nm.get('sigma_solver_mode') is not None else 'n/a'}",
                f"mode_factor={_fmt_float(nm.get('sigma_solver_mode_factor'))}",
                f"line_width={_fmt_float(nm.get('sigma_line_width_mm'), suffix='mm')}",
                f"base_radius={_fmt_float(nm.get('sigma_base_radius_mm'), suffix='mm')}",
            ])
            print("; noise_sigma_mm: " + " ".join(parts) + " ")

    if info.ndim == 2 and info.shape[0] == info.shape[1]:
        rank_val = int(plan["info_rank"]) if isinstance(plan.get("info_rank"), int) else int(np.linalg.matrix_rank(info))
        print(f"; info rank: {rank_val}/{info.shape[0]} {_covariance_report(cov)}")
        if cov_scale is not None:
            print(f"; covariance_scaled: {cov_scale_label or 'scale'}={_fmt_float(cov_scale)} {_covariance_report(cov_scaled, prefix='std_scaled')}")
        if isinstance(ci := plan.get("confidence_intervals"), dict):
            ws = _float_or_none(plan.get("workspace_diag_mm"))
            max_std, max_ci = ci.get("max_std_mm"), ci.get("max_ci_half_mm")
            rel_std = (float(max_std) / ws) if (ws and ws > 0.0 and max_std is not None) else None
            rel_ci = (float(max_ci) / ws) if (ws and ws > 0.0 and max_ci is not None) else None
            scale_note = f"scale={cov_scale_label or 'scale'}={_fmt_float(cov_scale)}" if cov_scale is not None else "scale=unscaled"
            print(
                f"; CI95: max_std={_fmt_float(max_std, suffix='mm')} max_ci={_fmt_float(max_ci, suffix='mm')} "
                f"workspace={_fmt_float(ws)} rel_std={_fmt_float(rel_std)} rel_ci={_fmt_float(rel_ci)} {scale_note}"
            )
        if output_with_explanations and bool(plan.get("info_rank_deficient", False)):
            print("; note: info rank deficiency can arise from symmetric setups or limited sweep/constraint diversity.")
            print("; note: covariance values can grow under rank deficiency, even when recovered anchors are good.")
        if isinstance(warns := plan.get("warnings"), list):
            extra = [w for w in warns if isinstance(w, str) and not w.startswith("info_rank_deficient")]
            if extra:
                print("; warning_flags: " + ", ".join(extra))

    if isinstance(ns := _summarize_encoder_noise(plan.get("dataset")), dict):
        tot, with_s = int(ns.get("total_points", 0)), int(ns.get("points_with_sigma", 0))
        if with_s == 0 and tot > 0:
            print("; encoder_noise: missing (legacy dataset)")
        else:
            print(
                f"; encoder_noise: points={with_s}/{tot} median_sigma={_fmt_float(ns.get('median_sigma'), suffix='deg')} "
                f"floor={float(ns.get('sigma_floor', 0.0)):.4g}deg min_samples={int(ns.get('min_samples', 0))}"
            )
            ls, sl, snf = int(ns.get("low_samples", 0)), int(ns.get("sigma_low", 0)), int(ns.get("sigma_nonfinite", 0))
            if ls > 0 or sl > 0 or snf > 0:
                print(f"; encoder_noise_flags: low_samples={ls} sigma_below_floor={sl} sigma_nonfinite={snf}")

    if isinstance(ranked := plan.get("ranked"), list) and ranked:
        score0, cfg0 = ranked[0]
        print(f"; next_sweep score={float(score0):.6g} fixed={list(cfg0.fixed_anchors)} targets={list(cfg0.fixed_deltas_mm)} pair=[{cfg0.drive_anchor},{cfg0.sensor_anchor}]")
        if len(ranked) > 1:
            print("; top_candidates:")
            for sc, cfg in ranked[: min(int(top_n), len(ranked))]:
                print(f";   {float(sc):.6g} fixed={list(cfg.fixed_anchors)} targets={list(cfg.fixed_deltas_mm)} pair=[{cfg.drive_anchor},{cfg.sensor_anchor}]")
    elif plan.get("collection_fallback") and plan.get("best_cfg") is not None:
        fc = plan["best_cfg"]
        print(f"; next_sweep score=unranked fixed={list(fc.fixed_anchors)} targets={list(fc.fixed_deltas_mm)} pair=[{fc.drive_anchor},{fc.sensor_anchor}]")
        print("; candidate ranking failed; using a machine-valid sweep from the current data.")
    elif "ranked" in plan:
        print("; No valid candidate sweeps found (check delta range and anchor estimate).")

    if print_command and isinstance(cmd := plan.get("collect_command"), list) and cmd:
        print("; collect_command:")
        print(";   " + " ".join(str(x) for x in cmd))
    if plan.get("force_args_applied") and isinstance(ft := plan.get("force_tuning"), dict):
        print(
            f"; reusing force tuning: low={float(ft.get('force_low_n', float('nan'))):.4g}N "
            f"mid={float(ft.get('force_mid_n', float('nan'))):.4g}N max={float(ft.get('force_max_n', float('nan'))):.4g}N"
        )


def resolve_fit(shape: str, fit: Optional[str]) -> str:
    """The fit for a data shape: its first supported fit by default."""
    if fit is None:
        return SHAPE_FITS[shape][0]
    if fit not in SHAPE_FITS[shape]:
        raise ValueError(
            f"--{fit}-fit does not fit --{shape}-shape data; use one of " + ", ".join(f"--{o}-fit" for o in SHAPE_FITS[shape])
        )
    return fit


def _add_shared_solver_args(parser: argparse.ArgumentParser, *, override_only: bool = False) -> None:
    d = lambda val: None if override_only else val
    parser.add_argument("--solve-restarts", type=int, default=d(4), help="Anchor multistarts (default: 4); with pointwise filtering, later GNC stages use one warm start. Seed/refinement solves cap this budget.")
    parser.add_argument("--solve-iterations", type=int, default=d(400), help="Anchor iteration budget (default: 400); GNC stages scale it by 1/0.6/0.4 and seed/refinement solves cap it.")
    parser.add_argument("--solve-optimizer", choices=_SOLVE_OPTIMIZER_CHOICES, default=d("lbfgsb"), help="Anchor solver: lbfgsb (default), trf, or lm.")
    parser.add_argument("--optimizer-mode", choices=_OPTIMIZER_MODE_CHOICES, default=d(_normalize_optimizer_mode(os.environ.get("AUTOCAL_OPTIMIZER_MODE", "fast"))), help="Optimization mode: 'fast' (JAX exact Jacobian), 'fast-fd' (JAX value + SciPy finite differences), or 'legacy' (no JAX + SciPy finite differences).")
    parser.add_argument("--find-radii", choices=_SPOOL_FIND_MODE_CHOICES, nargs="?", const="per-anchor", default=d("off"), help="Fit spool radii; bare flag means per-anchor (default: off).")
    parser.add_argument("--find-buildup-factor", choices=_SPOOL_FIND_MODE_CHOICES, nargs="?", const="per-anchor", default=d("off"), help="Fit buildup; bare flag means per-anchor (default: off).")
    parser.add_argument("--base-radii", type=str, default=None, help="Base spool radii in mm, comma-separated (default: recorded configuration).")
    parser.add_argument("--buildup-factor", type=float, default=None, help="Fixed buildup factor (default: recorded configuration, then 0).")
    parser.add_argument("--line-width", type=float, default=d(DEFAULT_LAYER_LINE_WIDTH_MM), help="Estimated line width in mm used by the layered noise model (default: 1.0).")
    parser.add_argument("--sigma-floor-mm", type=float, default=None, help="Minimum noise-model sigma in mm; changing it rescales normalized costs, so costs across floors are not comparable.")
    parser.add_argument("--fit-home-offsets", action=argparse.BooleanOptionalAction, default=None, help="Fit home length offsets with the point fit and apply them before the anchor fit. They absorb the difference between slack lines at the encoder origin and tensioned lines during measurement (default: enabled, except with --find-radii or --find-buildup-factor, which do not support them).")
    parser.add_argument("--fit-force-ripple", action=argparse.BooleanOptionalAction, default=d(False), help="Try a sweep-validated periodic sensor-force correction in the HP3 home-offset point fit.")
    parser.add_argument("--r0-bounds", type=str, default=None, help="Bounds for fitted r0 in mm as 'min,max' (default [base_radius, 1.5*base_radius]).")
    parser.add_argument("--b-bounds", type=str, default=None, help="Bounds for fitted buildup factor as 'min,max' (default: 0,1).")
    parser.add_argument("--r0-prior-sigma-mm", type=float, default=None, help="Gaussian prior sigma (mm) around base radii during radius fitting.")
    parser.add_argument("--b-prior-sigma", type=float, default=None, help="Gaussian prior sigma for buildup-factor fitting (auto default: 0.1 when fitting k).")
    parser.add_argument("--spool-outer-iters", type=int, default=d(3), help="Outer iterations for spool parameter refinement.")
    parser.add_argument("--theta0-mode", choices=_THETA0_MODE_CHOICES, default=d("zero"), help="Theta offset mode for spool model: infer | zero (default: zero).")
    parser.add_argument("--filter-schedule", type=str, default=d("warmup,warmup,warmup,dynamic"), help="Explicit filter-pass schedule as comma-separated words or numbers. Words: warmup,dynamic,constant. Numbers: 0=warmup, 1=dynamic, 2=constant. Default: warmup,warmup,warmup,dynamic.")
    parser.add_argument("--pointwise-residual", choices=["sampson", "euclidean"], default=d("sampson"), help="Pointwise residual metric (default: sampson)")
    parser.add_argument("--pointwise-filtering", action=argparse.BooleanOptionalAction, default=d(True), help="Use staged pseudo-Huber loss and a final 3-MAD trim; disable for squared residuals (default: enabled).")
    parser.add_argument("--pointwise-global-mad", dest="pointwise_global_mad", action="store_true", default=d(True), help="Use a single global MAD scale for pointwise filtering (default).")
    parser.add_argument("--pointwise-per-sweep-mad", dest="pointwise_global_mad", action="store_false", help="Use a per-sweep MAD scale for pointwise filtering.")
    parser.add_argument("--sweep-wise-filtering", action=argparse.BooleanOptionalAction, default=d(True), help="Enable sweep rejection (default: enabled). outlier_ratio requires pointwise filtering.")
    parser.add_argument("--sweep-metric", choices=["mad", "median_abs", "outlier_ratio"], default=d("outlier_ratio"), help="Sweep rejection metric (default: outlier_ratio, which requires pointwise filtering).")
    parser.add_argument("--sigma-source", choices=["auto", "point", "origin", "min"], default=d("auto"), help="Sigma source for normalization: per-point, origin, or fallback min (default: auto).")
    lengths_target = parser if override_only else parser.add_mutually_exclusive_group()
    lengths_target.add_argument("--use-noise-mean", dest="use_noise_mean", action="store_true", default=d(True), help="Use encoder noise mean lengths when available (default).")
    lengths_target.add_argument("--use-raw-lengths", dest="use_noise_mean", action="store_false", help="Use raw l_drive/l_sensor lengths (disable noise-mean datapoints).")


def _add_solver_args(parser: argparse.ArgumentParser) -> None:
    _add_shared_solver_args(parser, override_only=False)
    parser.add_argument("--trf-solver-fallback", action=argparse.BooleanOptionalAction, default=False, help="Retry unsuccessful or invalid lbfgsb restarts with bounded trf (default: disabled; can change the final consensus).")
    parser.add_argument("--equal-strain", action=argparse.BooleanOptionalAction, default=True, help="Use a checked rough pass and per-point sensor forces on Hangprinter (default: enabled). Disable for constant-force comparisons.")
    fits = parser.add_mutually_exclusive_group()
    fits.add_argument("--point-fit", dest="fit", action="store_const", const="point", default=None, help="Fit anchors using the line measurements at each position. The default for --ellipse-shape.")
    fits.add_argument("--ellipse-fit", dest="fit", action="store_const", const="ellipse", help="Fit Hangprinter anchors to each sweep's predicted ellipses (ellipse_fit.py); needs --ellipse-shape. Hangprinter spool searches use raw angles.")
    fits.add_argument("--ellipsoid-fit", dest="fit", action="store_const", const="ellipsoid", help="Fit Hangprinter anchors to each sphere mesh's ellipsoids (ellipse_fit.py); needs --ellipsoid-shape, where it is the default.")
    fits.add_argument("--no-ellipsoid-fit", dest="fit", action="store_const", const="point", help="Same as --point-fit.")
    parser.add_argument("--stretch-varpro", action=argparse.BooleanOptionalAction, default=True, help="Use guarded Variable Projection (VarPro) to jointly eliminate stretch compliance, ripple, hysteresis/creep, and friction nuisances in stretch-corrected point fits (default: enabled).")
    parser.add_argument("--compliance-probe", action=argparse.BooleanOptionalAction, default=None, help="Run fixed-pose force-step compliance probes during collection to measure axial line stiffness M666 S after a checked encoder bootstrap (default: off).")
    parser.add_argument("--force-contrast", action=argparse.BooleanOptionalAction, default=False, help="Vary sensor force across sweeps to separate stretch from anchor height. Joint acquisition alternates nominal and higher feasible targets.")
    parser.add_argument("--robust-debug", action=argparse.BooleanOptionalAction, default=True, help="Print robustness diagnostics (default: enabled).")
    parser.add_argument("--residuals-csv", type=Path, default=None, help="Write pointwise residuals (approx mm) to CSV after the final GNC stage.")
    parser.add_argument("--report", action="store_true", help="Write a calibration report PNG")


def _positive_finite_float(value: str) -> float:
    number = float(value)
    if not np.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def _add_candidate_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--candidate-count", type=int, default=41, help="Fixed-delta grid size (7 joint, 41 dense)")
    parser.add_argument("--delta-min", type=float, default=None)
    parser.add_argument("--delta-max", type=float, default=None)
    parser.add_argument("--regularization", type=_positive_finite_float, default=1e-6, help="Positive information-matrix ridge (default: 1e-6); affects planning and covariance, not calibrated uncertainty.")
    parser.add_argument("--min-fixed-delta-spacing-mm", type=float, default=20.0, help="Minimum spacing (mm) from previously collected fixed deltas with the same sign")


class FirmwareProvider(ABC):
    @abstractmethod
    def start_simulator(self, port: int, sim_config: Optional[str] = None, *, speedup: Optional[float] = None) -> Optional[subprocess.Popen]:
        pass

    @abstractmethod
    def wait_for_ready(self, target: str, timeout_s: float = 7.0) -> None:
        pass

    @abstractmethod
    def send_gcode(self, target: str, gcode: str, timeout_s: float = 5.0) -> str:
        pass


class RRFFirmwareProvider(FirmwareProvider):
    def start_simulator(self, port: int, sim_config: Optional[str] = None, *, speedup: Optional[float] = None) -> Optional[subprocess.Popen]:
        _ = speedup
        return _start_rrf_simulator(port, sim_config=sim_config)

    def wait_for_ready(self, target: str, timeout_s: float = 7.0) -> None:
        _wait_for_rrf_server(target, timeout_s=timeout_s)

    def send_gcode(self, target: str, gcode: str, timeout_s: float = 5.0) -> str:
        return _send_rrf_gcode(target, gcode, timeout_s=timeout_s)


class KlipperFirmwareProvider(FirmwareProvider):
    @staticmethod
    def _uds_rpc(query: dict, timeout_s: float) -> bytes:
        socket_path = os.environ.get("KLIPPY_SOCKET_PATH", "/tmp/klippy_uds")
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(timeout_s)
            sock.connect(socket_path)
            sock.sendall(json.dumps(query).encode() + b"\x03")
            data = b""
            while chunk := sock.recv(4096):
                data += chunk
                if b"\x03" in data:
                    break
            return data

    def start_simulator(self, port: int, sim_config: Optional[str] = None, *, speedup: Optional[float] = None) -> Optional[subprocess.Popen]:
        _ = port
        env = os.environ.copy()
        if sim_config:
            env["KLIPPY_CONFIG_PATH"] = str(REPO_ROOT / sim_config)
        queue_scale = min(float(speedup) if speedup is not None and speedup > 1 else 1.0, 20.0)
        env["KLIPPY_MOTION_QUEUE_SG_LOW_TIME"] = f"{0.450 * queue_scale:.3f}"
        env["KLIPPY_MOTION_QUEUE_SG_HIGH_TIME"] = f"{0.700 * queue_scale:.3f}"
        return subprocess.Popen(
            [str(REPO_ROOT / "scripts" / "run_klippy_api_mode.sh")],
            cwd=str(REPO_ROOT), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env, start_new_session=True,
        )

    def wait_for_ready(self, target: str, timeout_s: float = 7.0) -> None:
        _ = target
        socket_path = os.environ.get("KLIPPY_SOCKET_PATH", "/tmp/klippy_uds")
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if os.path.exists(socket_path):
                try:
                    if self._uds_rpc({"id": 1, "method": "info"}, 1.0):
                        return
                except Exception:
                    pass
            time.sleep(0.5)
        raise RuntimeError(f"Klipper simulator at {socket_path} did not become ready in time")

    def send_gcode(self, target: str, gcode: str, timeout_s: float = 5.0) -> str:
        _ = target
        try:
            return self._uds_rpc({"id": 1, "method": "gcode/script", "params": {"script": gcode}}, timeout_s).decode(errors="replace")
        except Exception as exc:
            return f"Error sending G-code to Klipper: {exc}"


def get_firmware_provider(firmware: str) -> FirmwareProvider:
    return KlipperFirmwareProvider() if firmware == "klipper" else RRFFirmwareProvider()


def _add_collector_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--physics-substeps", type=int, choices=range(1, 17), metavar="N", help="Physics steps per firmware tick, 1..16 (default: simulator setting)")
    parser.add_argument("--open-loop-motors", action="store_true", help="Use open-loop motors in the simulator instead of closed-loop motors.")
    parser.add_argument("--matched-pairs", action="store_true", help="Revisit each sweep point from beyond it, so the fit can identify and remove sheave bearing friction (B1). Adds two moves per point.")
    parser.add_argument("--collector-args", nargs=argparse.REMAINDER, default=(), help="Extra collector options; place this argument last.")
    parser.add_argument("--firmware", choices=["rrf", "klipper"], default="rrf", help="Firmware flavor to target (default: rrf)")
    parser.add_argument("--config", type=str, default=None, help="Simulator configuration path for the selected firmware.")
    parser.add_argument("--rrf-config", type=str, default=None, help="Path to RRF simulator config file (env fallback: AUTOCAL_RRF_SIM_CONFIG)")
    parser.add_argument("--klipper-config", type=str, default=None, help="Path to Klipper simulator config file (env fallback: AUTOCAL_KLIPPER_SIM_CONFIG)")
    parser.add_argument("--sim", "--simulation", action="store_true", help="Use simulator + hp-sim WebSocket bridge (default: talk to real firmware)")
    parser.add_argument("--keep-sim-alive", action="store_true", help="Leave simulator process running after exit (only when --sim)")
    parser.add_argument("--hp-sim-reset", action="store_true", help="Reset hp-sim once before the first sweep (only when --sim)")
    parser.add_argument("--project-zero-tension", action="store_true", help="Project encoder readings to zero tension during each data point.")
    parser.add_argument("--debug-sweep-actions", action="store_true", help="Enable sweep collector debug traces (force modes, waits, moves, data points).")


def _add_output_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--output-with-explanations", action="store_true", help="Include explanatory notes for rank deficiency and covariance behavior.")


def build_semi_auto_parser() -> argparse.ArgumentParser:
    from autocal.cli_help import CalibrationArgumentParser

    parser = CalibrationArgumentParser(description="Non-interactive autocal active-learning loop.")
    parser.add_argument("--machine-type", choices=MACHINE_TYPE_INPUT_CHOICES, required=True, metavar="TYPE", help="Machine geometry: slideprinter, hangprinter_3/4/5, cubecorners or skycam (aliases accepted).")
    parser.add_argument("--no-collect", action="store_true", help="Replay saved sweeps without collecting new measurements.")
    parser.add_argument("--research-replay", action="store_true", help="Replay an archive for analysis. Accept legacy bootstrap hashes as archival metadata and report parameters without sending them.")
    parser.add_argument("--sparse-recovery", action="store_true", help="Use an endpoint-preserving sparse seed when underconstrained recovery needs it.")
    parser.add_argument("--dataset", type=Path, default=None, help="Input/output sweep dataset (default: autocal/data/default_dataset.json).")
    parser.add_argument("--sweep-points", type=int, default=None, help="Settled points per direction. Joint calibration uses 4 by default.")
    parser.add_argument("--max-steps", type=int, default=20, help="Maximum profiled attempts after startup (joint default 8) or dense iterations (default 20).")
    parser.add_argument("--full-auto-run", action="append", default=None, help='Full-auto run override flags (repeatable). Example: --full-auto-run "--sweep-metric mad --use-raw-lengths"')
    parser.add_argument("--shotgun", action="store_true", help="Append full-auto runs from shotgun.conf.")
    parser.add_argument("--stage-artifacts", type=Path, default=None, help="Save fit and planning snapshots for independent stage experiments.")
    parser.add_argument("--full-auto-log", type=Path, default=None, help="Write full-auto JSONL logs to this path (default: <dataset>.full_auto_log.jsonl).")
    parser.add_argument("--verbose", action="store_true", help="Print every log entry to the console, with its wall and simulation timestamps.")
    parser.add_argument("--patience", type=int, default=3, help="Number of non-improving remeasurement iterations to allow (default: 3).")
    parser.add_argument("--precision", dest="precision", default=None, help="Joint uncertainty or remeasurement stability target in mm. Low is 5, medium is 1 (default), high is 0.5. Zero selects remeasurement without a stability stop.")
    _add_solver_args(parser)
    _add_candidate_args(parser)
    shapes = parser.add_mutually_exclusive_group()
    shapes.add_argument("--ellipse-shape", dest="shape", action="store_const", const="ellipse", default="ellipse", help="Collect planned flat sweeps, each a circle of poses (default).")
    shapes.add_argument("--ellipsoid-shape", dest="shape", action="store_const", const="ellipsoid", help="Hangprinter ellipsoid autocal (ellipsoid_autocal.py): blind sphere meshes at the lowest, a middle and the highest reachable height.")
    _add_output_args(parser)
    parser.add_argument("--write-sweep-config", type=Path, default=None, help="Write the suggested sweep config to this path (default: <dataset>.active_sweep_cfg.txt)")
    _add_collector_args(parser)
    parser.add_argument("--speedup", type=float, default=None, help="Simulator speed multiplier passed to collection.")
    return parser


def _clean_collector_args(raw_args: Sequence[str]) -> List[str]:
    args = list(raw_args)
    return args[1:] if args and args[0] == "--" else args


def _resolve_spool_cli_options(parser: argparse.ArgumentParser, args: argparse.Namespace) -> Dict[str, object]:
    def _checked_float(name: str, raw: object, *, allow_none: bool = True, strict_pos: bool = True) -> Optional[float]:
        if raw is None and allow_none:
            return None
        try:
            val = float(raw)
        except (TypeError, ValueError):
            parser.error(f"{name} must be numeric")
        bad = (not np.isfinite(val)) or (val <= 0.0 if strict_pos else val < 0.0)
        if bad:
            parser.error(f"{name} must be finite and {'> 0' if strict_pos else '>= 0'}")
        return val

    try:
        find_radii_mode = _normalize_spool_find_mode(args.find_radii)
        find_buildup_mode = _normalize_spool_find_mode(args.find_buildup_factor)
        theta0_mode = _normalize_theta0_mode(args.theta0_mode)
        r0_bounds = _parse_min_max_bounds(args.r0_bounds, label="--r0-bounds")
        b_bounds = _parse_min_max_bounds(args.b_bounds, label="--b-bounds")
        filter_schedule = _parse_filter_schedule(args.filter_schedule, label="--filter-schedule")
    except ValueError as exc:
        parser.error(str(exc))

    r0_prior = _checked_float("--r0-prior-sigma-mm", args.r0_prior_sigma_mm)
    b_prior = _checked_float("--b-prior-sigma", args.b_prior_sigma)
    line_width = _checked_float("--line-width", args.line_width, allow_none=False, strict_pos=False)
    sigma_floor = _checked_float("--sigma-floor-mm", args.sigma_floor_mm)
    spool_outer_iters = int(args.spool_outer_iters)
    if spool_outer_iters < 1:
        parser.error("--spool-outer-iters must be >= 1")

    spool_fit = _spool_mode_enabled(find_radii_mode) or _spool_mode_enabled(find_buildup_mode)
    if getattr(args, "fit_home_offsets", None) is None:
        args.fit_home_offsets = not spool_fit
    elif args.fit_home_offsets and spool_fit:
        parser.error(
            "Home-offset and spool fitting are not jointly supported; "
            "--fit-home-offsets cannot be combined with --find-radii or --find-buildup-factor"
        )
    return {
        "find_radii": find_radii_mode,
        "find_buildup_factor": find_buildup_mode,
        "theta0_mode": theta0_mode,
        "r0_bounds": r0_bounds,
        "b_bounds": b_bounds,
        "r0_prior_sigma_mm": r0_prior,
        "b_prior_sigma": b_prior,
        "spool_outer_iters": spool_outer_iters,
        "filter_schedule": list(filter_schedule),
        "line_width": float(line_width),
        "sigma_floor_mm": sigma_floor,
    }


def _build_full_auto_run_override_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(add_help=False)
    _add_shared_solver_args(parser, override_only=True)
    parser.add_argument(
        "--ellipse-fit", dest="ellipse_reference_fit", action="store_true", default=None,
        help="Fit Hangprinter anchors to each sweep's predicted ellipses (ellipse_fit.py) instead of with the point fit. Hangprinter spool searches use raw angles.",
    )
    return parser


def _parse_full_auto_run_spec(spec: str) -> Tuple[List[str], Dict[str, object]]:
    tokens = shlex.split(spec)
    if not tokens:
        return [], {}
    parsed, unknown = _build_full_auto_run_override_parser().parse_known_args(tokens)
    if unknown:
        raise ValueError(f"Unknown full-auto run flags: {' '.join(unknown)}")
    return tokens, {k: v for k, v in vars(parsed).items() if v is not None}


def _build_full_auto_runs(raw_runs: Optional[Sequence[str]]) -> List[Dict[str, object]]:
    runs: List[Dict[str, object]] = []
    for idx, spec in enumerate(raw_runs or (), start=1):
        if spec is None or not (spec_str := str(spec).strip()):
            continue
        tokens, overrides = _parse_full_auto_run_spec(spec_str)
        runs.append({"id": f"run_{idx:02d}", "flags": " ".join(tokens), "overrides": overrides})
    return runs or [{"id": "default", "flags": "", "overrides": {}}]


def _shotgun_conf_path() -> Path:
    return Path(__file__).with_name("shotgun.conf")


def _load_shotgun_runs() -> List[str]:
    path = _shotgun_conf_path()
    try:
        return [s for line in path.read_text(encoding="utf-8").splitlines() if (s := line.strip()) and not s.startswith("#")]
    except FileNotFoundError as exc:
        raise FileNotFoundError(f"shotgun config not found: {path}") from exc


def _plan_noise_metrics(plan: Dict[str, object]) -> Optional[dict]:
    cal = plan.get("calibration")
    details = cal.get("details") if isinstance(cal, dict) else None
    nm = details.get("noise_metrics") if isinstance(details, dict) else None
    return nm if isinstance(nm, dict) else None


def _plan_primary_cost(plan: Dict[str, object]) -> float:
    val = _float_or_none(plan.get("cost_noise_normalized", plan.get("cost", float("nan"))))
    return val if val is not None else float("nan")


def _layered_internal_metric_from_noise_metrics(noise_metrics: Optional[dict]) -> Optional[float]:
    """Spool-fit comparison metric: reduced chi-square inflated by robust spread and trimming."""
    if not isinstance(noise_metrics, dict):
        return None
    m_layered = next(
        (v for k in ("chi2_red_rescored_tau_3bin_debiased", "chi2_red_rescored", "chi2_red_trimmed", "chi2_red") if (v := _float_or_none(noise_metrics.get(k))) is not None),
        None,
    )
    if m_layered is None:
        return None
    if (tau := _float_or_none(noise_metrics.get("tau_mad_mm"))) is not None:
        m_layered *= 1.0 + _SCORE_UI_LAYERED_TAU_MAD_WEIGHT * max(0.0, tau / _SCORE_UI_LAYERED_TAU_MAD_REF_MM - 1.0)
    if (n_trim := _float_or_none(noise_metrics.get("n_obs_trimmed"))) is not None:
        m_layered *= 1.0 + _SCORE_UI_LAYERED_N_TRIM_WEIGHT * max(0.0, (_SCORE_UI_LAYERED_N_TRIM_REF - n_trim) / 10.0)
    return float(m_layered)


def _layered_rank_score_from_internal_metric(m_layered: Optional[float]) -> float:
    return float(np.log1p(max(float(m_layered), 0.0))) if (m_layered is not None and np.isfinite(m_layered)) else float("inf")


def _trimmed_risk_metric_from_components(noise_metrics: Optional[dict]) -> Optional[float]:
    if not isinstance(noise_metrics, dict):
        return None
    val = _float_or_none(noise_metrics.get("chi2_red_tau_d_trimmed_direct"))
    return val if (val is not None and val >= 0.0) else None


def _blend_internal_metric_with_risk(
    base_metric: Optional[float], risk_metric: Optional[float], *, weight: float = _SCORE_UI_LAYERED_RISK_BLEND_WEIGHT
) -> Optional[float]:
    base, risk = _float_or_none(base_metric), _float_or_none(risk_metric)
    if base is None:
        return risk
    if risk is None:
        return base
    return float(base + max(0.0, float(weight)) * max(risk, 0.0))


def _plan_covariance_summary(plan: Dict[str, object]) -> Tuple[Optional[float], Optional[float], bool]:
    ci = plan.get("confidence_intervals")
    max_std = _float_or_none(ci.get("max_std_mm")) if isinstance(ci, dict) else None
    cov_std = _covariance_diag_std(np.asarray(plan.get("covariance_scaled", plan.get("covariance")), dtype=float))
    cov_ok = cov_std is not None and bool(np.all(np.isfinite(cov_std)))
    if max_std is None and cov_std is not None:
        fin = cov_std[np.isfinite(cov_std)]
        if fin.size:
            max_std = float(np.max(fin))
    ws = _float_or_none(plan.get("workspace_diag_mm"))
    rel_std = (max_std / ws) if (max_std is not None and ws is not None and ws > 0.0) else None
    return max_std, rel_std, cov_ok


def _plan_data_quality_warnings(plan: Dict[str, object]) -> List[str]:
    warnings = [w for w in (plan.get("warnings") if isinstance(plan.get("warnings"), list) else []) if isinstance(w, str) and w]
    if isinstance(ns := _summarize_encoder_noise(plan.get("dataset")), dict):
        if int(ns.get("total_points", 0)) > 0 and int(ns.get("points_with_sigma", 0)) == 0:
            warnings.append("encoder_noise_missing")
        if int(ns.get("low_samples", 0)) > 0:
            warnings.append("encoder_noise_low_samples")
        if int(ns.get("sigma_nonfinite", 0)) > 0:
            warnings.append("encoder_noise_nonfinite")
    return list(dict.fromkeys(warnings))


def _plan_hits_underconstrained_penalty(plan: Dict[str, object], primary_cost: Optional[float] = None) -> bool:
    cost = _float_or_none(_plan_primary_cost(plan) if primary_cost is None else primary_cost)
    return cost is not None and abs(cost - 100.0) <= 1e-9


def _full_auto_cfg_path(dataset_path: Path, run_id: str) -> Path:
    return dataset_path.with_name(f"{dataset_path.stem}.active_sweep_cfg.{run_id}.txt")


def _full_auto_stop_path(dataset_path: Path) -> Path:
    return dataset_path.with_name(f"{dataset_path.stem}.full_auto.stop")


def _append_jsonl(path: Path, payload: dict) -> None:
    append_jsonl_line(path, payload, schema="full_auto_log_entry")


def _ordinal(n: int) -> str:
    n = int(n)
    suffix = "th" if 10 <= (n % 100) <= 20 else {1: "st", 2: "nd", 3: "rd"}.get(n % 10, "th")
    return f"{n}{suffix}"


__all__ = [name for name in globals() if not name.startswith("__")]
