"""Shared firmware, dataset, formatting, and CLI helpers for joint autocalibration."""
from __future__ import annotations

from abc import ABC, abstractmethod
import argparse
import contextlib
from contextlib import redirect_stderr, redirect_stdout
from datetime import datetime
import json
import os
from pathlib import Path
import re
import shlex
import socket
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple
import urllib.request

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from autocal.active_learning import SweepConfig, dataset_sweep_configs, generate_candidate_sweeps
from autocal.anchor_format import format_anchor_matrix_plain, m669_anchor_labels
from autocal.compliance import EXPORTABLE_M666_S_PROVENANCES
from autocal.dataset_roles import normalize_dataset_point_roles as _normalize_dataset_point_roles
from autocal.flex import supports_strained_storage
from autocal.json_schema import append_jsonl_line, load_json_file, write_json_file
from autocal.sweep_config_generator import generate_sweep_configs, select_representative_configs
from autocal.sweep_types import MachineConfig, MachineType
import machines

DEFAULT_RRF_PORT = 8081
RRF_SIM_VSD_PATH = "RRF/run/vsd"
RRF_SIM_DEFAULT_CONFIG = "sys/config_slideprinter.g"
RRF_SIM_LINE_LAYER_CONFIG = "sys/config_slideprinter_w_line_layers.g"

FULL_AUTO_STOP_REASON_PATIENCE = "patience"
STABLE_STOP_REASON = "stable-estimate"
BOOTSTRAP_VALIDATION_STOP_REASON = "bootstrap-validation"
JOINT_VALIDATION_STOP_REASON = "joint-validation"
NORMAL_STOP_REASONS = (
    FULL_AUTO_STOP_REASON_PATIENCE, STABLE_STOP_REASON, "good-fit", "workspace-exhausted",
    BOOTSTRAP_VALIDATION_STOP_REASON, JOINT_VALIDATION_STOP_REASON,
)

# Two sessions join where one stopped reading its encoders and the next started.
SPOOL_TRACE_JOIN_TOLERANCE_MM = 1.0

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
_M669_REPLY_ANCHOR_RE = re.compile(
    r"(?:^|\s)([A-Z]):\s*([-+\d.eE]+),\s*([-+\d.eE]+),\s*([-+\d.eE]+)",
    re.MULTILINE,
)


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
    expected_norm = _normalize_machine_type(expected)
    if expected_norm is not None and expected_norm != machine_type:
        message = (
            f"{context} machine_type '{machine_type}' does not match --machine-type '{expected}'. "
            f"Using '{machine_type}'. Expected one of: {MACHINE_TYPE_CHOICES_STR}"
        )
        if mismatch == "warn":
            print(f"; warning: {message}", file=sys.stderr)
        else:
            raise ValueError(message)
    return machine_type


def catalogued_machine(machine_type: str) -> dict:
    """Return the machine catalogue entry named by an autocal machine type or alias."""
    return machines.machine(_normalize_machine_type(machine_type))


def _load_json(path: Path) -> dict:
    return load_json_file(path, schema="sweep_dataset")


def _write_json(path: Path, payload: dict) -> None:
    write_json_file(path, payload, schema="sweep_dataset")


def _append_jsonl(path: Path, payload: dict) -> None:
    append_jsonl_line(path, payload, schema="full_auto_log_entry")


def _full_auto_stop_path(dataset_path: Path) -> Path:
    return dataset_path.with_name(f"{dataset_path.stem}.full_auto.stop")


def _unique_path(path: Path) -> Path:
    if not path.exists():
        return path
    for idx in range(1, 10_000):
        candidate = path.with_name(f"{path.stem}_{idx}{path.suffix}")
        if not candidate.exists():
            return candidate
    raise RuntimeError(f"Could not find available filename for {path}")


def _float_or_none(value: object) -> Optional[float]:
    try:
        num = float(value)
    except (TypeError, ValueError):
        return None
    return num if np.isfinite(num) else None


def _fmt_float(value: object) -> str:
    num = _float_or_none(value)
    return "n/a" if num is None else f"{num:.6g}"


def _positive_finite_float(value: str) -> float:
    number = float(value)
    if not np.isfinite(number) or number <= 0.0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return number


def _arg_has_flag(args: Sequence[str], *flags: str) -> bool:
    for arg in args:
        if isinstance(arg, str) and any(arg == f or arg.startswith(f + "=") for f in flags):
            return True
    return False


def _arg_value(args: Sequence[str], *flags: str) -> Optional[str]:
    for idx, arg in enumerate(args):
        if not isinstance(arg, str):
            continue
        for flag in flags:
            if arg == flag:
                return str(args[idx + 1]) if idx + 1 < len(args) else None
            if arg.startswith(flag + "="):
                return arg[len(flag) + 1:]
    return None


def _strip_cli_option(args: Sequence[str], flags: Sequence[str]) -> List[str]:
    flag_set = set(flags)
    out: List[str] = []
    i = 0
    while i < len(args):
        arg = str(args[i])
        if arg in flag_set:
            i += 2
            continue
        if any(arg.startswith(flag + "=") for flag in flag_set):
            i += 1
            continue
        out.append(args[i])
        i += 1
    return out


def _clean_collector_args(raw_args: Sequence[str]) -> List[str]:
    args = list(raw_args)
    return args[1:] if args and args[0] == "--" else args


def _collector_has_base_radii_override(args: Sequence[str]) -> bool:
    return _arg_has_flag(args, "--force-base-radii", "--forceBaseRadii", "--base-radii")


def _resolve_rrf_target(collector_args: Sequence[str]) -> Tuple[str, bool, Optional[int]]:
    env_server = os.environ.get("RRF_SERVER_URL")
    server = env_server or "http://localhost:8080"
    server_explicit = bool(env_server)
    server_arg = _arg_value(collector_args, "--server", "--rrf")
    if server_arg:
        server, server_explicit = server_arg, True
    port = None
    port_arg = _arg_value(collector_args, "--port")
    if port_arg:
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


def _resolve_sim_config(
    *,
    machine_type: str,
    firmware: str = "rrf",
    config: Optional[str] = None,
    rrf_config: Optional[str] = None,
    klipper_config: Optional[str] = None,
    layering: bool = False,
) -> str:
    override = (klipper_config if firmware == "klipper" else rrf_config) or config
    env_name = "AUTOCAL_KLIPPER_SIM_CONFIG" if firmware == "klipper" else "AUTOCAL_RRF_SIM_CONFIG"
    override = override or os.environ.get(env_name)
    if override and override.strip():
        return override.strip()
    try:
        machine = catalogued_machine(machine_type)
    except ValueError as error:
        raise ValueError(f"No catalogued {firmware} simulator config for {machine_type}; specify --config") from error
    machine = machines.line_layering_variant(machine, bool(machine["line_layering"] or layering))
    if firmware == "klipper":
        return machine["klipper_config"]
    return str(Path(machine["rrf_config"]).relative_to(RRF_SIM_VSD_PATH))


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
    args = [
        str(rrf_simulator()), "--vsd", RRF_SIM_VSD_PATH,
        "-c", str(sim_config or RRF_SIM_DEFAULT_CONFIG),
        "--server", "-p", str(int(port)),
    ]
    return subprocess.Popen(
        args, cwd=str(REPO_ROOT),
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
    )


def _stop_process(proc: Optional[subprocess.Popen]) -> None:
    if not proc or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        proc.kill()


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
        return _start_rrf_simulator(port, sim_config=sim_config)

    def wait_for_ready(self, target: str, timeout_s: float = 7.0) -> None:
        _wait_for_rrf_server(target, timeout_s=timeout_s)

    def send_gcode(self, target: str, gcode: str, timeout_s: float = 5.0) -> str:
        return _send_rrf_gcode(target, gcode, timeout_s=timeout_s)


class KlipperFirmwareProvider(FirmwareProvider):
    def start_simulator(self, port: int, sim_config: Optional[str] = None, *, speedup: Optional[float] = None) -> Optional[subprocess.Popen]:
        env = os.environ.copy()
        if sim_config:
            env["KLIPPY_CONFIG_PATH"] = str(REPO_ROOT / sim_config)
        scale = min(float(speedup) if speedup is not None and speedup > 1 else 1.0, 20.0)
        env["KLIPPY_MOTION_QUEUE_SG_LOW_TIME"] = f"{0.450 * scale:.3f}"
        env["KLIPPY_MOTION_QUEUE_SG_HIGH_TIME"] = f"{0.700 * scale:.3f}"
        return subprocess.Popen(
            [str(REPO_ROOT / "scripts" / "run_klippy_api_mode.sh")],
            cwd=str(REPO_ROOT), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            env=env, start_new_session=True,
        )

    def _uds_call(self, query: dict, timeout_s: float) -> bytes:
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

    def wait_for_ready(self, target: str, timeout_s: float = 7.0) -> None:
        socket_path = os.environ.get("KLIPPY_SOCKET_PATH", "/tmp/klippy_uds")
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if os.path.exists(socket_path):
                try:
                    if self._uds_call({"id": 1, "method": "info"}, 1.0):
                        return
                except Exception:
                    pass
            time.sleep(0.5)
        raise RuntimeError(f"Klipper simulator at {socket_path} did not become ready in time")

    def send_gcode(self, target: str, gcode: str, timeout_s: float = 5.0) -> str:
        try:
            data = self._uds_call({"id": 1, "method": "gcode/script", "params": {"script": gcode}}, timeout_s)
            return data.decode(errors="replace")
        except Exception as exc:
            return f"Error sending G-code to Klipper: {exc}"


def get_firmware_provider(firmware: str) -> FirmwareProvider:
    return KlipperFirmwareProvider() if firmware == "klipper" else RRFFirmwareProvider()


def _format_m669_command(anchors: np.ndarray, machine_type: str = "") -> Optional[str]:
    anchors = np.asarray(anchors, dtype=float)
    if anchors.ndim != 2 or anchors.shape[0] == 0:
        return None
    if anchors.shape[1] < 3:
        pad = np.zeros((anchors.shape[0], 3), dtype=float)
        pad[:, : anchors.shape[1]] = anchors
        anchors = pad
    parts = [
        f"{label}{a[0]:.2f}:{a[1]:.2f}:{a[2]:.2f}"
        for label, a in zip(m669_anchor_labels(anchors.shape[0]), anchors)
    ]
    return "M669 " + " ".join(parts)


def _m669_from_plan(plan: Dict[str, object]) -> Optional[str]:
    cal = plan.get("calibration")
    if isinstance(cal, dict) and isinstance(cal.get("gcode"), str) and cal["gcode"].strip().startswith("M669"):
        return cal["gcode"].strip()
    anchors = plan.get("anchors")
    if anchors is None:
        return None
    return _format_m669_command(np.asarray(anchors, dtype=float), str(plan.get("machine_type", "")))


def _format_m666_vector(values: np.ndarray, *, fmt: str = ".4g") -> Optional[str]:
    arr = np.asarray(values, dtype=float).reshape(-1)
    if arr.size == 0 or not np.all(np.isfinite(arr)):
        return None
    return ":".join(f"{float(v):{fmt}}" for v in arr.tolist())


def _format_m666_from_length_model(length_model: object, *, measured_stiffness: object = None) -> Optional[str]:
    radii_spec, q_spec, buildup_vals = None, None, np.zeros(0, dtype=float)
    if isinstance(length_model, dict):
        radii = np.asarray(length_model.get("effective_radii_mm", length_model.get("modeled_radii_mm", [])), dtype=float).reshape(-1)
        radii_spec = _format_m666_vector(radii, fmt=".4g")
        buildup_vals = np.asarray(length_model.get("modeled_buildup_factor", []), dtype=float).reshape(-1)
        if buildup_vals.size == 0 or not np.all(np.isfinite(buildup_vals)):
            k_scalar = _float_or_none(length_model.get("buildup_factor_k"))
            buildup_vals = np.asarray([k_scalar], dtype=float) if k_scalar is not None else np.zeros(0, dtype=float)
        if buildup_vals.size > 0 and np.all(np.isfinite(buildup_vals)):
            if buildup_vals.size > 1 and np.max(np.abs(buildup_vals - float(buildup_vals[0]))) > 1e-9:
                q_spec = _format_m666_vector(buildup_vals, fmt=".6g")
            else:
                q_spec = f"{float(buildup_vals[0]):.6g}"

    s_spec = None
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
    if (command and dataset.get("spool_trace") and (_read_m666_value(command, "S") or 0) > 0
            and _read_m666_value(command, "V") is None and supports_strained_storage(m666)):
        return command + " V1"
    return command


def _m666_1_from_plan(plan: Dict[str, object]) -> Optional[str]:
    measured_stiffness = plan.get("measured_stiffness")
    if not isinstance(measured_stiffness, dict) or not bool(measured_stiffness.get("export_m666_1_c", False)):
        return None
    raw_c = measured_stiffness.get("structural_compliance_mm_per_n")
    if raw_c is None:
        return None
    arr = np.asarray(raw_c, dtype=float).reshape(-1)
    if arr.size == 0 or not np.all(np.isfinite(arr)) or np.any(arr < 0.0):
        return None
    return "M666.1 C" + ":".join(f"{float(v):.6f}" for v in arr.tolist())


def _gcode_reply_error(reply: object) -> Optional[str]:
    if not isinstance(reply, str):
        return None
    text = reply.strip()
    return text if text and _GCODE_ERROR_RE.search(text) else None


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
    if (fitted_storage and _read_m666_value(reply, "Q") == 0
            and _read_m666_value(reply, "V") == 0 and _read_m666_value(command or "", "V") is None):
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
    m669_text, m666_text, m666_1_text = (m669_reply or "").strip(), (m666_reply or "").strip(), (m666_1_reply or "").strip()
    for raw_cmd in applied_commands:
        command = str(raw_cmd or "").strip()
        if not command:
            continue
        if command.startswith("M669"):
            if _gcode_reply_error(m669_text):
                raise RuntimeError(f"Firmware reported error reading M669 after {command}: {m669_text}")
            wanted = {m.group(1): tuple(float(m.group(i)) for i in (2, 3, 4)) for m in _M669_CMD_ANCHOR_RE.finditer(command)}
            if not wanted:
                continue
            reported = {m.group(1): tuple(float(m.group(i)) for i in (2, 3, 4)) for m in _M669_REPLY_ANCHOR_RE.finditer(m669_text)}
            if not reported:
                reported = {m.group(1): tuple(float(m.group(i)) for i in (2, 3, 4)) for m in _M669_CMD_ANCHOR_RE.finditer(m669_text)}
            for label, coords in wanted.items():
                got = reported.get(label)
                if got is None or any(abs(a - b) > 0.05 for a, b in zip(coords, got)):
                    raise RuntimeError(f"Firmware did not accept {command}: {m669_text}")
        elif command.startswith("M666.1"):
            if _gcode_reply_error(m666_1_text):
                raise RuntimeError(f"Firmware reported error reading M666.1 after {command}: {m666_1_text}")
            if wanted_c := re.search(r"^M666\.1\b.*\bC([-+\d.eE:]+)", command):
                reported_c = re.search(r"\bC([-+\d.eE:]+)", m666_1_text)
                if not reported_c:
                    raise RuntimeError(f"Firmware did not accept {command}: {m666_1_text}")
                rep_vals = [float(v) for v in reported_c.group(1).split(":")]
                want_vals = [float(v) for v in wanted_c.group(1).split(":")]
                if len(rep_vals) < len(want_vals) or any(abs(r - w) > max(1e-4, 1e-3 * abs(w)) for r, w in zip(rep_vals, want_vals)):
                    raise RuntimeError(f"Firmware did not accept {command}: {m666_1_text}")
        elif command.startswith("M666"):
            if _gcode_reply_error(m666_text):
                raise RuntimeError(f"Firmware reported error reading M666 after {command}: {m666_text}")
            for letter, tol, exact_len in (("Q", 1e-4, True), ("R", 0.05, False)):
                if wanted_m := re.search(rf"^M666\b.*\b{letter}([-+\d.eE:]+)", command):
                    reported_m = re.search(rf"\b{letter}([-+\d.eE:]+)", m666_text)
                    if not reported_m:
                        raise RuntimeError(f"Firmware did not accept {command}: {m666_text}")
                    rep = [float(v) for v in reported_m.group(1).split(":")]
                    want = [float(v) for v in wanted_m.group(1).split(":")]
                    if len(rep) == 1:
                        ok = all(abs(rep[0] - w) <= tol for w in want)
                    else:
                        ok = (len(rep) == len(want) if exact_len else len(rep) >= len(want)) and all(
                            abs(r - w) <= tol for r, w in zip(rep, want)
                        )
                    if not ok:
                        raise RuntimeError(f"Firmware did not accept {command}: {m666_text}")
            if wanted_s := re.search(r"^M666\b.*\bS([-+\d.eE]+)", command):
                reported_s = re.search(r"\bS([-+\d.eE]+)", m666_text)
                if not (reported_s and abs(float(reported_s.group(1)) - float(wanted_s.group(1))) <= max(1.0, 1e-3 * abs(float(wanted_s.group(1))))):
                    raise RuntimeError(f"Firmware did not accept {command}: {m666_text}")
            for flag in "KVF":
                wanted_v = _read_m666_value(command, flag)
                if wanted_v is None:
                    continue
                reported_v = _read_m666_value(m666_text, flag)
                if flag in "KV" and wanted_v == 0 and reported_v is None:
                    continue
                tol = 0.00005 if flag == "K" else 0
                if reported_v is None or abs(reported_v - wanted_v) > tol:
                    raise RuntimeError(f"Firmware did not accept {command}: {m666_text}")


def _merge_spool_traces(base: Optional[list], new: Optional[list], *, check_archive_readings=None) -> list:
    """Collector sessions of both traces, in collection order (see spool_trace.mjs)."""
    from autocal.spool_replay import check_observation_snapshot_extends

    if not all(isinstance(trace, list) for trace in (base or [], new or [])):
        raise ValueError("spool_trace predates collector sessions; delete it to merge")
    merged = list(base or [])
    for segment in new or []:
        sessions = [previous.get("session_id") for previous in merged]
        if segment.get("session_id") in sessions:
            index = sessions.index(segment["session_id"])
            short, long = sorted((merged[index], segment), key=lambda trace: trace["read_count"])
            check_observation_snapshot_extends(short, long)
            if check_archive_readings is not None:
                check_archive_readings(short, long)
            merged[index] = long
            continue
        before = next((previous for previous in reversed(merged) if previous["read"]), None)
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
        {"spool_trace": _merge_spool_traces(base.get("spool_trace"), new.get("spool_trace"),
                                            check_archive_readings=check_archive_readings)}
        if base.get("spool_trace") or new.get("spool_trace") else {}
    )
    if not new_sweeps and new.get("acquisition_rejections"):
        return {**base, "acquisition_rejections": rejections, **trace}
    merged_sweeps = [s for s in (*base_sweeps, *new_sweeps) if isinstance(s, dict)]
    for idx, sweep in enumerate(merged_sweeps, start=1):
        sweep["id"] = f"sweep_{idx:03d}"
    merged = {**base, "timestamp": datetime.now().isoformat(), "sweeps": merged_sweeps, **trace}
    if rejections:
        merged["acquisition_rejections"] = rejections
    new_config = new.get("config")
    if isinstance(new_config, dict):
        base_config = merged.get("config")
        if not isinstance(base_config, dict):
            merged["config"] = dict(new_config)
        else:
            updated = dict(base_config)
            for key in (
                "m666_adjusted_by_data_collector", "m666_before_data_collection", "m666",
                "m666_after", "m666_before", "m669", "m92", "mm_per_degree", "notes",
            ):
                if key in new_config:
                    updated[key] = new_config.get(key)
            if "force_tuning" in new_config or "torque_tuning" in new_config:
                updated["force_tuning"] = new_config.get("force_tuning") or new_config.get("torque_tuning")
            merged["config"] = updated
    return merged


def _write_sweep_config_file(path: Path, cfg: SweepConfig) -> None:
    fixed = ",".join(str(i) for i in cfg.fixed_anchors)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"[{fixed}] {int(cfg.drive_anchor)} {int(cfg.sensor_anchor)}\n", encoding="utf-8")


def _write_bootstrap_sweep_config(path: Path, *, machine_type: str, max_sweeps: int = 3) -> int:
    machine_type = _normalize_machine_type(machine_type) or str(machine_type)
    config = MachineConfig.from_type(MachineType(str(machine_type)))
    selected = select_representative_configs(generate_sweep_configs(config), config, max_sweeps=max(1, int(max_sweeps)))
    if not selected:
        raise ValueError(f"Unable to generate bootstrap sweep config for machine type '{machine_type}'")
    lines = [
        f"[{','.join(str(int(v)) for v in cfg['fixed_anchors'])}] {int(cfg['drive_anchor'])} {int(cfg['sensor_anchor'])}"
        for cfg in selected
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return len(lines)


def _fixed_targets_spec(cfg: SweepConfig) -> str:
    return str(float(cfg.fixed_deltas_mm[0])) if len(cfg.fixed_deltas_mm) == 1 else ",".join(str(float(v)) for v in cfg.fixed_deltas_mm)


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
    if output_file is not None:
        cmd.extend(["--output-file", str(output_file)])
    if completed_sweeps is not None:
        cmd.extend(["--completed-sweeps", str(int(completed_sweeps))])
    owned = {"--machineType", "--machine-type", "--sweep-config-file", "--sweep-config", "--sweepFile",
             "--fixed-targets", "--fixedTargets", "--fixed-target"}
    if output_file is not None:
        owned.update(("--output-file", "--output", "--out"))
    if completed_sweeps is not None:
        owned.add("--completed-sweeps")
    forwarded = iter(extra_args)
    for arg in forwarded:
        if str(arg).split("=", 1)[0] in owned:
            if "=" not in str(arg):
                next(forwarded, None)
        elif str(arg) != "--hp-sim-reset":
            cmd.append(str(arg))
    return cmd


def _dataset_force_tuning(dataset: Optional[dict]) -> Optional[dict]:
    if not isinstance(dataset, dict) or not isinstance(dataset.get("config"), dict):
        return None
    tuning = dataset["config"].get("force_tuning") or dataset["config"].get("torque_tuning")
    if not isinstance(tuning, dict):
        return None
    def _coerce(*keys: str) -> Optional[float]:
        for k in keys:
            val = tuning.get(k)
            if isinstance(val, (int, float)) and np.isfinite(val):
                return float(val)
        return None
    low, mid, high = _coerce("force_low_n", "torque_low_n"), _coerce("force_mid_n", "torque_mid_n"), _coerce("force_max_n", "torque_max_n")
    if low is None or mid is None or high is None:
        return None
    return {**tuning, "force_low_n": low, "force_mid_n": mid, "force_max_n": high}


def _collector_has_force_overrides(args: Sequence[str]) -> bool:
    return _arg_has_flag(
        args, "--force-low", "--forceLow", "--force-mid", "--forceMid", "--force-max", "--forceMax",
        "--auto-tune-force", "--autoTuneForce", "--no-auto-tune-force", "--noAutoTuneForce",
    )


def _inject_force_args(dataset: dict, collector_args: Sequence[str]) -> Tuple[List[str], Optional[dict], bool]:
    force_tuning = _dataset_force_tuning(dataset)
    args = list(collector_args)
    if force_tuning is None or _collector_has_force_overrides(args):
        return args, force_tuning, False
    args.extend([
        "--force-low", str(force_tuning["force_low_n"]),
        "--force-mid", str(force_tuning["force_mid_n"]),
        "--force-max", str(force_tuning["force_max_n"]),
        "--no-auto-tune-force",
    ])
    return args, force_tuning, True


def build_semi_auto_parser() -> argparse.ArgumentParser:
    from autocal.cli_help import CalibrationArgumentParser

    parser = CalibrationArgumentParser(description="Non-interactive joint closure autocalibration.")
    parser.add_argument("--machine-type", choices=MACHINE_TYPE_INPUT_CHOICES, required=True, metavar="TYPE",
                        help="Machine geometry: slideprinter, hangprinter_3/4/5, hangprinter_5_pulley_reduced (aliases accepted).")
    parser.add_argument("--no-collect", action="store_true", help="Replay saved sweeps without collecting new measurements.")
    parser.add_argument("--research-replay", action="store_true",
                        help="Replay an archive for analysis. Accept legacy bootstrap hashes as archival metadata and report parameters without sending them.")
    parser.add_argument("--dataset", type=Path, default=None, help="Input/output sweep dataset (default: autocal/data/default_dataset.json).")
    parser.add_argument("--sweep-points", type=int, default=None, help="Settled points per direction (default: 4).")
    parser.add_argument("--max-steps", type=int, default=None, help="Maximum profiled attempts after startup (default: 8).")
    parser.add_argument("--stage-artifacts", type=Path, default=None, help="Save fit and planning snapshots for stage replay.")
    parser.add_argument("--full-auto-log", type=Path, default=None, help="Write JSONL logs to this path (default: <dataset>.full_auto_log.jsonl).")
    parser.add_argument("--verbose", action="store_true", help="Print every log entry to the console with wall and simulation timestamps.")
    parser.add_argument("--patience", type=int, default=3, help="Accepted for benchmark runner compatibility.")
    parser.add_argument("--precision", dest="precision", default=None,
                        help="Joint uncertainty target in mm: low=5, medium=1 (default), high=0.5, or a positive number.")
    parser.add_argument("--use-noise-mean", action=argparse.BooleanOptionalAction, default=None,
                        help="Use per-point noise mean (mu) instead of raw encoder angles when available (default: enabled).")
    parser.add_argument("--residuals-csv", type=Path, default=None, help="Write per-point residuals CSV to this path.")
    parser.add_argument("--report", action="store_true", help="Generate leave-one-path-out diagnostic PNG beside the dataset.")
    parser.add_argument("--compliance-probe", action=argparse.BooleanOptionalAction, default=None,
                        help="Run fixed-pose force-step compliance probes during collection to measure axial line stiffness M666 S (default: off).")
    parser.add_argument("--force-contrast", action=argparse.BooleanOptionalAction, default=False,
                        help="Alternate nominal and higher feasible sensor forces across profiled paths.")
    parser.add_argument("--candidate-count", type=int, default=None, help="Fixed-delta grid size (default: 7).")
    parser.add_argument("--delta-min", type=float, default=None)
    parser.add_argument("--delta-max", type=float, default=None)
    parser.add_argument("--regularization", type=_positive_finite_float, default=1e-6,
                        help="Positive information-matrix ridge for candidate ranking (default: 1e-6).")
    parser.add_argument("--min-fixed-delta-spacing-mm", type=float, default=None,
                        help="Minimum spacing (mm) from previously collected fixed deltas with the same sign (default: 0).")
    parser.add_argument("--write-sweep-config", type=Path, default=None,
                        help="Write each planned sweep config to this path.")
    parser.add_argument("--physics-substeps", type=int, choices=range(1, 17), metavar="N",
                        help="Physics steps per firmware tick, 1..16 (default: simulator setting).")
    parser.add_argument("--open-loop-motors", action="store_true", help="Use open-loop motors in the simulator.")
    parser.add_argument("--matched-pairs", action="store_true",
                        help="Revisit each sweep point from beyond it to identify sheave bearing friction (B1).")
    parser.add_argument("--collector-args", nargs=argparse.REMAINDER, default=(), help="Extra collector options; place last.")
    parser.add_argument("--firmware", choices=["rrf", "klipper"], default="rrf", help="Firmware flavor to target (default: rrf).")
    parser.add_argument("--config", type=str, default=None, help="Simulator configuration path for the selected firmware.")
    parser.add_argument("--rrf-config", type=str, default=None, help="Path to RRF simulator config file (env fallback: AUTOCAL_RRF_SIM_CONFIG).")
    parser.add_argument("--klipper-config", type=str, default=None, help="Path to Klipper simulator config file (env fallback: AUTOCAL_KLIPPER_SIM_CONFIG).")
    parser.add_argument("--sim", "--simulation", action="store_true", help="Use simulator + hp-sim WebSocket bridge.")
    parser.add_argument("--keep-sim-alive", action="store_true", help="Leave simulator process running after exit (only when --sim).")
    parser.add_argument("--hp-sim-reset", action="store_true", help="Reset hp-sim once before the first sweep (only when --sim).")
    parser.add_argument("--debug-sweep-actions", action="store_true", help="Enable sweep collector debug traces.")
    parser.add_argument("--speedup", type=float, default=None, help="Simulator speed multiplier passed to collection.")
    return parser


__all__ = [name for name in globals() if not name.startswith("__")]
