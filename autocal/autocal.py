"""Unified joint-closure autocalibration CLI for Hangprinter and Slideprinter."""
from __future__ import annotations

from contextlib import ExitStack, contextmanager, nullcontext, redirect_stderr, redirect_stdout
from datetime import datetime
import json
import os
from pathlib import Path
import queue
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from autocal import extended_reference
from autocal._autocal_common import *  # noqa: F401,F403
from autocal._autocal_common import (
    _enable_calibrated_flex,
    _gcode_reply_error,
    _strip_cli_option,
)
from autocal.compliance import (
    EXPORTABLE_M666_S_PROVENANCES,
    assess_compliance_probe_sufficiency,
    with_known_rope_storage,
)
from autocal.compliance_diagnostics import estimate_compliance_diagnostics
from autocal.design import check_joint_epoch, collect_joint_paths, joint_fit, profile_seed, write_joint_diagnostics
from autocal.equal_strain import profile_policy_error
from autocal.firmware_apply import apply_calibration
from autocal.observations import load_observations
from autocal.pose_fit import PosePhysicalModel
from autocal.pose_observations import sheave_friction_per_line
from autocal.rough_bootstrap import (
    MAX_EXTRA_ROUGH_SWEEPS,
    assess_rough_geometry,
    bootstrap_state_error,
    next_rough_sweep,
    recorded_joint_options,
    recorded_joint_strategy,
    recorded_validation_paths,
    supports_joint_replay,
    write_bootstrap_state,
)
from autocal.spool_replay import untraced_history_error
from autocal.sweep_strategy import (
    DENSE_POINTS,
    JOINT_ATTEMPTS,
    JOINT_MACHINES,
    JOINT_POINTS,
    MIN_PROFILED_PATHS,
    STABLE_STEP_MM,
    JointBudgetExhausted,
    resolve_precision_mm,
)


# Exit code of collect_sweep_data.mjs when it could not confirm that the motors hold position.
MOTORS_NOT_HELD_EXIT_CODE = 4
# The collector may spend 9 s putting the motors back in position mode before it exits.
COLLECTOR_STOP_TIMEOUT_S = 12.0


@contextmanager
def _handle_signals(signals, handler):
    """Handle signals this way for a while. Signals the caller chose to ignore, as nohup does, stay ignored."""
    previous = {}
    if threading.current_thread() is threading.main_thread():
        previous = {sig: signal.getsignal(sig) for sig in signals}
    replaced = {sig: old for sig, old in previous.items() if old is not signal.SIG_IGN}
    try:
        for sig in replaced:
            signal.signal(sig, handler)
        yield
    finally:
        for sig, old in replaced.items():
            signal.signal(sig, signal.SIG_DFL if old is None else old)


def _exit_on_signal(signum, _frame):
    raise SystemExit(128 + signum)


def _stop_collector(process, log) -> None:
    """Stop the collector, leaving it time to hold the motors, and say so if it could not."""
    # Repeated signals must not end the wait before the outcome is known.
    with _handle_signals((signal.SIGINT, signal.SIGTERM, signal.SIGHUP), signal.SIG_IGN):
        _stop_process(process, COLLECTOR_STOP_TIMEOUT_S)
    if process.wait() in (MOTORS_NOT_HELD_EXIT_CODE, -signal.SIGKILL):
        log("; MOTORS MAY STILL BE PULLING: the collector could not confirm position mode. "
            "Use the emergency stop if the machine is not at rest.")


class BrowserCollector:
    """Run sequential collection commands over one persistent simulator bridge process."""

    def __init__(self, log_line, on_spawn=None):
        self.log_line = log_line
        self.on_spawn = on_spawn
        self.process = None

    def collect(self, cmd):
        if self.process is None:
            self.process = subprocess.Popen(
                [*cmd[:2], "--autocal-session"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding="utf-8", errors="replace",
                start_new_session=not bool(os.environ.get("HP_SIM5_AUTOCAL_JOB")),
            )
            if self.on_spawn is not None:
                self.on_spawn(self.process)
        process = self.process
        try:
            process.stdin.write(json.dumps(cmd[2:]) + "\n")
            process.stdin.flush()
        except BrokenPipeError:
            pass
        for line in process.stdout:
            if line == "AUTOCAL_COLLECTOR_COMPLETE\n":
                return
            self.log_line(line.rstrip("\n"))
        raise subprocess.CalledProcessError(process.wait() or 1, cmd)

    def close(self, *, force: bool = False):
        if self.process is None:
            return
        process, self.process = self.process, None
        try:
            if force:
                _stop_collector(process, self.log_line)
                return
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            _stop_collector(process, self.log_line)
        finally:
            with process.stdout:
                for line in process.stdout:
                    self.log_line(line.rstrip("\n"))


LOG_COLUMN_HEADER = f"{'wall':>10}  {'sim':>10}  | message"


def _format_log_entry(msg: str, *, wall_s: float, sim_s: Optional[float]) -> str:
    sim = "-" if sim_s is None else f"{sim_s:.2f}s"
    return f"{wall_s:9.2f}s  {sim:>10}  | {msg}"


def _collector_output_lines(stream, idle_s: float = 0.25):
    """Yield collector output lines, flushing idle partial prompts without select()."""
    fd = stream.fileno()
    chunks: "queue.Queue[Optional[bytes]]" = queue.Queue()

    def pump():
        try:
            while chunk := os.read(fd, 65536):
                chunks.put(chunk)
        finally:
            chunks.put(None)

    threading.Thread(target=pump, name="collector-output", daemon=True).start()
    pending = b""
    while True:
        try:
            chunk = chunks.get(timeout=idle_s)
        except queue.Empty:
            if pending:
                yield pending.decode("utf-8", "replace")
                pending = b""
            continue
        if chunk is None:
            break
        *lines, pending = (pending + chunk).split(b"\n")
        for line in lines:
            yield line.rstrip(b"\r").decode("utf-8", "replace")
    if pending:
        yield pending.decode("utf-8", "replace")


class _LineSink:
    """File-like stand-in for redirected stdout/stderr that logs each complete line."""

    def __init__(self, log_line):
        self.log_line = log_line
        self.pending = ""

    def write(self, text):
        *lines, self.pending = (self.pending + text).split("\n")
        for line in lines:
            self.log_line(line)
        return len(text)

    def close(self):
        if self.pending:
            self.log_line(self.pending)
            self.pending = ""


def _with_compliance_probe(args: Sequence[str], *, enabled: bool) -> List[str]:
    if enabled:
        return list(args)
    out = _strip_cli_option(args, ("--compliance-probe",))
    out = [a for a in out if a != "--no-compliance-probe"]
    out.append("--no-compliance-probe")
    return out


def _bootstrap_stop_reason(error, checks):
    if isinstance(error, KeyboardInterrupt):
        return "bootstrap-interrupted"
    # A collector exit (including a cable solver failure) is retryable at
    # every stage. Only a completed measurement can reject the geometry.
    if isinstance(error, subprocess.CalledProcessError):
        return "bootstrap-collection-failed"
    if isinstance(error, JointBudgetExhausted):
        return "joint-budget-exhausted"
    return "joint-validation-failed" if checks and checks[-1]["ready"] else "unreliable-rough-bootstrap"


def full_auto_loop(**kwargs) -> int:
    # The collector runs in its own session, so only this process can stop it.
    # Headless runs already have handlers, which also record the interruption.
    signals = () if kwargs.get("headless_sim") is not None else (signal.SIGTERM, signal.SIGHUP)
    with _handle_signals(signals, _exit_on_signal), ExitStack() as resources:
        return _full_auto_loop(resources, **kwargs)


def _full_auto_loop(
    resources: ExitStack,
    *,
    work_dataset: Optional[Path],
    machine_type: str,
    max_steps: int = JOINT_ATTEMPTS,
    use_noise_mean: bool = True,
    residuals_csv: Optional[Path] = None,
    generate_report: bool = False,
    candidate_count: int = 7,
    delta_min: Optional[float] = None,
    delta_max: Optional[float] = None,
    regularization: float = 1e-6,
    min_fixed_delta_spacing_mm: float = 0.0,
    write_cfg: Optional[Path] = None,
    collector_args: Sequence[str] = (),
    sim: bool = False,
    keep_sim_alive: bool = False,
    hp_sim_reset: bool = False,
    sweep_points: Optional[int] = JOINT_POINTS,
    full_auto_log: Optional[Path] = None,
    stable_step_mm: float = STABLE_STEP_MM,
    verbose: bool = False,
    force_contrast: bool = False,
    no_collect: bool = False,
    research_replay: bool = False,
    firmware: str = "rrf",
    config: Optional[str] = None,
    rrf_config: Optional[str] = None,
    klipper_config: Optional[str] = None,
    headless_sim=None,
    stage_artifacts: Optional[Path] = None,
    compliance_bootstrap_sweeps: Optional[int] = None,
    compliance_probe_schedule: str = "all",
    compliance_estimator: str = "settled",
    stiffness_provenance: Optional[str] = None,
    **_,
) -> int:
    no_collect = no_collect or research_replay
    dataset_path = Path(work_dataset) if work_dataset is not None else Path("autocal/data/default_dataset.json")
    if no_collect and not dataset_path.exists():
        print(f"; --no-collect needs an existing dataset; {dataset_path} does not exist", file=sys.stderr)
        return 2
    if error := bootstrap_state_error(dataset_path, research_replay=research_replay):
        print(f"; {error}")
        return 2
    if sweep_points is None:
        sweep_points = JOINT_POINTS
    if dataset_path.exists() and not no_collect:
        print("; Joint calibration needs a fresh dataset path (or --no-collect to replay an existing recording).")
        return 2

    log_path = Path(full_auto_log) if full_auto_log is not None else _unique_path(
        dataset_path.with_name(f"{dataset_path.stem}.full_auto_log.jsonl")
    )
    text_log_path = _unique_path(dataset_path.with_name(f"{dataset_path.stem}.full_auto.log"))
    text_log_path.parent.mkdir(parents=True, exist_ok=True)
    text_log_path.write_text("", encoding="utf-8")
    log_handle = resources.enter_context(text_log_path.open("a", encoding="utf-8"))
    log_handle.write(LOG_COLUMN_HEADER + "\n")
    console = sys.stdout
    run_started = time.monotonic()
    if extended_reference.enabled():
        log_handle = extended_reference.EventLog(log_handle, text_log_path)
        extended_reference.emit("run_start", argv=sys.argv)
        extended_reference.artifact(dataset_path)

    def _sim_seconds() -> Optional[float]:
        return None if headless_sim is None else headless_sim.simulated_seconds()

    def _write_entry(msg: str) -> str:
        line = _format_log_entry(str(msg), wall_s=time.monotonic() - run_started, sim_s=_sim_seconds())
        log_handle.write(line + "\n")
        log_handle.flush()
        return line

    def _log_line(msg: str) -> None:
        line = _write_entry(msg)
        if verbose:
            print(line, file=console, flush=True)

    def _log_console(msg: str) -> None:
        line = _write_entry(msg)
        print(line if verbose else msg, file=console, flush=True)

    def _log_event(payload: Dict[str, object]) -> None:
        sim_s = _sim_seconds()
        _append_jsonl(log_path, {
            **payload,
            "wall_s": round(time.monotonic() - run_started, 3),
            "sim_s": None if sim_s is None else round(sim_s, 3),
        })

    def _finalize(code: int) -> int:
        extended_reference.artifact(dataset_path)
        extended_reference.artifact(text_log_path)
        extended_reference.artifact(log_path)
        extended_reference.emit("run_complete", returncode=code)
        return code

    def _log_context():
        sink = _LineSink(_log_line)
        stack = ExitStack()
        stack.enter_context(redirect_stdout(sink))
        stack.enter_context(redirect_stderr(sink))
        stack.callback(sink.close)
        return stack

    _log_line(f"command: {shlex.join(sys.argv)}")
    if extended_reference.enabled() and stage_artifacts is None:
        stage_artifacts = dataset_path.with_name(f"{dataset_path.stem}.stages")
    if stage_artifacts is not None:
        stage_artifacts = _unique_path(Path(stage_artifacts))
        stage_artifacts.mkdir(parents=True)
        _log_console(f"Writing stage artifacts to: {stage_artifacts}")

    provider = get_firmware_provider(firmware)
    _log_console(f"Writing additional info to log: {text_log_path}")
    if no_collect:
        try:
            recorded_type = _require_machine_type(load_observations(dataset_path), context=str(dataset_path))
        except (OSError, ValueError) as error:
            _log_console(f"; joint calibration stopped: {error}")
            return _finalize(2)
        if recorded_type != _normalize_machine_type(machine_type):
            message = f"Recording machine type '{recorded_type}' does not match --machine-type '{machine_type}'."
            if not research_replay:
                _log_console(f"; {message} No settings applied.")
                return _finalize(2)
            _log_console(f"; {message} Using '{recorded_type}' for research replay.")
        machine_type = recorded_type

    sim_config = _resolve_sim_config(
        machine_type=machine_type, firmware=firmware, config=config,
        rrf_config=rrf_config, klipper_config=klipper_config,
        layering=_arg_has_flag(collector_args, "--line-layering"),
    )
    extended_reference.artifact(REPO_ROOT / RRF_SIM_VSD_PATH / str(sim_config) if firmware == "rrf" else Path(sim_config))

    collector_args_eff = _strip_cli_option(list(collector_args), ("--firmware",))
    collector_args_eff.extend(["--firmware", str(firmware)])
    if firmware == "klipper" and sim_config is not None:
        collector_args_eff = _strip_cli_option(collector_args_eff, ("--config",))
        collector_args_eff.extend(["--config", str(sim_config)])
    collector_args_eff = _apply_simulation_defaults(collector_args_eff, sim=sim)

    if compliance_estimator == "continued" and not no_collect:
        if (_collector_has_base_radii_override(collector_args_eff)
                or _arg_has_flag(collector_args_eff, "--force-buildup-factor", "--forceBuildupFactor")):
            _log_console(
                "; continued-loading collection requires the current spool settings. "
                "Remove the base-radii and buildup-factor overrides, which write M666 before measurement."
            )
            return _finalize(2)

    collector_speedup = _float_or_none(_arg_value(collector_args_eff, "--speedup"))
    if collector_speedup is not None and collector_speedup <= 0:
        collector_speedup = None
    reset_pending = bool(sim and hp_sim_reset)
    rrf_server, server_explicit, port = _resolve_rrf_target(collector_args)
    if sim and not no_collect and not server_explicit and not _arg_has_flag(collector_args, "--no-spawn-rrf-simulator"):
        target_port = port or DEFAULT_RRF_PORT
        _log_line(f"; starting {firmware} simulator at http://localhost:{target_port} (config: {sim_config})")
        sim_process = provider.start_simulator(target_port, sim_config=sim_config, speedup=collector_speedup)
        if not keep_sim_alive:
            resources.callback(_stop_process, sim_process)
        provider.wait_for_ready(f"http://localhost:{target_port}")

    def _calibration_gcode(command: str) -> str:
        reply = (
            headless_sim.request("gcode", line=command)["result"].get("reply", "")
            if headless_sim is not None else provider.send_gcode(rrf_server, command)
        )
        if error := _gcode_reply_error(reply):
            raise RuntimeError(error)
        return reply

    def _emit_summary_and_send(best_plan: Dict[str, object], *, summary_meta: Dict[str, object]) -> int:
        dataset_now = best_plan["dataset"]
        m669 = _m669_from_plan(best_plan)
        m666 = _m666_from_plan(best_plan)
        m666_1 = _m666_1_from_plan(best_plan)
        measured_stiffness = best_plan.get("measured_stiffness")
        model = best_plan.get("physical_model")
        continued = (
            compliance_estimator == "continued"
            or best_plan.get("compliance_estimator") == "continued"
            or getattr(model, "compliance_estimator", None) == "continued"
        )
        recorded_m666 = (dataset_now.get("config") or {}).get("m666_before_data_collection")
        configured_buildup = summary_meta.get("configured_buildup", False)
        if (not no_collect and firmware == "rrf" and not continued and (recorded_m666 or m666 or m666_1)
                and not configured_buildup):
            try:
                fitted_m666 = (dataset_now.get("config") or {}).get("m666_before_data_collection") or {}
                known_ea = (
                    _float_or_none(fitted_m666.get("S"))
                    if getattr(model, "stiffness_provenance", None) == "intrinsic_known" else None
                )
                m666 = _enable_calibrated_flex(
                    m666, _calibration_gcode("M666"), known_rope_ea=known_ea,
                    fitted_storage=(bool(dataset_now.get("spool_trace")) and fitted_m666.get("V") == 1),
                )
            except Exception as exc:
                _log_console(f"; could not check current flex mode: {exc}")
                return _finalize(1)
        anchors = best_plan.get("anchors")
        sheave_delta = float(getattr(model, "sheave_friction_n", 0.0))
        sheave_friction = sheave_friction_per_line(dataset_now, sheave_delta) if sheave_delta > 0.0 else None
        try:
            compliance = estimate_compliance_diagnostics(
                dataset_now, anchors, best_plan.get("home_offsets_mm"),
                winding_anchors=getattr(model, "winding_anchors", None),
            )
        except (ValueError, KeyError, TypeError, AttributeError, IndexError, np.linalg.LinAlgError) as error:
            _log_line(f"; compliance diagnostics unavailable: {error}")
            compliance = None
        _log_event({
            "timestamp": datetime.now().isoformat(), "dataset": str(dataset_path),
            "event": "summary", "m669": m669, "m666": m666, "m666_1": m666_1,
            "measured_stiffness": measured_stiffness if isinstance(measured_stiffness, dict) else None,
            "sheave_friction": sheave_friction, "compliance_diagnostics": compliance,
            "anchors": np.asarray(anchors, dtype=float).tolist(),
            "fitted_anchors": np.asarray(anchors, dtype=float).tolist(),
            "selection": dict(summary_meta),
        })
        _log_console("")
        _log_console("== Calibration summary ==")
        _log_console(f"Maximum estimated shift when omitting one path: {summary_meta['max_shift_mm']:.2f} mm")
        _log_console(f"Effective extension scale: {summary_meta['effective_extension_scale']:.3f} (fit only, no stiffness write)")
        _log_console("These checks cannot detect a shared scale error. Accuracy depends on configured spool radii and gearing.")
        if configured_buildup:
            _log_console("Anchor fit uses the configured spool buildup. Calibration preserves the spool and line settings.")
        _log_console(f"A 1% length scale error could shift a coordinate by about {summary_meta['one_percent_scale_mm']:.1f} mm.")
        if m669:
            _log_console(f"Anchors (M669): {m669}")
        elif anchors is not None:
            _log_console(f"Anchors: {np.array2string(np.asarray(anchors), precision=2, separator=', ')}")
        if m666:
            _log_console(f"Line model (M666): {m666}")
        if m666_1:
            _log_console(f"Structural compliance (M666.1): {m666_1}")
        if isinstance(measured_stiffness, dict):
            cfg_prov = str(measured_stiffness.get("configured_stiffness_provenance", "unverified"))
            if (bool(measured_stiffness.get("export_m666_s", False))
                    and measured_stiffness.get("stiffness_provenance") in EXPORTABLE_M666_S_PROVENANCES
                    and measured_stiffness.get("intrinsic_rope_stiffness_n") is not None):
                s_val = float(measured_stiffness["intrinsic_rope_stiffness_n"])
                _log_console(
                    f"Intrinsic rope stiffness (M666 S): S{s_val:.1f} N "
                    f"(source={measured_stiffness.get('source', 'measured')}, "
                    f"provenance={measured_stiffness['stiffness_provenance']}, "
                    f"k={float(measured_stiffness.get('k_hat', 1.0)):.4f})"
                )
            elif bool(measured_stiffness.get("export_m666_1_c", False)):
                c_scalar = measured_stiffness.get("structural_compliance_scalar_mm_per_n")
                ea_known = measured_stiffness.get("configured_rope_stiffness_n")
                if c_scalar is not None and ea_known is not None:
                    _log_console(
                        f"L3 structural compliance (M666.1 C): {float(c_scalar):.6f} mm/N "
                        f"(holding independently supplied rope EA={float(ea_known):.1f} N fixed; M666 S preserved)"
                    )
            elif measured_stiffness.get("stiffness_n") is not None:
                eff_s = _float_or_none(measured_stiffness.get("effective_span_stiffness_n"))
                label = "Effective span stiffness" if eff_s is not None else "Stiffness diagnostic"
                value = eff_s if eff_s is not None else float(measured_stiffness["stiffness_n"])
                reason = str(measured_stiffness.get("export_blocked_reason", "l1_l3_not_separated"))
                _log_console(
                    f"{label} (not exported to M666 S; {reason}, configured M666 S provenance={cfg_prov}): {value:.1f} N "
                    f"(source={measured_stiffness.get('source', 'measured')}, k={float(measured_stiffness.get('k_hat', 1.0)):.4f})"
                )
        if sheave_friction is not None:
            _log_console(
                f"Sheave friction (D per axis, N): D{':'.join(f'{d:.3f}' for d in sheave_friction)} "
                f"(Delta={sheave_delta:.4f} N per wheel)"
            )
        if compliance and compliance.get("system_identification"):
            sysid = compliance["system_identification"]
            atc = sysid.get("apparent_transient_compliance") or {}
            parts = []
            if sysid.get("elastic_stiffness_n") is not None:
                parts.append(f"EA_apparent_el={sysid['elastic_stiffness_n']:.1f} N")
            if atc.get("apparent_transient_fraction") is not None:
                parts.append(f"apparent_transient_frac={atc['apparent_transient_fraction']:.3f}")
            if atc.get("apparent_transient_tau_s") is not None:
                parts.append(f"apparent_tau={atc['apparent_transient_tau_s']:.2f} s")
            if parts:
                _log_console(f"Compliance transient diagnostics (unattributed): {', '.join(parts)}")
        elif compliance and compliance["unloading"]:
            _log_console(f"Unloading effective stiffness: {compliance['unloading']['stiffness_n']:.1f} N")

        if continued:
            _log_console("; continued-loading calibration is report-only")
            return _finalize(0)
        if research_replay:
            _log_console("; research replay is report-only")
            return _finalize(0)
        if headless_sim is not None and not no_collect:
            try:
                headless_sim.apply_parameters([m669, m666, m666_1])
            except Exception as exc:
                _log_console(f"; failed to apply parameters: {exc}")
                for note in getattr(exc, "__notes__", ()):
                    _log_console(f"; {note}")
                return _finalize(1)
            return _finalize(0)
        commands = [cmd for cmd in (m669, m666, m666_1) if isinstance(cmd, str) and cmd.strip()]
        if commands:
            if sim and no_collect and not server_explicit:
                _log_console("; --sim + --no-collect set; skipping M669/M666/M666.1 send.")
            elif firmware == "klipper":
                _log_console("; --firmware klipper set; skipping M669/M666/M666.1 send.")
            else:
                def send_for_application(command):
                    _log_console(f"Sending {command} to {rrf_server}")
                    return provider.send_gcode(rrf_server, command)
                try:
                    report = {}
                    apply_calibration(send_for_application, commands, report)
                except Exception as exc:
                    _log_console(f"; failed to apply parameters: {exc}")
                    for note in getattr(exc, "__notes__", ()):
                        _log_console(f"; {note}")
                    return _finalize(1)
                if report.get("saved_parameters_permanent"):
                    _log_event({
                        "event": "firmware_save", "timestamp": datetime.now().isoformat(), "dataset": str(dataset_path),
                        "saved_parameters_permanent": report["saved_parameters_permanent"],
                        "m501_missing": report["m501_missing"],
                    })
                if not sim and report.get("m501_missing"):
                    _log_console("Anchors are active now and stored in config-override.g. "
                                 "They will not load after restart unless you add M501 at the end of config.g.")
                    _log_console("Alternatively, paste these settings into config.g:")
                    for command in commands:
                        _log_console(command)
        else:
            _log_console("Sending M669 skipped (no command available)")
        return _finalize(0)

    def finish_joint(plan, checks):
        if residuals_csv or generate_report:
            write_joint_diagnostics(plan["dataset"], checks, dataset_path, residuals_csv, generate_report)
        if not checks["accepted"] or _full_auto_stop_path(dataset_path).exists():
            reasons = ", ".join(checks.get("failed_checks", [])) or "stop requested"
            _log_console(f"; Joint calibration stopped without validation ({reasons}). No settings applied.")
            return _finalize(2)
        if headless_sim is not None:
            headless_sim.manifest["stop_reason"] = JOINT_VALIDATION_STOP_REASON
        return _emit_summary_and_send(plan, summary_meta=checks)

    max_steps = max(1, int(max_steps))
    _log_line("Sweep strategy: joint")
    if sweep_points is not None:
        collector_args_eff.extend(["--sweepPoints", str(sweep_points)])

    browser_collector = None
    if sim and not no_collect and not _arg_has_flag(collector_args_eff, "--no-ws"):
        if headless_sim is None and not _arg_has_flag(collector_args_eff, "--headless-url"):
            raw_ws_port = _arg_value(collector_args_eff, "--ws-port")
            ws_port = int(raw_ws_port) if raw_ws_port and raw_ws_port.isdigit() else 8790
            if ws_port > 0:
                _log_console(f"; --sim: collection waits for a browser connected to ws://localhost:{ws_port}")
                _log_console(f";        open http://localhost:5173/hp-sim5/hp-sim-3d/?gcode_ws=ws://localhost:{ws_port} and keep the simulator page open")
        if not _arg_has_flag(collector_args_eff, "--step-gcode", "--step-gcodes", "--interactive-gcode"):
            browser_collector = BrowserCollector(
                _log_line, on_spawn=(lambda p: headless_sim.track_process("collector", p)) if headless_sim is not None else None,
            )
            resources.callback(browser_collector.close)

    def _run_collection_command(cmd: Sequence[str]) -> None:
        extended_reference.emit("collection_start", cmd=list(cmd))
        if browser_collector is not None:
            try:
                browser_collector.collect(cmd)
            except BaseException as exc:
                extended_reference.emit("collection_exit", returncode=getattr(exc, "returncode", -1))
                extended_reference.artifact(dataset_path)
                if not isinstance(exc, subprocess.CalledProcessError):
                    browser_collector.close(force=True)
                raise
            extended_reference.emit("collection_exit", returncode=0)
            extended_reference.artifact(dataset_path)
            return
        owns_session = not bool(os.environ.get("HP_SIM5_AUTOCAL_JOB"))
        process = subprocess.Popen(
            cmd, stdin=None if headless_sim is None else subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=owns_session,
        )
        if headless_sim is not None:
            headless_sim.track_process("collector", process)
        try:
            for line in _collector_output_lines(process.stdout):
                _log_line(line)
            code = process.wait()
            extended_reference.emit("collection_exit", returncode=code)
            extended_reference.artifact(dataset_path)
            if code:
                raise subprocess.CalledProcessError(code, cmd)
        finally:
            _stop_collector(process, _log_console)

    if _full_auto_stop_path(dataset_path).exists():
        _log_console("; Stop requested. No settings applied.")
        return _finalize(2)

    if dataset_path.exists():
        if not no_collect:
            _log_console("; Joint calibration needs a fresh dataset path (or --no-collect to replay an existing recording).")
            return _finalize(2)
        try:
            rough, _ = recorded_validation_paths(dataset_path, research_replay=research_replay)
            profiles = load_observations(dataset_path)
            if _normalize_machine_type(profiles["machine_type"]) != machine_type:
                raise ValueError("Joint recording requires the original machine type")
            if not recorded_joint_strategy(dataset_path):
                _normalize_dataset_point_roles(profiles)
                if rough is not None:
                    _normalize_dataset_point_roles(rough)
            if rough is None:
                seed = profile_seed(profiles, use_noise_mean=use_noise_mean)
            else:
                rough_fit, check = assess_rough_geometry(rough, use_noise_mean=use_noise_mean, joint=True)
                if not check["ready"]:
                    raise ValueError("Recorded joint calibration failed the geometry check")
                seed = rough_fit["anchors"]
            return finish_joint(*joint_fit(
                rough, profiles, seed,
                precision_mm=stable_step_mm, use_noise_mean=use_noise_mean, log=_log_event, dataset_path=dataset_path,
                compliance_estimator=compliance_estimator, stiffness_provenance=stiffness_provenance,
                stage_artifacts=stage_artifacts,
            ))
        except (ValueError, np.linalg.LinAlgError) as error:
            _log_console(f"; joint calibration stopped: {error}")
            return _finalize(2)

    if no_collect:
        _log_console(f"; --no-collect set but {dataset_path} is missing; not collecting.")
        return _finalize(2)

    dataset_path.parent.mkdir(parents=True, exist_ok=True)
    write_bootstrap_state(dataset_path, "collecting_rough")
    bootstrap_cfg = dataset_path.with_suffix(".bootstrap_cfg.txt")
    bootstrap_sweep_count = _write_bootstrap_sweep_config(bootstrap_cfg, machine_type=str(machine_type))
    owned_bootstrap = (
        "--output-file", "--output", "--out", "--observability-file", "--obs-file",
        "--machineType", "--machine-type", "--sweepMethod", "--sweep-method",
        "--sweep-config-file", "--sweep-config", "--sweepFile", "--fixed-targets",
        "--fixedTargets", "--completed-sweeps", "--fixed-target", "--max-travel-mm", "--max-travel",
    )
    argv_eff = _strip_cli_option(list(collector_args_eff), owned_bootstrap)
    argv_eff.append("--joint-sweeps")
    if reset_pending and not _arg_has_flag(argv_eff, "--hp-sim-reset"):
        argv_eff.append("--hp-sim-reset")
    if "--return-to-origin" not in argv_eff and "--returnToOrigin" not in argv_eff:
        argv_eff.append("--return-to-origin")
    bootstrap_argv = _with_compliance_probe(argv_eff, enabled=False)
    cmd = [
        "node", "autocal/control/cli/collect_sweep_data.mjs",
        "--machineType", str(machine_type),
        "--sweep-config-file", str(bootstrap_cfg),
        "--output-file", str(dataset_path),
        *bootstrap_argv,
    ]
    _log_line(f"; bootstrapping dataset ({bootstrap_sweep_count} sweeps, auto size-tune):")
    _log_line(";   " + " ".join(cmd))
    try:
        with _log_context():
            _run_collection_command(cmd)
    except (subprocess.CalledProcessError, KeyboardInterrupt, SystemExit) as error:
        write_bootstrap_state(dataset_path, "failed", reason=str(error))
        if isinstance(error, SystemExit):
            raise
        _log_console(f"; bootstrap collection stopped: {error}; partial data retained")
        if headless_sim is not None:
            headless_sim.manifest["stop_reason"] = _bootstrap_stop_reason(error, [])
        return _finalize(130 if isinstance(error, KeyboardInterrupt) else 2)
    _log_line(f"; bootstrap dataset written to {dataset_path}")

    rough = load_observations(dataset_path)
    checks = []
    rough_path = dataset_path.with_suffix(".rough_bootstrap.json")
    check_path = dataset_path.with_suffix(".rough_bootstrap_checks.json")
    force_args, _, _ = _inject_force_args(rough, [arg for arg in argv_eff if arg != "--hp-sim-reset"])

    def _collect_bootstrap_sweep(cfg, tag, *, previous, profile=None, probe_anchors=None, allow_rejection=False):
        cfg_path = dataset_path.with_suffix(f".{tag}.cfg.txt")
        output_path = dataset_path.with_suffix(f".{tag}.json")
        _write_sweep_config_file(cfg_path, cfg)
        if write_cfg is not None and profile is not None:
            _write_sweep_config_file(Path(write_cfg), cfg)
        sweep_cmd = _suggested_collect_command(
            cfg_path, cfg, machine_type=machine_type, output_file=output_path,
            completed_sweeps=sum(bool(s.get("data_points")) for s in previous["sweeps"]),
            extra_args=_with_compliance_probe(force_args, enabled=probe_anchors is not None),
        )
        if profile is not None:
            sweep_cmd.extend(["--sensor-force-profile", str(profile)])
        if probe_anchors is not None:
            sweep_cmd.extend(["--probe-estimated-anchors", json.dumps(probe_anchors.tolist())])
        _log_line(";   " + " ".join(sweep_cmd))
        with _log_context():
            _run_collection_command(sweep_cmd)
        result = load_observations(output_path)
        sweeps = result.get("sweeps", [])
        if allow_rejection and not sweeps and result.get("acquisition_rejections"):
            return result
        if len(sweeps) != 1 or not sweeps[0].get("data_points"):
            raise ValueError(f"Missing required bootstrap measurement {tag}; evidence: {output_path}")
        return result

    def _adaptive_probe_decision(previous, rough_anchors, probe_model, index):
        if (_arg_has_flag(collector_args_eff, "--no-compliance-probe")
                or not (_arg_has_flag(collector_args_eff, "--compliance-probe") or os.getenv("HP_SIM5_COMPLIANCE_PROBE"))):
            return False
        if compliance_bootstrap_sweeps is not None:
            return index <= compliance_bootstrap_sweeps
        if compliance_probe_schedule != "adaptive":
            return True
        provenance = getattr(probe_model, "stiffness_provenance", None) or stiffness_provenance
        ds = with_known_rope_storage(previous, provenance) if previous is not None else previous
        decision = assess_compliance_probe_sufficiency(
            ds, rough_anchors, None, estimator=compliance_estimator,
            winding_anchors=getattr(probe_model, "winding_anchors", None),
        )
        est = decision.get("estimate")
        if decision["sufficient"] and isinstance(est, dict):
            _log_line(
                f"; compliance probe schedule (adaptive, bootstrap {index}): skip "
                f"(sufficient; steps={est['num_steps']}, eff={est['effective_steps']:.1f}, "
                f"sensors={len(est['sensor_anchors'])}/{decision['required_sensors']}, "
                f"rel_k_std={decision['rel_k_std']:.4f}, EA={est['stiffness_n']:.1f} N)"
            )
        else:
            _log_line(f"; compliance probe schedule (adaptive, bootstrap {index}): probe ({decision['reason']})")
        _log_event({
            "timestamp": datetime.now().isoformat(), "dataset": str(dataset_path),
            "event": "compliance_probe_decision", "context": f"bootstrap {index}",
            "should_probe": bool(decision["should_probe"]), "reason": str(decision["reason"]),
            "rel_k_std": decision.get("rel_k_std"),
            "num_steps": est["num_steps"] if isinstance(est, dict) else 0,
            "sensor_anchors": est["sensor_anchors"] if isinstance(est, dict) else [],
        })
        return bool(decision["should_probe"])

    try:
        for extra in range(MAX_EXTRA_ROUGH_SWEEPS + 1):
            if _full_auto_stop_path(dataset_path).exists():
                raise ValueError("Joint calibration interrupted during initial measurement")
            write_bootstrap_state(dataset_path, "checking_rough", extra_sweeps=extra)
            _write_json(rough_path, rough)
            rough_fit, check = assess_rough_geometry(rough, use_noise_mean=bool(use_noise_mean), joint=True)
            checks.append(check)
            check_path.write_text(json.dumps({"checks": checks}, indent=2) + "\n", encoding="utf-8")
            _log_console(f"; rough bootstrap: {check}")
            if check["ready"]:
                break
            if extra == MAX_EXTRA_ROUGH_SWEEPS:
                raise ValueError(f"rough geometry is still unreliable after {len(rough['sweeps'])} sweeps")
            cfg = next_rough_sweep(rough, rough_fit, joint=True)
            added = _collect_bootstrap_sweep(cfg, f"rough_extra_{extra + 1}", previous=rough, allow_rejection=True)
            check_joint_epoch(rough, added)
            rough = _merge_sweep_datasets(rough, added)
            _write_json(dataset_path, rough)
        rough_anchors = rough_fit["anchors"]
        probe_model = PosePhysicalModel(winding_anchors=tuple(map(tuple, rough_anchors)))
        result = collect_joint_paths(
            rough, rough_anchors, dataset_path, collect=_collect_bootstrap_sweep,
            count=sweep_points, max_steps=max_steps, precision_mm=stable_step_mm,
            use_noise_mean=use_noise_mean, stop_file=_full_auto_stop_path(dataset_path),
            log=_log_event, announce=_log_console,
            probe_decision=lambda prev, idx: _adaptive_probe_decision(prev, rough_anchors, probe_model, idx),
            compliance_estimator=compliance_estimator, stiffness_provenance=stiffness_provenance,
            force_contrast=force_contrast, stage_artifacts=stage_artifacts,
            planning_options=dict(
                candidate_count=candidate_count, delta_min=delta_min, delta_max=delta_max,
                min_fixed_delta_spacing_mm=min_fixed_delta_spacing_mm,
                regularization=regularization, use_noise_mean=use_noise_mean,
            ),
        )
        return finish_joint(*result)
    except (ValueError, np.linalg.LinAlgError, subprocess.CalledProcessError, KeyboardInterrupt, SystemExit) as error:
        write_bootstrap_state(dataset_path, "failed", reason=str(error))
        _log_console(f"; checked bootstrap stopped: {error}; rough data: {rough_path}; checks: {check_path}")
        if isinstance(error, SystemExit):
            raise
        if headless_sim is not None:
            headless_sim.manifest["stop_reason"] = _bootstrap_stop_reason(error, checks)
        return _finalize(130 if isinstance(error, KeyboardInterrupt) else 2)


def _resolve_sweep_density(parser, args, collector_args):
    density_flags = ("--sweepPoints", "--sweep-points")
    if _arg_has_flag(collector_args, *density_flags):
        if args.sweep_points is not None or sum(_arg_has_flag([arg], *density_flags) for arg in collector_args) > 1:
            parser.error("Specify the sweep point count only once")
        try:
            args.sweep_points = int(_arg_value(collector_args, *density_flags))
        except (ValueError, TypeError):
            parser.error("Expected an integer sweep point count")
        collector_args[:] = _strip_cli_option(collector_args, density_flags)
    if args.sweep_points is not None and args.sweep_points < 1:
        parser.error("Sweep point count must be positive")
    if args.dense_sweeps and args.sweep_points is None:
        args.sweep_points = DENSE_POINTS


def _resolve_joint_options(parser, args, recording, machine_type, collector_args):
    if machine_type not in JOINT_MACHINES:
        parser.error(f"Joint calibration does not support {machine_type}; supported: {', '.join(JOINT_MACHINES)}")
    override = (
        _collector_has_base_radii_override(collector_args)
        or _arg_has_flag(collector_args, "--baseRadii", "--force-buildup-factor", "--forceBuildupFactor")
    )
    if override:
        parser.error("Joint calibration uses the current spool settings and cannot override M666")
    paired = args.matched_pairs or _arg_has_flag(collector_args, "--matched-pairs")
    if paired and machine_type != "hangprinter_5_pulley_reduced":
        parser.error("--matched-pairs is only supported on hangprinter_5_pulley_reduced")
    if _arg_has_flag(collector_args, "--sensor-force-profile", "--no-extra-sensors"):
        parser.error("Joint calibration manages sensor force profiles and extra sensors internally")

    recorded = recorded_joint_strategy(recording)
    if recording.exists() and not args.no_collect:
        parser.error("Joint calibration needs a fresh dataset path (or --no-collect to replay an existing recording)")
    if recorded:
        state = recorded_joint_options(recording)
        if args.use_noise_mean is None:
            args.use_noise_mean = state.get("use_noise_mean", True)
        if args.default_precision:
            args.stable_step_mm = state.get("precision_mm", args.stable_step_mm)
        if args.compliance_estimator is None or state.get("compliance_estimator") == "continued":
            args.compliance_estimator = state.get("compliance_estimator", "settled")
        if state.get("stiffness_provenance") == "intrinsic_known":
            args.known_rope_ea = True
    elif recording.exists():
        if not args.no_collect or not supports_joint_replay(recording, research_replay=args.research_replay, allow_buildup=True):
            parser.error("Joint calibration needs a fresh path or a profiled replay with recorded commands")

    args.joint_sweeps = True
    if args.use_noise_mean is None:
        args.use_noise_mean = True
    if args.compliance_estimator is None:
        args.compliance_estimator = "settled"
    if args.stable_step_mm <= 0:
        parser.error("--precision must be positive")
    if args.sweep_points is None:
        args.sweep_points = JOINT_POINTS
    if args.sweep_points < 3 and not args.no_collect:
        parser.error("Joint calibration needs at least three points per direction")
    if args.max_steps is None:
        args.max_steps = JOINT_ATTEMPTS
    if args.candidate_count is None:
        args.candidate_count = 7
    if args.min_fixed_delta_spacing_mm is None:
        args.min_fixed_delta_spacing_mm = 0.0
    if args.max_steps < MIN_PROFILED_PATHS and not recording.exists():
        parser.error("Joint calibration needs at least three profiled paths. Increase --max-steps.")
    if (any(v is not None and not np.isfinite(v) for v in (args.delta_min, args.delta_max))
            or (args.delta_min is not None and args.delta_max is not None and args.delta_min >= args.delta_max)):
        parser.error("The candidate range must be finite with --delta-min below --delta-max")


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_semi_auto_parser()
    parser.add_argument("--joint-sweeps", action="store_true", default=True,
                        help="Joint closure calibration (always enabled; kept for CLI compatibility).")
    parser.add_argument("--dense-sweeps", action="store_true",
                        help=f"Collect {DENSE_POINTS} positions per direction unless --sweep-points is given.")
    parser.add_argument("--extended-recording", "--recording", "--record", action="store_true",
                        help="Record simulated collection beside the dataset.")
    parser.add_argument("--extended-reference-ws", metavar="URL",
                        help="Record timestamped logs and collector events in an --extended-reference flight recorder.")
    parser.add_argument("--extended-reference", action="store_true",
                        help="Record headless physics and all autocal events in one RRD.")
    parser.add_argument("--recording-mode", choices=["none", "events", "sampled", "full"],
                        help="Headless evidence: events, sampled physics, full physics, or none.")
    parser.add_argument("--headless-sim", action="store_true",
                        help="Collect in the headless production simulator; implies --sim.")
    parser.add_argument("--compliance-bootstrap-sweeps", type=int, metavar="N",
                        help="Experiment only: probe during the first N profiled paths.")
    parser.add_argument("--compliance-probe-schedule", choices=("all", "adaptive"), default="all",
                        help="Probe on all paths ('all') or skip once stiffness evidence is sufficient ('adaptive').")
    parser.add_argument("--compliance-probe-placement", choices=["subsweep", "sweep-end"], default=None,
                        help="Where within a sweep to run compliance probes: subsweep or sweep-end.")
    parser.add_argument("--compliance-estimator", choices=("settled", "transient", "continued"),
                        help="Compliance probe stiffness estimator: settled (default), transient, or continued.")
    parser.add_argument("--known-rope-ea", action="store_true",
                        help="Declare that configured M666 S is independently known intrinsic rope EA.")
    args = parser.parse_args(argv)
    args.default_precision = args.precision is None
    if args.research_replay:
        args.no_collect = True
    try:
        args.stable_step_mm = resolve_precision_mm(args.precision)
    except ValueError as error:
        parser.error(str(error))

    if args.extended_recording:
        if args.no_collect or not (args.sim or args.headless_sim):
            parser.error("--extended-recording requires simulated collection (--sim or --headless-sim)")
        if args.headless_sim:
            args.extended_reference = True
    if args.recording_mode is not None:
        if not args.headless_sim or args.no_collect:
            parser.error("--recording-mode requires --headless-sim collection")
        if args.extended_reference or args.extended_reference_ws or extended_reference.enabled():
            parser.error("--recording-mode cannot be combined with extended-reference flags or AUTOCAL_REFERENCE_WS")
    if args.extended_reference_ws:
        os.environ["AUTOCAL_REFERENCE_WS"] = args.extended_reference_ws
    if args.extended_reference and not args.headless_sim:
        parser.error("--extended-reference requires --headless-sim; use --extended-reference-ws for browser collection")
    if args.extended_reference and args.no_collect and not extended_reference.enabled():
        parser.error("--extended-reference requires collection; use --extended-reference-ws to record offline fitting events")

    recording = args.dataset or Path("autocal/data/default_dataset.json")
    if args.no_collect and not recording.exists():
        parser.error("--no-collect needs an existing dataset; pass --dataset to one that exists")
    if args.machine_type is None:
        if not args.no_collect:
            parser.error("--machine-type is required for collection")
        try:
            args.machine_type = _require_machine_type(load_observations(recording), context=str(recording))
        except ValueError as error:
            parser.error(str(error))

    from autocal.headless_sim import HeadlessSimulation
    if args.headless_sim:
        if args.firmware != "rrf":
            parser.error("--headless-sim requires --firmware rrf")
        try:
            catalogued_machine(args.machine_type)
        except ValueError as error:
            parser.error(f"No headless scene/configuration for {args.machine_type}: {error}")
        args.sim = True
        if args.dataset is None:
            args.dataset = Path("autocal/data/default_dataset.json")

    if error := bootstrap_state_error(recording, research_replay=args.research_replay):
        parser.error(error)
    if args.dataset is not None and args.dataset.exists() and not args.no_collect:
        existing = load_observations(args.dataset)
        if error := (untraced_history_error(existing) or profile_policy_error(existing, allow_force_contrast=bool(args.force_contrast))):
            parser.error(error)

    machine_type = _normalize_machine_type(str(args.machine_type))
    collector_args = _clean_collector_args(args.collector_args)
    if _arg_has_flag(collector_args, "--joint-sweeps", "--dense-sweeps"):
        parser.error("Pass --joint-sweeps to Autocal, outside --collector-args")
    _resolve_sweep_density(parser, args, collector_args)
    _resolve_joint_options(parser, args, recording, machine_type, collector_args)

    if _arg_has_flag(collector_args, "--probe-estimated-anchors"):
        parser.error("Compliance probe geometry comes from Autocal's encoder bootstrap")
    if args.compliance_bootstrap_sweeps is not None:
        if args.compliance_probe_schedule != "all":
            parser.error("--compliance-bootstrap-sweeps cannot be combined with --compliance-probe-schedule adaptive")
        if args.compliance_bootstrap_sweeps < 1 or args.no_collect:
            parser.error("--compliance-bootstrap-sweeps requires live collection and a positive N")
        if recording.exists():
            parser.error("--compliance-bootstrap-sweeps requires a fresh dataset")
        if args.compliance_probe is False or _arg_has_flag(collector_args, "--no-compliance-probe"):
            parser.error("--compliance-bootstrap-sweeps requires compliance probes")
        if not (args.compliance_probe or _arg_has_flag(collector_args, "--compliance-probe")):
            parser.error("--compliance-bootstrap-sweeps requires --compliance-probe")

    if args.physics_substeps is not None and not _arg_has_flag(collector_args, "--physics-substeps"):
        collector_args.extend(["--physics-substeps", str(args.physics_substeps)])
    if args.open_loop_motors and "--open-loop-motors" not in collector_args:
        collector_args.append("--open-loop-motors")
    if args.servo_speedup is not None and not _arg_has_flag(collector_args, "--servo-speedup"):
        collector_args.extend(["--servo-speedup", args.servo_speedup])
    if args.matched_pairs and "--matched-pairs" not in collector_args:
        collector_args.append("--matched-pairs")
    if args.speedup is not None and not _arg_has_flag(collector_args, "--speedup"):
        s = str(int(args.speedup)) if float(args.speedup).is_integer() else str(args.speedup)
        collector_args.extend(["--speedup", s])
    if args.debug_sweep_actions and not _arg_has_flag(collector_args, "--debug-sweep-actions"):
        collector_args.append("--debug-sweep-actions")
    if args.compliance_probe is False and not _arg_has_flag(collector_args, "--no-compliance-probe", "--compliance-probe"):
        collector_args.append("--no-compliance-probe")
    elif args.compliance_probe is True and not _arg_has_flag(collector_args, "--no-compliance-probe", "--compliance-probe"):
        collector_args.extend(["--compliance-probe", "2,3,1"])
    if args.compliance_estimator == "continued" and "--redistribute-probe-forces" not in collector_args:
        collector_args.append("--redistribute-probe-forces")
    if args.compliance_probe_placement is not None and not _arg_has_flag(collector_args, "--compliance-probe-placement"):
        collector_args.extend(["--compliance-probe-placement", str(args.compliance_probe_placement)])
    if args.dataset is not None:
        args.dataset.parent.mkdir(parents=True, exist_ok=True)

    context = HeadlessSimulation(args, collector_args) if args.headless_sim and not args.no_collect else nullcontext()
    with ExitStack() as stack:
        if args.extended_recording and not args.headless_sim and not extended_reference.enabled():
            from autocal.browser_recording import browser_recording
            stack.enter_context(browser_recording(args.dataset))
        headless = stack.enter_context(context)
        if headless is not None:
            print(f"; headless simulator manifest: {headless.directory / 'manifest.json'}")
        result = _run_full_auto(args, machine_type, collector_args, headless)
        if headless is not None and result:
            headless.manifest["exit_code"] = result
        return result


def _run_full_auto(args, machine_type, collector_args, headless):
    return full_auto_loop(
        work_dataset=args.dataset,
        machine_type=str(machine_type),
        max_steps=int(args.max_steps),
        use_noise_mean=bool(args.use_noise_mean),
        residuals_csv=args.residuals_csv,
        generate_report=bool(args.report),
        force_contrast=bool(args.force_contrast),
        candidate_count=int(args.candidate_count),
        delta_min=args.delta_min,
        delta_max=args.delta_max,
        regularization=float(args.regularization),
        min_fixed_delta_spacing_mm=float(args.min_fixed_delta_spacing_mm),
        write_cfg=args.write_sweep_config,
        collector_args=collector_args,
        sim=bool(args.sim),
        keep_sim_alive=bool(args.keep_sim_alive),
        hp_sim_reset=bool(args.hp_sim_reset),
        sweep_points=args.sweep_points,
        full_auto_log=args.full_auto_log,
        stable_step_mm=float(args.stable_step_mm),
        verbose=bool(args.verbose),
        no_collect=bool(args.no_collect),
        research_replay=bool(args.research_replay),
        firmware=str(args.firmware),
        config=args.config,
        rrf_config=args.rrf_config,
        klipper_config=args.klipper_config,
        headless_sim=headless,
        stage_artifacts=args.stage_artifacts,
        compliance_bootstrap_sweeps=args.compliance_bootstrap_sweeps,
        compliance_probe_schedule=str(args.compliance_probe_schedule),
        compliance_estimator=str(args.compliance_estimator),
        stiffness_provenance=("intrinsic_known" if args.known_rope_ea else None),
    )


if __name__ == "__main__":
    raise SystemExit(main())
