from __future__ import annotations

import os
import queue
import shutil
import signal
import sys
import threading
import time
from contextlib import nullcontext, ExitStack
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from autocal.observations import load_observations
from autocal.sweep_strategy import DENSE_POINTS, JOINT_ATTEMPTS, JOINT_MACHINES, JOINT_POINTS, MIN_PROFILED_PATHS, JointBudgetExhausted
from autocal._autocal_common import *  # noqa: F401,F403
from autocal._autocal_common import (
    _enable_calibrated_flex, _gcode_reply_error, _known_ea_storage_command,
    _verify_applied_firmware_parameters,
)
from autocal.planning_pass import fit_for_planning, plan_ellipse_sweep
from autocal.compliance import assess_compliance_probe_sufficiency
from autocal.compliance_diagnostics import estimate_compliance_diagnostics
from autocal.equal_strain import (
    profile_policy_error,
    write_sensor_force_profile,
)
from autocal.rough_bootstrap import (
    MAX_EXTRA_ROUGH_SWEEPS, assess_rough_geometry, next_rough_sweep,
    bootstrap_state_error, recorded_joint_options, recorded_joint_strategy, recorded_validation_paths, supports_joint_replay, write_bootstrap_state,
)
from autocal.bootstrap_validation import bootstrap_path_errors
from autocal.history_selection import HISTORY_CONSENSUS_MAX_SPREAD_MM, evaluate_history_candidates, select_history_plan
from autocal.anchor_uncertainty import (
    coordinate_names,
    newest_trusted_index,
    plan_anchor_uncertainty_details,
    uncertainty_label,
)
from autocal import extended_reference
from autocal.fit_recovery import attempt_underconstrained_recovery, warm_start_seeds_from_plan
from autocal.stopping import STABLE_STEP_MM, StoppingPolicy, resolve_precision_mm
from autocal.stiffness_acceptance import CORRECTIVE_REFIT_FAILED
from autocal.dataset_roles import measurement_groups
from autocal.pose_observations import sheave_friction_per_line
from autocal.spool_replay import untraced_history_error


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
            # Read the worker's diagnostics before reporting its exit.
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
                _stop_process(process)
                process.wait()
                return
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            _stop_process(process)
            process.wait()
        finally:
            with process.stdout:
                for line in process.stdout:
                    self.log_line(line.rstrip("\n"))


LOG_COLUMN_HEADER = f"{'wall':>10}  {'sim':>10}  | message"


def _format_log_entry(msg: str, *, wall_s: float, sim_s: Optional[float]) -> str:
    """Timestamp columns first, so the messages line up and can be scanned down the file."""
    sim = "-" if sim_s is None else f"{sim_s:.2f}s"
    # Keep the message verbatim: log readers match markers such as "; selected run=".
    return f"{wall_s:9.2f}s  {sim:>10}  | {msg}"


def _collector_output_lines(stream, idle_s: float = 0.25):
    """Yield a collector's output line by line. A fragment that stops arriving, such as a
    prompt waiting for Enter, is yielded once the pipe has been idle for idle_s.

    A reader thread does the blocking reads, so this works on any platform and for any
    descriptor number; select.select() supports neither on all of them."""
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


def full_auto_loop(**kwargs) -> int:
    with ExitStack() as resources:
        return _full_auto_loop(resources, **kwargs)


def _checked_bootstrap_enabled(machine_type, equal_strain, find_radii, find_buildup):
    return (equal_strain and machine_type in JOINT_MACHINES
            and not (_spool_mode_enabled(find_radii) or _spool_mode_enabled(find_buildup)))


def _supports_joint_application(reply: str) -> bool:
    """Only choose joint automatically when the live line model supports writes."""
    if not reply or _gcode_reply_error(reply):
        raise ValueError(f"Cannot read M666 before calibration: {reply}")
    q = re.search(r"\bQ\s*(\S+)", reply)
    stiffness = re.search(r"\bS\s*(\S+)", reply)
    if not q or not stiffness:
        return False
    return float(q[1]) == 0 and 0 < float(stiffness[1]) < float("inf")


def _with_compliance_probe(args: Sequence[str], *, enabled: bool) -> List[str]:
    if enabled:
        return list(args)
    out: List[str] = []
    i = 0
    while i < len(args):
        token = str(args[i])
        if token == "--compliance-probe":
            i += 2
            continue
        if token.startswith("--compliance-probe=") or token == "--no-compliance-probe":
            i += 1
            continue
        out.append(args[i])
        i += 1
    out.append("--no-compliance-probe")
    return out


def _full_auto_loop(
    resources: ExitStack,
    *,
    work_dataset: Optional[Path],
    machine_type: str,
    max_steps: int,
    solve_restarts: int,
    solve_iterations: int,
    solve_optimizer: str,
    pointwise_residual_mode: str,
    pointwise_filtering: bool,
    pointwise_global_mad: bool,
    sweep_wise_filtering: bool,
    sweep_metric: str,
    use_noise_mean: bool,
    sigma_source: str,
    robust_debug: bool,
    residuals_csv: Optional[Path],
    generate_report: bool,
    find_radii: str,
    find_buildup_factor: str,
    base_radii: Optional[List[float]],
    buildup_factor: Optional[float],
    r0_bounds: Optional[Tuple[float, float]],
    b_bounds: Optional[Tuple[float, float]],
    r0_prior_sigma_mm: Optional[float],
    b_prior_sigma: Optional[float],
    spool_outer_iters: int,
    theta0_mode: str,
    line_width: float,
    sigma_floor_mm: Optional[float],
    candidate_count: int,
    delta_min: Optional[float],
    delta_max: Optional[float],
    regularization: float,
    min_fixed_delta_spacing_mm: float,
    write_cfg: Optional[Path],
    collector_args: Sequence[str],
    sim: bool,
    shape: str = "ellipse",
    keep_sim_alive: bool,
    hp_sim_reset: bool,
    sweep_points: Optional[int],
    output_with_explanations: bool,
    full_auto_runs: Optional[Sequence[str]],
    full_auto_log: Optional[Path],
    patience: int,
    stable_step_mm: float = STABLE_STEP_MM,
    verbose: bool,
    fit_home_offsets: bool = True,
    fit_force_ripple: bool = False,
    fit_stretch_varpro: bool = True,
    joint_sweeps: bool = False,
    auto_dense_settings: Optional[Tuple[int, Optional[int], int, float]] = None,
    joint_option_error: Optional[str] = None,
    fit: str = "point",
    equal_strain: bool = True,
    force_contrast: bool = False,
    filter_schedule: Optional[Sequence[Any]] = None,
    no_collect: bool = False,
    research_replay: bool = False,
    sparse_recovery: bool = False,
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
) -> int:
    no_collect = no_collect or research_replay
    if work_dataset is not None:
        dataset_path = Path(work_dataset)
    else:
        dataset_path = Path("autocal/data/default_dataset.json")
    if no_collect and not dataset_path.exists():
        print(f"; --no-collect needs an existing dataset; {dataset_path} does not exist", file=sys.stderr)
        return 2
    work_path = dataset_path
    fresh_calibration = not no_collect and not dataset_path.exists()
    applying_solution = False
    if error := bootstrap_state_error(dataset_path, research_replay=research_replay, migrate_legacy=not no_collect):
        print(f"; {error}")
        return 2
    if dataset_path.exists() and recorded_joint_strategy(dataset_path) and not joint_sweeps:
        print("; A joint calibration requires its own paired recording and strategy.")
        return 2
    if joint_sweeps and sweep_points is None:
        sweep_points = JOINT_POINTS
    if dataset_path.exists() and not no_collect:
        existing = load_observations(dataset_path)
        if error := (untraced_history_error(existing)
                     or profile_policy_error(existing, allow_force_contrast=force_contrast)):
            print(f"; {error}")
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

    def _log_event(payload: Dict[str, object]) -> None:
        sim_s = _sim_seconds()
        _append_jsonl(log_path, {
            **payload, "wall_s": round(time.monotonic() - run_started, 3),
            "sim_s": None if sim_s is None else round(sim_s, 3),
        })

    _log_line(f"command: {shlex.join(sys.argv)}")

    def _log_console(msg: str) -> None:
        line = _write_entry(msg)
        print(line if verbose else msg, file=console, flush=True)

    def _finalize(code: int) -> int:
        extended_reference.artifact(work_path)
        extended_reference.artifact(text_log_path)
        extended_reference.artifact(log_path)
        extended_reference.emit("run_complete", returncode=code)
        return code

    if extended_reference.enabled() and stage_artifacts is None:
        stage_artifacts = dataset_path.with_name(f"{dataset_path.stem}.stages")
    if stage_artifacts is not None:
        stage_artifacts = _unique_path(Path(stage_artifacts))
        stage_artifacts.mkdir(parents=True)
        _log_console(f"Writing stage artifacts to: {stage_artifacts}")

    def _log_context():
        sink = _LineSink(_log_line)
        stack = contextlib.ExitStack()
        stack.enter_context(redirect_stdout(sink))
        stack.enter_context(redirect_stderr(sink))
        stack.callback(sink.close)
        return stack

    def _emit_summary_and_send(
        best_plan: Dict[str, object],
        *,
        summary_meta: Optional[Dict[str, object]] = None,
    ) -> int:
        nonlocal applying_solution
        dataset_now = best_plan["dataset"] if joint_sweeps else load_observations(work_path)
        sweep_ids: List[str] = []
        sweeps_now = dataset_now.get("sweeps")
        if isinstance(sweeps_now, list):
            for sweep in sweeps_now:
                if isinstance(sweep, dict) and sweep.get("id"):
                    sweep_ids.append(str(sweep["id"]))
        m669 = _m669_from_plan(best_plan)
        m666 = _m666_from_plan(best_plan)
        m666_1 = _m666_1_from_plan(best_plan)
        measured_stiffness = best_plan.get("measured_stiffness")
        model = best_plan.get("physical_model")
        continued = (compliance_estimator == "continued" or best_plan.get("compliance_estimator") == "continued"
                     or getattr(model, "compliance_estimator", None) == "continued")
        recorded_m666 = (dataset_now.get("config") or {}).get("m666_before_data_collection")
        if (not no_collect and firmware == "rrf" and not continued and (recorded_m666 or m666 or m666_1)
                and not (summary_meta or {}).get("buildup_report_only")):
            try:
                reply = _calibration_gcode("M666")
                m666 = _enable_calibrated_flex(
                    m666, reply,
                    known_rope_ea=(stiffness_provenance == "intrinsic_known"
                                   or getattr(model, "stiffness_provenance", None) == "intrinsic_known"),
                    identified_compliance=m666_1 is not None,
                )
            except Exception as exc:
                _log_console(f"; could not check current flex mode: {exc}")
                return _finalize(1)
        anchors = best_plan.get("anchors")
        sheave_delta = float(getattr(best_plan.get("physical_model"), "sheave_friction_n", 0.0))
        # Firmware and transforms take D per axis (N per line); no target reads it yet.
        sheave_friction = (sheave_friction_per_line(best_plan.get("dataset", dataset_now), sheave_delta)
                           if sheave_delta > 0.0 else None)
        try:
            compliance = estimate_compliance_diagnostics(
                best_plan.get("dataset", dataset_now), anchors, best_plan.get("home_offsets_mm"),
                winding_anchors=getattr(best_plan.get("physical_model"), "winding_anchors", None),
            )
        except (ValueError, KeyError, TypeError, AttributeError, IndexError, np.linalg.LinAlgError) as error:
            _log_line(f"; compliance diagnostics unavailable: {error}")
            compliance = None
        anchor_str = ""
        if isinstance(anchors, np.ndarray):
            anchor_str = np.array2string(anchors, precision=2, separator=", ")
        elif anchors is not None:
            anchor_str = str(np.asarray(anchors))
        meta_for_summary = dict(summary_meta or {})
        uncertainty = _float_or_none(meta_for_summary.get("anchor_uncertainty_mm"))
        _log_event({
            "timestamp": datetime.now().isoformat(), "dataset": str(work_path),
            "event": "summary", "m669": m669, "m666": m666, "m666_1": m666_1,
            "measured_stiffness": measured_stiffness if isinstance(measured_stiffness, dict) else None,
            "sheave_friction": sheave_friction,
            "compliance_diagnostics": compliance,
            "anchors": np.asarray(anchors, dtype=float).tolist(),
            "fitted_anchors": np.asarray(best_plan["anchors"], dtype=float).tolist(),
            "selection": meta_for_summary,
        })
        _log_console("")
        _log_console("== Calibration summary ==")
        if joint_sweeps:
            _log_console(f"Maximum estimated shift when omitting one path: {meta_for_summary['max_shift_mm']:.2f} mm")
            _log_console(f"Effective extension scale: {meta_for_summary['effective_extension_scale']:.3f} "
                         "(fit only, no stiffness write)")
        else:
            _log_console(f"Anchor repeatability across sweeps: {uncertainty_label(uncertainty)}")
            _log_console(f"Anchor uncertainty (mm, lower is better): {_fmt_float(uncertainty)}")
        _log_console("These checks cannot detect a shared scale error. Accuracy depends on configured spool radii and gearing.")
        if joint_sweeps:
            _log_console(f"A 1% length scale error could shift a coordinate by about "
                         f"{meta_for_summary['one_percent_scale_mm']:.1f} mm.")
        single_unit = meta_for_summary.get("single_unit_coordinates") or []
        if single_unit:
            _log_line(f"; {', '.join(single_unit)} rest on a single sweep: the refit without it lost them, "
                      "so their spread comes from the other refits and that sweep is not cross-checked.")
        if m669:
            _log_console(f"Anchors (M669): {m669}")
        elif anchor_str:
            _log_console(f"Anchors: {anchor_str}")
        if m666:
            has_spool_params = any(tok.startswith(("R", "Q")) for tok in m666.split()[1:])
            label = "Spools (M666)" if has_spool_params else "Line model (M666)"
            _log_console(f"{label}: {m666}")
        if m666_1:
            _log_console(f"Structural compliance (M666.1): {m666_1}")
        if isinstance(measured_stiffness, dict):
            cfg_prov = str(measured_stiffness.get("configured_stiffness_provenance", "unverified"))
            if bool(measured_stiffness.get("export_m666_s", False)) and measured_stiffness.get("stiffness_n") is not None:
                s_val = float(measured_stiffness.get("intrinsic_rope_stiffness_n", measured_stiffness["stiffness_n"]))
                _log_console(
                    f"Intrinsic rope stiffness (M666 S): S{s_val:.1f} N "
                    f"(source={measured_stiffness.get('source', 'measured')}, "
                    f"provenance={measured_stiffness.get('stiffness_provenance', 'joint_identified')}, "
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
                    f"{label} (not exported to M666 S; {reason}, "
                    f"configured M666 S provenance={cfg_prov}): {value:.1f} N "
                    f"(source={measured_stiffness.get('source', 'measured')}, "
                    f"k={float(measured_stiffness.get('k_hat', 1.0)):.4f})"
                )
        if sheave_friction is not None:
            _log_console(f"Sheave friction (D per axis, N): D{':'.join(f'{d:.3f}' for d in sheave_friction)} "
                         f"(Delta={sheave_delta:.4f} N per wheel)")
        if compliance and compliance.get("system_identification"):
            sysid = compliance["system_identification"]
            atc = sysid.get("apparent_transient_compliance") or {}
            h_est = atc.get("apparent_transient_fraction")
            tau_est = atc.get("apparent_transient_tau_s")
            parts = []
            if sysid.get("elastic_stiffness_n") is not None:
                parts.append(f"EA_apparent_el={sysid['elastic_stiffness_n']:.1f} N")
            if h_est is not None:
                parts.append(f"apparent_transient_frac={h_est:.3f}")
            if tau_est is not None:
                parts.append(f"apparent_tau={tau_est:.2f} s")
            if parts:
                _log_console(f"Compliance transient diagnostics (unattributed): {', '.join(parts)}")
        elif compliance and compliance["unloading"]:
            _log_console(f"Unloading effective stiffness: {compliance['unloading']['stiffness_n']:.1f} N")
        if full_auto_runs:
            best_flags = str(meta_for_summary.get("flags", "")).strip()
            best_run = str(meta_for_summary.get("run_id", "")).strip()
            label = best_flags or best_run or "default"
            _log_console(f"Selected variant/flag setup: {label}")

        if joint_sweeps and meta_for_summary.get("buildup_report_only"):
            _log_console("; Joint calibration with nonzero spool buildup is report-only. No settings applied.")
            if headless_sim is not None:
                headless_sim.manifest["stop_reason"] = "joint-buildup-report-only"
            return _finalize(0)
        if continued:
            _log_console("; continued-loading calibration is report-only")
            return _finalize(0)
        if research_replay:
            _log_console("; research replay is report-only")
            return _finalize(0)
        skip_sim_send = bool(sim and no_collect and not server_explicit)
        if headless_sim is not None and not no_collect:
            applying_solution = True
            try:
                headless_sim.apply_parameters([m669, m666, m666_1])
            except Exception as exc:
                _log_console(f"; failed to apply parameters: {exc}")
                return _finalize(1)
            return _finalize(0)
        commands_to_send = [
            (name, cmd)
            for name, cmd in (("M669", m669), ("M666", m666), ("M666.1", m666_1))
            if isinstance(cmd, str) and cmd.strip()
        ]
        if commands_to_send:
            if skip_sim_send:
                _log_console("; --sim + --no-collect set; skipping M669/M666/M666.1 send.")
            elif firmware == "klipper":
                _log_console("; --firmware klipper set; skipping M669/M666/M666.1 send.")
            else:
                applying_solution = True
                for name, cmd in commands_to_send:
                    _log_console(f"Sending {cmd} to {rrf_server}")
                    try:
                        reply = provider.send_gcode(rrf_server, cmd)
                    except Exception as exc:
                        _log_console(f"; failed to send {name}: {exc}")
                        return _finalize(1)
                    reply = reply.strip()
                    if reply:
                        _log_line(f"; {name} reply: {reply}")
                    err = _gcode_reply_error(reply)
                    if err:
                        _log_console(f"; firmware rejected {name}: {err}")
                        return _finalize(1)
                readbacks: Dict[str, str] = {}
                for query in [name for name, _ in commands_to_send]:
                    try:
                        readbacks[query] = provider.send_gcode(rrf_server, query).strip()
                    except Exception as exc:
                        _log_console(f"; failed to verify {query} readback: {exc}")
                        return _finalize(1)
                try:
                    _verify_applied_firmware_parameters(
                        [cmd for _, cmd in commands_to_send],
                        m669_reply=readbacks.get("M669"),
                        m666_reply=readbacks.get("M666"),
                        m666_1_reply=readbacks.get("M666.1"),
                    )
                except Exception as exc:
                    _log_console(f"; firmware verification failed before M500: {exc}")
                    return _finalize(1)
                _log_console(f"Sending M500 to {rrf_server}")
                try:
                    save_reply = provider.send_gcode(rrf_server, "M500")
                except Exception as exc:
                    _log_console(f"; failed to send M500: {exc}")
                    return _finalize(1)
                save_reply = save_reply.strip()
                if save_reply:
                    _log_line(f"; M500 reply: {save_reply}")
                save_err = _gcode_reply_error(save_reply)
                if save_err:
                    _log_console(f"; M500 failed: {save_err}")
                    return _finalize(1)
        else:
            _log_console("Sending M669 skipped (no command available)")
        return _finalize(0)

    provider = get_firmware_provider(firmware)
    find_radii_mode = _normalize_spool_find_mode(find_radii)
    find_buildup_mode = _normalize_spool_find_mode(find_buildup_factor)

    _log_console(f"Writing additional info to log: {text_log_path}")
    if dataset_path.exists():
        with _log_context():
            machine_type = _require_machine_type(
                load_observations(dataset_path),
                expected=machine_type,
                context=str(dataset_path),
                mismatch="warn",
            )

    sim_config = _resolve_sim_config(
        machine_type=machine_type,
        find_radii_mode=find_radii_mode,
        find_buildup_mode=find_buildup_mode,
        firmware=firmware,
        config=config,
        rrf_config=rrf_config,
        klipper_config=klipper_config,
        layering=_arg_has_flag(collector_args, "--line-layering") or bool(buildup_factor),
    )

    extended_reference.artifact(REPO_ROOT / "RRF/run/vsd" / str(sim_config) if firmware == "rrf" else Path(sim_config))

    def _normalize_collector_args(argv: Sequence[str]) -> List[str]:
        normalized = list(argv)

        def _drop_flags_with_values(args: Sequence[str], *flags: str) -> List[str]:
            out: List[str] = []
            i = 0
            while i < len(args):
                arg = str(args[i])
                if arg in flags:
                    i += 2
                    continue
                if any(arg.startswith(flag + "=") for flag in flags):
                    i += 1
                    continue
                out.append(arg)
                i += 1
            return out

        normalized = _drop_flags_with_values(normalized, "--firmware")
        normalized.extend(["--firmware", str(firmware)])

        if firmware == "klipper" and sim_config is not None:
            normalized = _drop_flags_with_values(normalized, "--config")
            normalized.extend(["--config", str(sim_config)])

        return normalized

    user_no_spawn = _arg_has_flag(collector_args, "--no-spawn-rrf-simulator")
    collector_args_eff = _normalize_collector_args(collector_args)
    collector_args_eff = _apply_simulation_defaults(collector_args_eff, sim=sim)
    collector_args_eff, _ = _inject_spool_collection_args(
        collector_args_eff,
        find_radii_mode=find_radii_mode,
        find_buildup_mode=find_buildup_mode,
        base_radii=base_radii,
        buildup_factor=buildup_factor,
    )
    if compliance_estimator == "continued" and not no_collect:
        if (_collector_has_base_radii_override(collector_args_eff)
                or _arg_has_flag(collector_args_eff, "--force-buildup-factor", "--forceBuildupFactor")):
            _log_console(
                "; continued-loading collection requires the current spool settings. "
                "Remove the base-radii and buildup-factor overrides, which write M666 before measurement."
            )
            return _finalize(2)
    hp_sim_reset_eff = _effective_hp_sim_reset(
        sim=bool(sim),
        hp_sim_reset=bool(hp_sim_reset),
        find_radii_mode=find_radii_mode,
        find_buildup_mode=find_buildup_mode,
    )
    if bool(sim) and hp_sim_reset_eff and not bool(hp_sim_reset):
        _log_line("; auto-enabling --hp-sim-reset for spool search in simulation")
    collector_speedup = None
    raw_speedup = _arg_value(collector_args_eff, "--speedup")
    if raw_speedup is not None:
        try:
            parsed_speedup = float(raw_speedup)
        except (TypeError, ValueError):
            parsed_speedup = None
        if parsed_speedup is not None and np.isfinite(parsed_speedup) and parsed_speedup > 0:
            collector_speedup = float(parsed_speedup)
    reset_pending = bool(sim and hp_sim_reset_eff)
    rrf_server, server_explicit, port = _resolve_rrf_target(collector_args)
    if sim and not no_collect and not server_explicit and not user_no_spawn:
        target_port = port or DEFAULT_RRF_PORT
        _log_line(f"; starting {firmware} simulator at http://localhost:{target_port} (config: {sim_config})")
        sim_process = provider.start_simulator(
            target_port,
            sim_config=sim_config,
            speedup=collector_speedup,
        )
        if not keep_sim_alive:
            resources.callback(_stop_process, sim_process)
        provider.wait_for_ready(f"http://localhost:{target_port}")

    def _calibration_gcode(command: str) -> str:
        reply = (headless_sim.request("gcode", line=command)["result"].get("reply", "")
                 if headless_sim is not None else provider.send_gcode(rrf_server, command))
        if error := _gcode_reply_error(reply):
            raise RuntimeError(error)
        return reply

    # The configured machine may differ from the stock simulator config.
    # Decide once, before issuing any collection command or writing a marker.
    if auto_dense_settings is not None:
        try:
            reply = (headless_sim.manifest["firmware_initial"]["M666"] if headless_sim is not None
                     else provider.send_gcode(rrf_server, "M666"))
            joint_sweeps = _supports_joint_application(reply)
        except (OSError, RuntimeError, ValueError) as error:
            _log_console(f"; M666 preflight failed: {error}")
            return _finalize(2)
        if not joint_sweeps:
            max_steps, sweep_points, candidate_count, min_fixed_delta_spacing_mm = auto_dense_settings
            _log_console("; Using dense calibration. Automatic joint calibration requires M666 Q0 and positive S.")
        elif joint_option_error:
            _log_console(f"; {joint_option_error}")
            return _finalize(2)
        elif max_steps < MIN_PROFILED_PATHS:
            _log_console("; Joint calibration needs at least three profiled paths. Increase --max-steps.")
            return _finalize(2)
    if (fresh_calibration and firmware == "rrf" and stiffness_provenance == "intrinsic_known"
            and compliance_estimator != "continued"
            and not (_spool_mode_enabled(find_buildup_mode)
                     or _arg_has_flag(collector_args_eff, "--force-buildup-factor", "--forceBuildupFactor"))):
        try:
            command = _known_ea_storage_command(_calibration_gcode("M666"))
            if command:
                _calibration_gcode(command)
                _verify_applied_firmware_parameters([command], m666_reply=_calibration_gcode("M666"))
        except Exception as exc:
            _log_console(f"; could not enable strained storage before calibration: {exc}")
            return _finalize(2)
    max_steps = max(1, int(max_steps))
    if shape == "ellipse":
        _log_line("Sweep strategy: " + ("joint" if joint_sweeps else "dense"))

    if sweep_points is not None:
        collector_args_eff.extend(["--sweepPoints", str(sweep_points)])

    browser_collector = None
    if sim and not no_collect and not _arg_has_flag(collector_args_eff, "--no-ws"):
        if headless_sim is None and not _arg_has_flag(collector_args_eff, "--headless-url"):
            raw_ws_port = _arg_value(collector_args_eff, "--ws-port")
            try:
                ws_port = int(raw_ws_port) if raw_ws_port is not None else 8790
            except ValueError:
                ws_port = 0
            if ws_port > 0:
                _log_console(f"; --sim: collection waits for a browser connected to ws://localhost:{ws_port}")
                _log_console(
                    f";        open http://localhost:5173/hp-sim5/hp-sim-3d/"
                    f"?gcode_ws=ws://localhost:{ws_port} and keep the simulator page open"
                )
        if not _arg_has_flag(collector_args_eff, "--step-gcode", "--step-gcodes", "--interactive-gcode"):
            browser_collector = BrowserCollector(
                _log_line,
                on_spawn=(lambda p: headless_sim.track_process('collector', p)) if headless_sim is not None else None,
            )
            resources.callback(browser_collector.close)

    def _run_collection_command(cmd):
        extended_reference.emit("collection_start", command=cmd)
        for index, value in enumerate(cmd[:-1]):
            if value in ("--config", "--sweep-config", "--sweep-config-file"):
                extended_reference.artifact(cmd[index + 1])
        if browser_collector is not None:
            code = 1
            try:
                browser_collector.collect(cmd)
                code = 0
            except subprocess.CalledProcessError as error:
                code = error.returncode
                raise
            except (KeyboardInterrupt, SystemExit) as error:
                code = 130 if isinstance(error, KeyboardInterrupt) else error.code
                browser_collector.close()
                raise
            finally:
                extended_reference.emit("collection_exit", returncode=code)
                extended_reference.artifact(work_path)
            return
        # Plain collection stays in the terminal's foreground group so Ctrl-C reaches it directly, as before.
        owns_session = (headless_sim is not None or extended_reference.enabled()) and not os.environ.get('HP_SIM5_AUTOCAL_JOB')
        process = subprocess.Popen(
            cmd, stdin=None if headless_sim is None else subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            start_new_session=owns_session,
        )
        if headless_sim is not None:
            headless_sim.track_process('collector', process)
        try:
            for line in _collector_output_lines(process.stdout):
                _log_line(line)
            code = process.wait()
            extended_reference.emit("collection_exit", returncode=code)
            extended_reference.artifact(work_path)
            if code:
                raise subprocess.CalledProcessError(code, cmd)
        finally:
            _stop_process(process)

    ellipse_reference_fit = fit == "ellipse"
    if shape == "ellipsoid":
        from autocal.ellipsoid_autocal import run_ellipsoid_autocal
        owned = {"--output-file", "--output", "--out", "--machineType", "--machine-type", "--sweep-config-file",
                 "--sweep-config", "--fixed-targets", "--fixedTargets", "--max-travel-mm", "--sweepPoints",
                 "--sweep-points", "--completed-sweeps"}
        mesh_args = [arg for index, arg in enumerate(collector_args_eff)
                     if arg not in owned and (index == 0 or collector_args_eff[index - 1] not in owned)]
        if reset_pending and "--hp-sim-reset" not in mesh_args:
            mesh_args.append("--hp-sim-reset")

        def _collect_mesh(cmd):
            with _log_context():
                _run_collection_command(cmd)

        try:
            accepted = run_ellipsoid_autocal(
                dataset_path, machine_type=str(machine_type), collector_args=mesh_args,
                run_collection=_collect_mesh, log_line=_log_line, log_console=_log_console,
                append_log=lambda row: _append_jsonl(log_path, row), no_collect=bool(no_collect), use_noise_mean=bool(use_noise_mean),
                stable_step_mm=float(stable_step_mm), stop_file=_full_auto_stop_path(dataset_path),
                model=fit, fit_stretch_varpro=bool(fit_stretch_varpro))
        except (subprocess.CalledProcessError, KeyboardInterrupt) as error:
            _log_console(f"; ellipsoid autocal stopped: {error!r}; data so far: {dataset_path}")
            return _finalize(130 if isinstance(error, KeyboardInterrupt) else 2)
        if accepted is None:
            return _finalize(2)
        if headless_sim is not None:
            headless_sim.manifest["stop_reason"] = accepted["reason"]
        return _emit_summary_and_send(accepted["plan"], summary_meta=accepted["meta"])

    def _adaptive_compliance_probe(
        dataset: dict,
        anchors: Optional[np.ndarray],
        home_offsets_mm: Optional[Sequence[float]] = None,
        *,
        physical_model=None,
        context: str,
    ) -> Tuple[bool, Optional[Dict[str, object]]]:
        if compliance_probe_schedule != "adaptive" or _arg_has_flag(collector_args_eff, "--no-compliance-probe"):
            return True, None
        decision = assess_compliance_probe_sufficiency(
            dataset, anchors, home_offsets_mm, estimator=compliance_estimator,
            winding_anchors=getattr(physical_model, "winding_anchors", None),
        )
        est = decision.get("estimate")
        if decision["sufficient"] and isinstance(est, dict):
            _log_line(
                f"; compliance probe schedule (adaptive, {context}): skip "
                f"(sufficient; steps={est['num_steps']}, eff={est['effective_steps']:.1f}, "
                f"sensors={len(est['sensor_anchors'])}/{decision['required_sensors']}, "
                f"rel_k_std={decision['rel_k_std']:.4f}, EA={est['stiffness_n']:.1f} N)"
            )
        else:
            _log_line(f"; compliance probe schedule (adaptive, {context}): probe ({decision['reason']})")
        _log_event({
            "timestamp": datetime.now().isoformat(),
            "dataset": str(dataset_path),
            "event": "compliance_probe_decision",
            "context": context,
            "should_probe": bool(decision["should_probe"]),
            "reason": str(decision["reason"]),
            "rel_k_std": decision.get("rel_k_std"),
            "num_steps": est["num_steps"] if isinstance(est, dict) else 0,
            "sensor_anchors": est["sensor_anchors"] if isinstance(est, dict) else [],
        })
        return bool(decision["should_probe"]), decision

    def _probe_profile(previous, index):
        if (_arg_has_flag(collector_args_eff, "--no-compliance-probe") or
                not (_arg_has_flag(collector_args_eff, "--compliance-probe") or os.getenv("HP_SIM5_COMPLIANCE_PROBE"))):
            return False
        if compliance_bootstrap_sweeps is not None:
            return index <= compliance_bootstrap_sweeps
        return _adaptive_compliance_probe(
            previous, rough_anchors, physical_model=probe_model, context=f"bootstrap {index}",
        )[0]

    validation_bootstrap = None
    checked_probe_anchors = None
    checked_hp5_seed = None
    collected_bootstrap = not dataset_path.exists()

    def finish_joint(plan, checks):
        if residuals_csv or generate_report:
            from autocal.design import write_joint_diagnostics
            write_joint_diagnostics(plan["dataset"], checks, dataset_path, residuals_csv, generate_report)
        if not checks["accepted"] or _full_auto_stop_path(dataset_path).exists():
            reasons = ", ".join(checks.get("failed_checks", [])) or "stop requested"
            _log_console(f"; Joint calibration stopped without validation ({reasons}). No settings applied.")
            return _finalize(2)
        if headless_sim is not None:
            headless_sim.manifest["stop_reason"] = JOINT_VALIDATION_STOP_REASON
        return _emit_summary_and_send(plan, summary_meta=checks)

    if joint_sweeps and _full_auto_stop_path(dataset_path).exists():
        _log_console("; Stop requested. No settings applied.")
        return _finalize(2)
    if joint_sweeps and not collected_bootstrap:
        from autocal.design import joint_fit, profile_seed
        try:
            rough, _ = recorded_validation_paths(dataset_path, research_replay=research_replay)
            profiles = load_observations(dataset_path)
            if profiles["machine_type"] != machine_type:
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
    if collected_bootstrap:
        if no_collect:
            _log_console(f"; --no-collect set but {dataset_path} is missing; not collecting.")
            return _finalize(2)
        dataset_path.parent.mkdir(parents=True, exist_ok=True)
        checked_bootstrap = _checked_bootstrap_enabled(machine_type, equal_strain, find_radii_mode, find_buildup_mode)
        if checked_bootstrap:
            write_bootstrap_state(dataset_path, "collecting_rough")
        bootstrap_cfg = dataset_path.with_suffix(".bootstrap_cfg.txt")
        bootstrap_sweep_count = _write_bootstrap_sweep_config(
            bootstrap_cfg,
            machine_type=str(machine_type),
        )

        def _strip_conflicts(argv: Sequence[str]) -> List[str]:
            skip_with_value = {
                "--output-file",
                "--output",
                "--out",
                "--observability-file",
                "--obs-file",
                "--machineType",
                "--machine-type",
                "--sweepMethod",
                "--sweep-method",
                "--sweep-config-file",
                "--sweep-config",
                "--sweepFile",
                "--fixed-targets",
                "--fixedTargets",
                "--completed-sweeps",
                "--fixed-target",
                "--max-travel-mm",
                "--max-travel",
            }
            out: List[str] = []
            i = 0
            while i < len(argv):
                arg = str(argv[i])
                if arg in skip_with_value:
                    i += 2
                    continue
                out.append(arg)
                i += 1
            return out

        argv_eff = _strip_conflicts(list(collector_args_eff))
        if joint_sweeps:
            argv_eff.append("--joint-sweeps")
        if reset_pending and not _arg_has_flag(argv_eff, "--hp-sim-reset"):
            argv_eff.append("--hp-sim-reset")
        if "--return-to-origin" not in argv_eff and "--returnToOrigin" not in argv_eff:
            argv_eff.append("--return-to-origin")
        # Probe caps need a checked estimate. The initial sweeps collect that geometry.
        bootstrap_argv = _with_compliance_probe(argv_eff, enabled=False)

        cmd = [
            "node",
            "autocal/control/cli/collect_sweep_data.mjs",
            "--machineType",
            str(machine_type),
            "--sweep-config-file",
            str(bootstrap_cfg),
            "--output-file",
            str(dataset_path),
            *bootstrap_argv,
        ]
        _log_line(f"; bootstrapping dataset ({bootstrap_sweep_count} sweeps, auto size-tune):")
        _log_line(";   " + " ".join(cmd))
        try:
            with _log_context():
                _run_collection_command(cmd)
        except (subprocess.CalledProcessError, KeyboardInterrupt, SystemExit) as error:
            if checked_bootstrap:
                write_bootstrap_state(dataset_path, "failed", reason=str(error))
            if isinstance(error, SystemExit):
                raise
            _log_console(f"; bootstrap collection stopped: {error}; partial data retained")
            if headless_sim is not None:
                headless_sim.manifest["stop_reason"] = "bootstrap-interrupted" if isinstance(error, KeyboardInterrupt) else "bootstrap-collection-failed"
            return _finalize(130 if isinstance(error, KeyboardInterrupt) else 2)
        reset_pending = False
        _log_line(f"; bootstrap dataset written to {dataset_path}")

        if checked_bootstrap:
            rough = load_observations(dataset_path)
            checks = []
            rough_path = dataset_path.with_suffix(".rough_bootstrap.json")
            check_path = dataset_path.with_suffix(".rough_bootstrap_checks.json")
            # Tune once; every subsequent collection shares the encoder origin and forces.
            force_args, _, _ = _inject_force_args(rough, [arg for arg in argv_eff if arg != "--hp-sim-reset"])

            def _collect_bootstrap_sweep(cfg, tag, *, previous, profile=None, probe_anchors=None, allow_rejection=False):
                cfg_path = dataset_path.with_suffix(f".{tag}.cfg.txt")
                output_path = dataset_path.with_suffix(f".{tag}.json")
                _write_sweep_config_file(cfg_path, cfg)
                if joint_sweeps and write_cfg is not None and profile is not None:
                    _write_sweep_config_file(Path(write_cfg), cfg)
                cmd = _suggested_collect_command(
                    cfg_path, cfg, machine_type=machine_type, output_file=output_path,
                    completed_sweeps=sum(bool(s.get("data_points")) for s in previous["sweeps"]),
                    extra_args=_with_compliance_probe(force_args, enabled=probe_anchors is not None),
                )
                if profile is not None:
                    cmd.extend(["--sensor-force-profile", str(profile)])
                if probe_anchors is not None:
                    cmd.extend(["--probe-estimated-anchors", json.dumps(probe_anchors.tolist())])
                _log_line(";   " + " ".join(cmd))
                with _log_context():
                    _run_collection_command(cmd)
                result = load_observations(output_path)
                # Adaptive planning can choose another target after rejection. Bootstrap
                # requires a measurement for each requested configuration.
                sweeps = result.get("sweeps", [])
                if allow_rejection and not sweeps and result.get("acquisition_rejections"):
                    return result
                if len(sweeps) != 1 or not sweeps[0].get("data_points"):
                    raise ValueError(f"Missing required bootstrap measurement {tag}; evidence: {output_path}")
                return result

            try:
                for extra in range(MAX_EXTRA_ROUGH_SWEEPS + 1):
                    if joint_sweeps and _full_auto_stop_path(dataset_path).exists():
                        raise ValueError("Joint calibration interrupted during initial measurement")
                    write_bootstrap_state(dataset_path, "checking_rough", extra_sweeps=extra)
                    _write_json(rough_path, rough)
                    rough_fit, check = assess_rough_geometry(
                        rough, use_noise_mean=bool(use_noise_mean), joint=joint_sweeps,
                    )
                    checks.append(check)
                    check_path.write_text(json.dumps({"checks": checks}, indent=2) + "\n", encoding="utf-8")
                    _log_console(f"; rough bootstrap: {check}")
                    if check["ready"]:
                        break
                    if extra == MAX_EXTRA_ROUGH_SWEEPS:
                        raise ValueError(f"rough geometry is still unreliable after {len(rough['sweeps'])} sweeps")
                    cfg = next_rough_sweep(rough, rough_fit, joint=joint_sweeps)
                    added = _collect_bootstrap_sweep(cfg, f"rough_extra_{extra + 1}", previous=rough,
                                                     allow_rejection=joint_sweeps)
                    if joint_sweeps:
                        from autocal.design import check_joint_epoch
                        check_joint_epoch(rough, added)
                    rough = _merge_sweep_datasets(rough, added)
                    _write_json(dataset_path, rough)
                rough_anchors = rough_fit["anchors"]
                probe_model = rough_fit.get("physical_model")
                if joint_sweeps:
                    from autocal.design import collect_joint_paths
                    from autocal.pose_fit import PosePhysicalModel
                    probe_model = PosePhysicalModel(winding_anchors=tuple(map(tuple, rough_anchors)))
                    result = collect_joint_paths(
                        rough, rough_anchors, dataset_path, collect=_collect_bootstrap_sweep,
                        count=sweep_points, max_steps=max_steps, precision_mm=stable_step_mm,
                        use_noise_mean=use_noise_mean, stop_file=_full_auto_stop_path(dataset_path),
                        log=_log_event, announce=_log_console, probe_decision=_probe_profile,
                        compliance_estimator=compliance_estimator, stiffness_provenance=stiffness_provenance,
                        force_contrast=force_contrast, stage_artifacts=stage_artifacts,
                        planning_options=dict(candidate_count=candidate_count, delta_min=delta_min, delta_max=delta_max,
                                              min_fixed_delta_spacing_mm=min_fixed_delta_spacing_mm,
                                              regularization=regularization, use_noise_mean=use_noise_mean),
                    )
                    return finish_joint(*result)
                # Never mix rough constant-force observations with refined observations.
                # Each sweep has its own fixed targets and matching force table.
                refined = {**rough, "sweeps": []}
                for index, cfg in enumerate(dataset_sweep_configs(rough), start=1):
                    write_bootstrap_state(dataset_path, "remeasuring", sweep=index)
                    profile = dataset_path.with_suffix(f".bootstrap_force_{index}.json")
                    if not write_sensor_force_profile(profile, rough, rough_anchors, [cfg]):
                        raise ValueError("missing M666 W/N/Y/U or tuned forces for equal-strain bootstrap")
                    probe_this_sweep = _probe_profile(refined, index)
                    measured = _collect_bootstrap_sweep(
                        cfg, f"equal_strain_{index}", previous=refined, profile=profile,
                        probe_anchors=rough_anchors if probe_this_sweep else None,
                    )
                    refined = _merge_sweep_datasets(refined, measured)
                    _write_json(dataset_path.with_suffix(".refining_bootstrap.json"), refined)
                _write_json(dataset_path, refined)
                checked_probe_anchors = rough_anchors
                if machine_type in ("hangprinter_5", "hangprinter_5_pulley_reduced"):
                    checked_hp5_seed = rough_anchors
                write_bootstrap_state(dataset_path, "complete", checked_rough_path=rough_path)
                _normalize_dataset_point_roles(rough)
                validation_bootstrap = rough
            except (ValueError, np.linalg.LinAlgError, subprocess.CalledProcessError, KeyboardInterrupt, SystemExit) as error:
                write_bootstrap_state(dataset_path, "failed", reason=str(error))
                _log_console(f"; checked bootstrap stopped: {error}; rough data: {rough_path}; checks: {check_path}")
                if isinstance(error, SystemExit):
                    raise
                if headless_sim is not None:
                    if isinstance(error, KeyboardInterrupt):
                        headless_sim.manifest["stop_reason"] = "bootstrap-interrupted"
                    elif isinstance(error, JointBudgetExhausted):
                        headless_sim.manifest["stop_reason"] = "joint-budget-exhausted"
                    elif joint_sweeps and checks and checks[-1]["ready"]:
                        headless_sim.manifest["stop_reason"] = "joint-validation-failed"
                    else:
                        headless_sim.manifest["stop_reason"] = "unreliable-rough-bootstrap"
                return _finalize(130 if isinstance(error, KeyboardInterrupt) else 2)

    if compliance_bootstrap_sweeps is not None and not _arg_has_flag(collector_args_eff, "--no-compliance-probe"):
        collector_args_eff.append("--no-compliance-probe")
    replay_mode = False
    # Replay units: one sweep, or every record of one sphere mesh.
    replay_sweeps: List[List[dict]] = []
    replay_index = 0
    replay_work_path: Optional[Path] = None
    if dataset_path.exists():
        dataset_full = load_observations(dataset_path)
        sweeps_full = dataset_full.get("sweeps")
        units = ([[sweeps_full[index] for index in group] for group in measurement_groups(dataset_full)]
                 if isinstance(sweeps_full, list) else [])
        initial_count = 3
        if not collected_bootstrap:
            try:
                validation_bootstrap, initial_count = recorded_validation_paths(dataset_path, research_replay=research_replay)
            except (OSError, ValueError) as error:
                _log_console(f"; cannot verify recorded validation paths: {error}")
                return _finalize(2)
            if validation_bootstrap is not None:
                rough_fit, check = assess_rough_geometry(validation_bootstrap, use_noise_mean=bool(use_noise_mean))
                estimate = rough_fit["anchors"]
                if check["ready"]:
                    checked_probe_anchors = estimate
                if machine_type in ("hangprinter_5", "hangprinter_5_pulley_reduced"):
                    if not check["ready"]:
                        _log_console(f"; recorded rough geometry failed its restart check: {check}")
                        return _finalize(2)
                    checked_hp5_seed = estimate
                _normalize_dataset_point_roles(validation_bootstrap)
        if not collected_bootstrap and not no_collect and dataset_full != _load_json(dataset_path):
            raw_path = _unique_path(dataset_path.with_suffix(".original.json"))
            shutil.copyfile(dataset_path, raw_path)
            _log_line(f"; original recording retained at {raw_path}")
        if not collected_bootstrap and len(units) > initial_count:
            replay_mode = True
            replay_work_path = dataset_path.with_suffix(".replay_tmp.json")
            work_path = replay_work_path
            initial = [s for unit in units[:initial_count] for s in unit if isinstance(s, dict)]
            replay_sweeps = [[s for s in unit if isinstance(s, dict)] for unit in units[initial_count:]]
            dataset_work = dict(dataset_full)
            dataset_work["timestamp"] = datetime.now().isoformat()
            dataset_work["sweeps"] = initial
            # Recorded rejections happened at unknown later points of the original
            # run; replay plans without them rather than seeing the future.
            dataset_work.pop("acquisition_rejections", None)
            _renumber_sweeps(initial)
            _write_json(work_path, dataset_work)
            _log_line(
                f"; full-auto replay: starting from {initial_count} sweeps, "
                f"replaying {len(replay_sweeps)} additional sweeps"
            )
            _log_line(
                f"; full-auto replay: using {work_path} "
                f"(original {dataset_path} left untouched)"
            )

    runs = _build_full_auto_runs(full_auto_runs)
    stop_file = _full_auto_stop_path(dataset_path)
    _log_event(
        {
            "timestamp": datetime.now().isoformat(),
            "event": "start",
            "dataset": str(dataset_path),
            "runs": runs,
            "replay_mode": replay_mode,
            "replay_remaining": len(replay_sweeps),
            "compliance_probe_schedule": str(compliance_probe_schedule),
            "compliance_estimator": str(compliance_estimator),
        },
    )
    _log_line(f"; full-auto log: {log_path}")
    _log_console(
        f"; full-auto stop: press Ctrl-C to accept best-so-far, "
        f"or create {stop_file} to request stop (cross-platform)"
    )

    base_solver = {
        "solve_restarts": int(solve_restarts),
        "solve_iterations": int(solve_iterations),
        "solve_optimizer": str(solve_optimizer),
        "optimizer_mode": _normalize_optimizer_mode(os.environ.get("AUTOCAL_OPTIMIZER_MODE", "fast")),
        "pointwise_residual_mode": str(pointwise_residual_mode),
        "pointwise_filtering": bool(pointwise_filtering),
        "pointwise_global_mad": bool(pointwise_global_mad),
        "sweep_wise_filtering": bool(sweep_wise_filtering),
        "sweep_metric": str(sweep_metric),
        "use_noise_mean": bool(use_noise_mean),
        "sigma_source": str(sigma_source),
        "robust_debug": bool(robust_debug),
        "generate_report": bool(generate_report),
        "find_radii": str(find_radii_mode),
        "find_buildup_factor": str(find_buildup_mode),
        "base_radii": (None if base_radii is None else [float(v) for v in base_radii]),
        "buildup_factor": (None if buildup_factor is None else float(buildup_factor)),
        "r0_bounds": (None if r0_bounds is None else [float(r0_bounds[0]), float(r0_bounds[1])]),
        "b_bounds": (None if b_bounds is None else [float(b_bounds[0]), float(b_bounds[1])]),
        "r0_prior_sigma_mm": (
            None
            if r0_prior_sigma_mm is None
            else float(r0_prior_sigma_mm)
        ),
        "b_prior_sigma": (None if b_prior_sigma is None else float(b_prior_sigma)),
        "spool_outer_iters": int(spool_outer_iters),
        "theta0_mode": str(_normalize_theta0_mode(theta0_mode)),
        "filter_schedule": [
            str(v) for v in _parse_filter_schedule(filter_schedule, label="filter_schedule")
        ],
        "line_width": float(line_width),
        "sigma_floor_mm": (None if sigma_floor_mm is None else float(sigma_floor_mm)),
        "fit_home_offsets": bool(fit_home_offsets),
        "fit_force_ripple": bool(fit_force_ripple),
        "fit_stretch_varpro": bool(fit_stretch_varpro),
        "compliance_estimator": str(compliance_estimator),
        "ellipse_reference_fit": bool(ellipse_reference_fit),
    }

    history_candidates: List[Dict[str, object]] = []
    stopping = StoppingPolicy(patience=patience, stop_file=stop_file, stable_step_mm=float(stable_step_mm), machine_type=str(machine_type))
    stopping.announce(_log_console)
    has_variants = bool(full_auto_runs)

    spool_fit = _spool_mode_enabled(find_radii_mode) or _spool_mode_enabled(find_buildup_mode)

    def _heldout_candidate() -> Tuple[Optional[Dict[str, object]], Optional[Dict[str, object]]]:
        scored = evaluate_history_candidates(
            history_candidates, use_noise_mean=use_noise_mean,
            pointwise_residual_mode=pointwise_residual_mode, sigma_source=sigma_source, log_line=_log_line,
        )
        plan, meta, ranked = select_history_plan(scored)
        if not ranked:
            _log_console("; full-auto: all held-out predictions failed; stopping without applying calibration.")
            return None, None
        for _key, candidate, info in ranked[:5]:
            _log_line(f"; history_select: iter={candidate.get('iteration')} run={candidate.get('run_id')} "
                      f"anchor_comparison={_fmt_float(info.get('anchor_comparison_score'))} "
                      f"heldout_prediction={_fmt_float(info.get('prediction_score'))} "
                      f"heldout_sweeps={_fmt_float(info.get('prediction_sweeps'), fmt='.0f')}")
        members = meta["history_consensus_members"]
        _log_line(f"; history_select: consensus selected_iter={meta.get('iteration')} members={members} "
                  f"spread_mm={_fmt_float(meta['history_consensus_spread_mm'])} "
                  f"max_spread_mm={HISTORY_CONSENSUS_MAX_SPREAD_MM:g} "
                  f"applied={'consensus' if len(members) > 1 else 'best-ranked'}")
        return plan, meta

    def _newest_candidate(
        *, checkpoint: Optional[int] = None,
        fallback_plan: Optional[Dict[str, object]] = None,
        fallback_meta: Optional[Dict[str, object]] = None,
    ) -> Tuple[Optional[Dict[str, object]], Optional[Dict[str, object]]]:
        # Default to the newest usable fit. The stopping policy supplies a
        # complete earlier fit only when the independent paths corroborate it.
        if history_candidates and spool_fit:
            return _heldout_candidate()
        if history_candidates:
            index = newest_trusted_index([c.get("anchor_uncertainty_mm") for c in history_candidates])
            if index is None:
                _log_console("; full-auto: no fit has a usable anchor uncertainty.")
                return None, None
            if checkpoint is not None:
                chosen = history_candidates[checkpoint]
                _log_console(f"; bootstrap validation retained iteration {chosen['iteration']}.")
                return chosen["plan"], dict(chosen["summary_meta"])
            newest = history_candidates[index]
            if newest is not history_candidates[-1]:
                _log_console(f"; full-auto: newest fit failed or diverged (anchor uncertainty "
                             f"{_fmt_float(history_candidates[-1].get('anchor_uncertainty_mm'), suffix=' mm')}); "
                             f"applying iteration {newest['iteration']}.")
            return newest["plan"], dict(newest["summary_meta"])
        if fallback_plan is not None:
            return fallback_plan, dict(fallback_meta or {})
        return None, None

    def _accept_best(reason: str, *, checkpoint: Optional[int] = None) -> int:
        if headless_sim is not None:
            headless_sim.manifest["stop_reason"] = reason
        summary_plan, summary_meta = _newest_candidate(checkpoint=checkpoint)
        if summary_plan is None:
            _log_console(f"; full-auto: stop requested ({reason}) but no admissible fit available; stopping.")
            return _finalize(2)
        _log_console(f"; full-auto: stop requested ({reason}); applying the selected fit.")
        return _emit_summary_and_send(summary_plan, summary_meta=summary_meta)

    def _compute_run_metrics(plan: Dict[str, object]) -> Dict[str, object]:
        primary_cost = _plan_primary_cost(plan)
        max_std_mm, rel_std, cov_ok = _plan_covariance_summary(plan)
        warnings = list(_plan_data_quality_warnings(plan))
        noise_metrics = _plan_noise_metrics(plan)
        underconstrained_penalty = _plan_hits_underconstrained_penalty(plan, primary_cost)
        if underconstrained_penalty and "underconstrained_penalty" not in warnings:
            warnings.append("underconstrained_penalty")
        valid = bool(np.isfinite(primary_cost) and cov_ok)
        pose_fit_metrics: Dict[str, object] = {}
        pose_fit = plan.get("pose_fit")
        if isinstance(pose_fit, dict):
            pose_anchors = np.asarray(pose_fit["anchors"], dtype=float)
            pose_fit_metrics = {
                "pose_fit_anchors": pose_anchors.tolist(),
                "pose_fit_rms_mm": float(pose_fit["rms_mm"]),
                "pose_fit_max_diff_mm": float(np.max(np.abs(pose_anchors - np.asarray(plan["anchors"], dtype=float)))),
                "home_offsets_mm": np.asarray(plan["home_offsets_mm"], dtype=float).tolist(),
                "compliance_estimator": str(plan.get("compliance_estimator", compliance_estimator)),
                **(
                    {"measured_stiffness_n": float(plan["measured_stiffness"]["stiffness_n"])}
                    if isinstance(plan.get("measured_stiffness"), dict)
                    and plan["measured_stiffness"].get("stiffness_n") is not None
                    else {}
                ),
                **({"force_ripple": plan["force_ripple"]} if plan.get("force_ripple") is not None else {}),
            }
        return {
            **pose_fit_metrics,
            "primary_cost": primary_cost,
            "cost_noise_normalized": plan.get("cost_noise_normalized"),
            "chi2_red": noise_metrics.get("chi2_red") if isinstance(noise_metrics, dict) else None,
            "J": noise_metrics.get("J") if isinstance(noise_metrics, dict) else None,
            "info_rank": plan.get("info_rank"),
            "info_rank_deficient": plan.get("info_rank_deficient"),
            "max_std_mm": max_std_mm,
            "rel_std": rel_std,
            "covariance_ok": cov_ok,
            "underconstrained_penalty": underconstrained_penalty,
            "warnings": warnings,
            "valid": valid,
            "line_model_prefit": (
                (((plan.get("length_model") or {}).get("radii_fit") or {}).get("prefit"))
                if isinstance(plan, dict)
                else None
            ),
        }

    def _log_run_metrics(log_prefix: str, plan: Dict[str, object], metrics: Dict[str, object]) -> None:
        cost_raw = plan.get("cost_raw")
        cost_norm = plan.get("cost_noise_normalized", plan.get("cost"))
        _log_line(
            f"{log_prefix}: cost_raw={_fmt_float(cost_raw)} "
            f"cost_noise_normalized={_fmt_float(cost_norm)} J={_fmt_float(metrics.get('J'))} "
            f"chi2_red={_fmt_float(metrics.get('chi2_red'))}"
        )
        varpro = plan.get("stretch_varpro")
        if isinstance(varpro, dict):
            _log_line(
                f"{log_prefix}: stretch_varpro k_grav={_fmt_float(varpro.get('k_grav_hat'))} "
                f"k_sensor={_fmt_float(varpro.get('k_sensor_hat', varpro.get('k_hat')))} "
                f"alpha={_fmt_float(varpro.get('alpha_hat'))} "
                f"k_std={_fmt_float(varpro.get('k_joint_std'))} "
                f"ea_grav_std={_fmt_float(varpro.get('ea_grav_std'))} "
                f"ea_separated_for_config_g={bool(varpro.get('ea_separated_for_config_g'))} "
                f"blocks={','.join(varpro.get('active_blocks') or ())} "
                f"ripple={varpro.get('ripple_period')}"
            )

    def _execute_plan_run(
        *,
        run_id: str,
        run_flags: str,
        overrides: Dict[str, object],
        settings: Dict[str, object],
        collector_output: Path,
        log_prefix: str,
        path_tag: Optional[str] = None,
        dataset_path_override: Optional[Path] = None,
        initial_guess: Optional[np.ndarray] = None,
        initial_radii_mm: Optional[np.ndarray] = None,
        initial_buildup_factor: Optional[np.ndarray] = None,
    ) -> Dict[str, object]:
        _log_line(f"{log_prefix}: flags='{run_flags}'")

        cfg_run_id = str(path_tag or run_id)
        dataset_for_run = Path(dataset_path_override or work_path)
        cfg_path = _full_auto_cfg_path(dataset_for_run, cfg_run_id)
        residuals_csv_run = None
        if residuals_csv is not None:
            res_base = Path(residuals_csv)
            if len(runs) > 1 or path_tag is not None:
                residual_suffix = str(path_tag or run_id)
                residuals_csv_run = res_base.with_name(
                    f"{res_base.stem}.{residual_suffix}{res_base.suffix}"
                )
            else:
                residuals_csv_run = res_base

        planning_options = dict(
            candidate_count=int(candidate_count), delta_min=delta_min, delta_max=delta_max,
            regularization=float(regularization), min_fixed_delta_spacing_mm=float(min_fixed_delta_spacing_mm),
            write_cfg=cfg_path, collector_output=collector_output, collector_args=collector_args_eff,
            equal_strain=bool(equal_strain), force_contrast=bool(force_contrast),
        )
        with _log_context():
            plan = fit_for_planning(
                dataset_for_run, planning_options=planning_options,
                solve_restarts=int(settings["solve_restarts"]),
                solve_iterations=int(settings["solve_iterations"]),
                solve_optimizer=str(settings["solve_optimizer"]),
                pointwise_residual_mode=str(settings["pointwise_residual_mode"]),
                pointwise_filtering=bool(settings["pointwise_filtering"]),
                pointwise_global_mad=bool(settings["pointwise_global_mad"]),
                sweep_wise_filtering=bool(settings["sweep_wise_filtering"]),
                sweep_metric=str(settings["sweep_metric"]),
                use_noise_mean=bool(settings["use_noise_mean"]),
                sigma_source=str(settings["sigma_source"]),
                robust_debug=bool(settings["robust_debug"]),
                residuals_csv=residuals_csv_run,
                generate_report=bool(settings["generate_report"]),
                find_radii=str(settings.get("find_radii", "off")),
                find_buildup_factor=str(settings.get("find_buildup_factor", "off")),
                base_radii=(
                    [float(v) for v in settings["base_radii"]]
                    if isinstance(settings.get("base_radii"), list)
                    else None
                ),
                buildup_factor=(
                    float(settings["buildup_factor"])
                    if settings.get("buildup_factor") is not None
                    else None
                ),
                r0_bounds=settings.get("r0_bounds"),
                b_bounds=settings.get("b_bounds"),
                r0_prior_sigma_mm=(
                    float(settings["r0_prior_sigma_mm"])
                    if settings.get("r0_prior_sigma_mm") is not None
                    else None
                ),
                b_prior_sigma=(
                    float(settings["b_prior_sigma"])
                    if settings.get("b_prior_sigma") is not None
                    else None
                ),
                spool_outer_iters=int(settings.get("spool_outer_iters", 3)),
                theta0_mode=str(settings.get("theta0_mode", "zero")),
                filter_schedule=settings.get("filter_schedule"),
                line_width=float(settings.get("line_width", DEFAULT_LAYER_LINE_WIDTH_MM)),
                sigma_floor_mm=(
                    None
                    if settings.get("sigma_floor_mm") is None
                    else float(settings.get("sigma_floor_mm"))
                ),
                fit_home_offsets=bool(settings["fit_home_offsets"]),
                fit_force_ripple=bool(settings["fit_force_ripple"]),
                fit_stretch_varpro=bool(settings.get("fit_stretch_varpro", True)),
                compliance_estimator=str(settings.get("compliance_estimator", compliance_estimator)),
                stiffness_provenance=stiffness_provenance,
                ellipse_reference_fit=bool(settings["ellipse_reference_fit"]),
                fd_eps_mm=1.0,
                regularization=float(regularization),
                collector_args=collector_args_eff,
                stage_artifact=(
                    stage_artifacts / f"fit-{step:03d}-{cfg_run_id}.json"
                    if stage_artifacts is not None else None
                ),
                initial_guess=initial_guess,
                initial_radii_mm=initial_radii_mm,
                initial_buildup_factor=initial_buildup_factor,
            )

        metrics = _compute_run_metrics(plan)
        _log_run_metrics(log_prefix, plan, metrics)
        return {
            "id": run_id,
            "planning_options": planning_options,
            "flags": run_flags,
            "overrides": dict(overrides),
            "settings": dict(settings),
            "plan": plan,
            "metrics": metrics,
            "optimizer_runs": (plan.get("calibration") or {}).get("optimizer_runs", []),
        }

    rejected_probe_count = 0
    try:
        for step in range(1, max_steps + 1):
            if step + rejected_probe_count > max_steps:
                break
            if stopping.stop_requested():
                return _accept_best(f"stop-file {stop_file}")
            _log_console("")
            _log_console(f"== iteration {step}/{max_steps} - {work_path.name} ==")
            collector_output = work_path.with_name(f"{work_path.stem}.new_{step:03d}.json")
            run_results: List[Dict[str, object]] = []

            def _resolve_run_settings(
                run: Dict[str, object]
            ) -> Tuple[str, str, Dict[str, object], Dict[str, object]]:
                run_id = str(run.get("id", "run"))
                run_flags = str(run.get("flags", "")).strip()
                overrides = run.get("overrides") or {}
                if not isinstance(overrides, dict):
                    overrides = {}
                settings = dict(base_solver)
                settings.update(overrides)
                if (
                    str(base_solver["solve_optimizer"]) == "lbfgsb+trf-fallback"
                    and str(settings.get("solve_optimizer")) == "lbfgsb"
                ):
                    settings["solve_optimizer"] = "lbfgsb+trf-fallback"
                settings["optimizer_mode"] = _normalize_optimizer_mode(settings.get("optimizer_mode"))
                _apply_optimizer_mode_env(str(settings["optimizer_mode"]))
                if isinstance(settings.get("base_radii"), str):
                    settings["base_radii"] = _parse_csv_floats(str(settings["base_radii"]))
                settings["find_radii"] = _normalize_spool_find_mode(settings.get("find_radii"))
                settings["find_buildup_factor"] = _normalize_spool_find_mode(
                    settings.get("find_buildup_factor")
                )
                settings["theta0_mode"] = _normalize_theta0_mode(settings.get("theta0_mode"))

                raw_r0_bounds = settings.get("r0_bounds")
                if isinstance(raw_r0_bounds, str):
                    settings["r0_bounds"] = _parse_min_max_bounds(raw_r0_bounds, label="--r0-bounds")
                elif isinstance(raw_r0_bounds, (list, tuple)) and len(raw_r0_bounds) >= 2:
                    settings["r0_bounds"] = (float(raw_r0_bounds[0]), float(raw_r0_bounds[1]))
                else:
                    settings["r0_bounds"] = None

                raw_b_bounds = settings.get("b_bounds")
                if isinstance(raw_b_bounds, str):
                    settings["b_bounds"] = _parse_min_max_bounds(raw_b_bounds, label="--b-bounds")
                elif isinstance(raw_b_bounds, (list, tuple)) and len(raw_b_bounds) >= 2:
                    settings["b_bounds"] = (float(raw_b_bounds[0]), float(raw_b_bounds[1]))
                else:
                    settings["b_bounds"] = None

                if settings.get("r0_prior_sigma_mm") is not None:
                    settings["r0_prior_sigma_mm"] = float(settings["r0_prior_sigma_mm"])
                if settings.get("b_prior_sigma") is not None:
                    settings["b_prior_sigma"] = float(settings["b_prior_sigma"])
                settings["spool_outer_iters"] = int(settings.get("spool_outer_iters", 3))
                settings["filter_schedule"] = [
                    str(v)
                    for v in _parse_filter_schedule(
                        settings.get("filter_schedule"),
                        label="filter_schedule",
                    )
                ]
                settings["line_width"] = float(settings.get("line_width", DEFAULT_LAYER_LINE_WIDTH_MM))
                if not np.isfinite(settings["line_width"]) or settings["line_width"] < 0.0:
                    settings["line_width"] = float(DEFAULT_LAYER_LINE_WIDTH_MM)
                if settings.get("sigma_floor_mm") is not None:
                    settings["sigma_floor_mm"] = float(settings["sigma_floor_mm"])
                    if not np.isfinite(settings["sigma_floor_mm"]) or settings["sigma_floor_mm"] <= 0.0:
                        settings["sigma_floor_mm"] = None
                return run_id, run_flags, overrides, settings

            def _execute_run_variant(
                run: Dict[str, object],
                *,
                warm_seeds: Optional[Dict[str, np.ndarray]] = None,
            ) -> Dict[str, object]:
                run_id, run_flags, overrides, settings = _resolve_run_settings(run)
                if warm_seeds is None:
                    return _execute_plan_run(
                        run_id=run_id,
                        run_flags=run_flags,
                        overrides=overrides,
                        settings=settings,
                        collector_output=collector_output,
                        log_prefix=f"; full-auto run {run_id}",
                        initial_guess=checked_hp5_seed if step == 1 else None,
                    )
                warm_id = f"{run_id}.warm"
                return _execute_plan_run(
                    run_id=warm_id,
                    run_flags=run_flags,
                    overrides=overrides,
                    settings=settings,
                    collector_output=collector_output,
                    log_prefix=f"; full-auto run {warm_id}",
                    path_tag=warm_id,
                    initial_guess=warm_seeds.get("initial_guess"),
                    initial_radii_mm=warm_seeds.get("initial_radii_mm"),
                    initial_buildup_factor=warm_seeds.get("initial_buildup_factor"),
                )

            for run in runs:
                if stopping.stop_requested():
                    return _accept_best(f"stop-file {stop_file}")
                run_results.append(_execute_run_variant(run))

            # History-seeded refit: a cold multi-start occasionally lands on the
            # cost-cap sentinel, so keep a warm-started candidate in the pool.
            warm_source: Optional[Dict[str, object]] = None
            if history_candidates:
                candidate_plan = history_candidates[-1].get("plan")
                if isinstance(candidate_plan, dict):
                    warm_source = candidate_plan
            if warm_source is not None and not stopping.stop_requested():
                warm_seeds = warm_start_seeds_from_plan(warm_source)
                if warm_seeds.get("initial_guess") is not None:
                    run_results.append(_execute_run_variant(runs[0], warm_seeds=warm_seeds))

            valid_runs = [r for r in run_results if r["metrics"]["valid"]]
            if not valid_runs:
                _log_event(
                    {
                        "timestamp": datetime.now().isoformat(),
                        "event": "stop",
                        "iteration": step,
                        "dataset": str(dataset_path),
                        "reason": "no_valid_runs",
                        "runs": [
                            {
                                "id": r["id"],
                                "flags": r["flags"],
                                "metrics": r["metrics"],
                                "optimizer_runs": r["optimizer_runs"],
                            }
                            for r in run_results
                        ],
                    },
                )
                _log_console("; full-auto: no valid calibration runs (non-finite cost or covariance).")
                if history_candidates:
                    return _accept_best("no-valid-runs")
                return _finalize(2)

            def _sort_key(entry: Dict[str, object]) -> Tuple[float, float, str]:
                # Cold and warm starts of one run spec share an objective, so their
                # costs compare. --shotgun specs that change the sigma source or
                # filtering do not share one; main ranked those by cost as well.
                metrics = entry["metrics"]
                underconstrained = bool(metrics.get("underconstrained_penalty", False))
                cost = float(metrics.get("primary_cost", float("inf")))
                return (1.0 if underconstrained else 0.0), cost, str(entry.get("id", ""))

            selected = sorted(valid_runs, key=_sort_key)[0]
            recovery_info = None
            if bool(selected["metrics"].get("underconstrained_penalty", False)):
                recovered, recovery_info = attempt_underconstrained_recovery(
                    selected,
                    collector_output=collector_output,
                    work_path=work_path,
                    sparse_recovery=sparse_recovery,
                    execute_plan_run=_execute_plan_run,
                    log_console=_log_console,
                    log_line=_log_line,
                )
                if recovered is not None:
                    selected = recovered
            plan = selected["plan"]
            metrics = selected["metrics"]
            selected_id = str(selected.get("id", "run"))
            selected_flags = str(selected.get("flags", "")).strip()
            selected_cost = float(metrics.get("primary_cost", float("nan")))
            selected_underconstrained = bool(metrics.get("underconstrained_penalty", False))
            selected_max_std = metrics.get("max_std_mm")
            selected_rel_std = metrics.get("rel_std")
            selected_warnings = list(metrics.get("warnings") or [])
            history_admissible = (not selected_underconstrained) and np.isfinite(selected_cost)
            uncertainty_started = time.perf_counter()
            if history_admissible:
                uncertainty_details = plan_anchor_uncertainty_details(plan)
                selected_uncertainty = uncertainty_details["uncertainty_mm"]
                single_unit = uncertainty_details["single_unit_coordinates"]
                selected_uncertainty_scope = uncertainty_details["uncertainty_scope"]
            else:
                selected_uncertainty, single_unit, selected_uncertainty_scope = None, [], "inadmissible"
            uncertainty_seconds = time.perf_counter() - uncertainty_started
            selected_summary_meta = {
                "iteration": step,
                "run_id": selected_id,
                "flags": selected_flags,
                "anchor_uncertainty_mm": selected_uncertainty,
                "anchor_uncertainty_scope": selected_uncertainty_scope,
                "single_unit_coordinates": coordinate_names(single_unit, len(np.asarray(plan.get("anchors")))) if plan.get("anchors") is not None else [],
                "cost": selected_cost,
                "rel_std": selected_rel_std,
                "max_std_mm": selected_max_std,
            }
            path_errors = (bootstrap_path_errors(validation_bootstrap, plan)
                           if validation_bootstrap is not None and history_admissible and not spool_fit
                           and stopping.stable_step_mm > 0 else None)
            selected_summary_meta["bootstrap_path_errors_mm"] = path_errors
            m669 = _m669_from_plan(plan)
            m666 = _m666_from_plan(plan)
            anchors = plan.get("anchors")
            anchor_str = ""
            if isinstance(anchors, np.ndarray):
                anchor_str = np.array2string(anchors, precision=2, separator=", ")
            elif anchors is not None:
                anchor_str = str(np.asarray(anchors))

            if history_admissible:
                training_dataset = plan.get("dataset")
                training_sweeps = (
                    training_dataset.get("sweeps", [])
                    if isinstance(training_dataset, dict)
                    else []
                )
                history_candidates.append(
                    {
                        "plan": plan,
                        "iteration": step,
                        "run_id": selected_id,
                        "flags": selected_flags,
                        "anchor_uncertainty_mm": selected_uncertainty,
                        "anchor_uncertainty_scope": selected_uncertainty_scope,
                        "cost": selected_cost,
                        "rel_std": selected_rel_std,
                        "max_std_mm": selected_max_std,
                        "bootstrap_path_errors_mm": path_errors,
                        "training_sweep_ids": [
                            str(sweep.get("id", ""))
                            for sweep in training_sweeps
                            if isinstance(sweep, dict)
                        ],
                        "summary_meta": dict(selected_summary_meta),
                        "settings": dict(selected["settings"]),
                    }
                )
            stiffness = plan.get("measured_stiffness")
            stop = stopping.update(
                history_candidates, iteration=step, admissible=bool(history_admissible),
                underconstrained=selected_underconstrained, log_line=_log_line,
                refit_failed=isinstance(stiffness, dict) and bool(stiffness.get(CORRECTIVE_REFIT_FAILED)),
            )

            next_is_live = not no_collect and (not replay_mode or replay_index >= len(replay_sweeps))
            if write_cfg is not None or (next_is_live and stop.decision == "collect" and not stopping.stop_requested()):
                with _log_context():
                    planning_fit = plan
                    if next_is_live and replay_mode and dataset_full.get("acquisition_rejections"):
                        planning_fit = {**plan, "dataset": {**plan["dataset"],
                                        "acquisition_rejections": dataset_full["acquisition_rejections"]}}
                    plan = plan_ellipse_sweep(planning_fit, work_path, **selected["planning_options"])

            with _log_context():
                _print_ellipse_plan(
                    plan,
                    top_n=5,
                    print_command=True,
                    output_with_explanations=bool(output_with_explanations),
                )

            if write_cfg is not None and plan.get("best_cfg") is not None:
                try:
                    _write_sweep_config_file(Path(write_cfg), plan["best_cfg"])
                except Exception as exc:
                    _log_line(f"; full-auto warning: failed to write sweep config {write_cfg}: {exc}")

            summary_flags = f" flags='{selected_flags}'" if selected_flags else ""
            summary_rel = _fmt_float(selected_rel_std)
            summary_std = _fmt_float(selected_max_std, suffix="mm")
            summary_cost = _fmt_float(selected_cost)
            selected_summary_line = (
                f"; selected run={selected_id}{summary_flags} "
                f"anchor_uncertainty_mm={_fmt_float(selected_uncertainty)} cost={summary_cost} "
                f"rel_std={summary_rel} max_std={summary_std}"
            )
            _log_line(selected_summary_line)
            if verbose:
                if m669:
                    _log_console(f"Anchors (M669): {m669}")
                elif anchor_str:
                    _log_console(f"Anchors: {anchor_str}")
                if m666:
                    _log_console(f"; line_model_params (M666): {m666}")
            elif has_variants:
                _log_console(f"; selected run={selected_id}{summary_flags}")
            if not selected_underconstrained:
                if stop.rank is not None:
                    rank_label = "lowest" if stop.rank == 1 else _ordinal(stop.rank) + " lowest"
                    _log_console(f"Anchor uncertainty {_fmt_float(selected_uncertainty, suffix=' mm')}, "
                                 f"the {rank_label} so far.")
                if stop.history_improved:
                    _log_console("Patience reset.")
            if selected_underconstrained:
                _log_console("; selected run hit underconstrained sentinel; continuing to collect more sweeps.")

            if stop.checkpoint is not None:
                _log_console("; full-auto: two successive acquisitions predicted the rough bootstrap paths worse.")
            elif stop.decision == "accept" and stop.good_fit_hit:
                _log_console("; full-auto: stopping after two good HP5 fits "
                             "(range RMS <=0.05 mm, estimated anchor std <=1 mm, agreement <=2 mm).")
            elif stop.decision == "accept" and stop.stable_hit:
                _log_console(
                    "; full-auto: stopping; the estimate has stopped moving "
                    f"(last step {_fmt_float(stop.step_mm, suffix='mm')}, "
                    f"limit {_fmt_float(stopping.stable_step_mm, suffix='mm')})."
                )

            _log_event(
                {
                    "timestamp": datetime.now().isoformat(),
                    "iteration": step,
                    "dataset": str(dataset_path),
                    # Collection units: a sphere mesh counts once, like a sweep.
                    "num_sweeps": len(measurement_groups(plan.get("dataset") or {})),
                    "runs": [
                        {
                            "id": r["id"],
                            "flags": r["flags"],
                            "settings": r["settings"],
                            "metrics": r["metrics"],
                            "optimizer_runs": r["optimizer_runs"],
                        }
                        for r in run_results
                    ],
                    "selected_run": selected_id,
                    "decision": stop.decision,
                    "cost": selected_cost,
                    "anchor_uncertainty_mm": selected_uncertainty,
                    "anchor_uncertainty_scope": selected_uncertainty_scope,
                    "single_unit_coordinates": selected_summary_meta["single_unit_coordinates"],
                    "uncertainty_compute_seconds": uncertainty_seconds,
                    "uncertainty_rank": stop.rank,
                    "no_improve_count": stopping.no_improve,
                    "patience": stopping.patience,
                    "stable_hit": stop.stable_hit,
                    "good_fit_hit": stop.good_fit_hit,
                    "validation_iteration": history_candidates[stop.checkpoint]["iteration"] if stop.checkpoint is not None else None,
                    "anchor_step_mm": stop.step_mm,
                    "bootstrap_path_errors_mm": path_errors,
                    "stable_streak": stopping.stable_streak,
                    "warnings": selected_warnings,
                    "recovery": recovery_info,
                },
            )

            if stop.decision == "accept":
                if stopping.stop_requested():
                    return _accept_best("stop-file", checkpoint=stop.checkpoint)
                stop_reason = stop.reason
                if headless_sim is not None:
                    headless_sim.manifest["stop_reason"] = stop_reason
                summary_plan, summary_meta = _newest_candidate(checkpoint=stop.checkpoint)
                if summary_plan is None:
                    _log_console("; full-auto: no admissible fit available; stopping.")
                    return _finalize(2)
                return _emit_summary_and_send(
                    summary_plan,
                    summary_meta=summary_meta,
                )

            remaining = stopping.remaining

            if replay_mode:
                if replay_index >= len(replay_sweeps):
                    _log_console(
                        "; full-auto replay: no more sweeps to replay; switching to live collection."
                    )
                    _log_line(
                        "; full-auto replay: no more sweeps to replay; switching to live collection."
                    )
                    replay_mode = False
                    if work_path != dataset_path:
                        work_path = dataset_path

                if replay_mode:
                    _log_console("Replaying next sweep to try and beat it.")
                    _log_console(f"Still has patience for {remaining} more attempts.")
                    next_sweep = replay_sweeps[replay_index]
                    replay_index += 1
                    base_dataset = load_observations(work_path)
                    new_dataset = dict(base_dataset)
                    new_dataset["timestamp"] = datetime.now().isoformat()
                    new_dataset["sweeps"] = list(next_sweep)
                    new_dataset.pop("acquisition_rejections", None)
                    merged = _merge_sweep_datasets(base_dataset, new_dataset)
                    _write_json(work_path, merged)
                    sweeps = merged.get("sweeps", [])
                    count = len(sweeps) if isinstance(sweeps, list) else "?"
                    _log_line(
                        f"; replayed sweep {replay_index}/{len(replay_sweeps)} "
                        f"-> {work_path} sweeps={count}"
                    )
                    _log_console(f"Collected sweep nr {len(measurement_groups(merged))}")
                    continue

            if no_collect:
                _log_console("; --no-collect set; stopping before live collection.")
                summary_plan, summary_meta = _newest_candidate(
                    fallback_plan=plan if isinstance(plan, dict) else None,
                    fallback_meta=selected_summary_meta,
                )
                if summary_plan is None:
                    _log_console("; full-auto: no summary candidate available; stopping.")
                    return _finalize(2)
                return _emit_summary_and_send(summary_plan, summary_meta=summary_meta)

            while True:
                if stopping.stop_requested():
                    return _accept_best("stop-file")
                cmd = plan.get("collect_command")
                if not isinstance(cmd, list) or not cmd:
                    if plan.get("collection_error"):
                        _log_console("; " + str(plan["collection_error"]))
                        return _finalize(2)
                    if load_observations(work_path).get("acquisition_rejections"):
                        return _accept_best("workspace-exhausted")
                    _log_console("; No valid candidate to collect; stopping.")
                    return _finalize(2)

                if compliance_probe_schedule == "adaptive":
                    probe_this_sweep, _ = _adaptive_compliance_probe(
                        plan.get("dataset") or load_observations(work_path),
                        plan.get("anchors"),
                        plan.get("home_offsets_mm"),
                        physical_model=plan.get("physical_model"), context=f"iter {step}",
                    )
                    cmd = _with_compliance_probe(cmd, enabled=probe_this_sweep)
                if checked_probe_anchors is not None:
                    cmd = [*cmd, "--probe-estimated-anchors", json.dumps(checked_probe_anchors.tolist())]

                _log_console("Collecting new sweep to try and beat it.")
                _log_console(f"Still has patience for {remaining} more attempts.")
                _log_line(f"; collecting next sweep ({selected_id})")
                _log_line(f"; running: {' '.join(str(x) for x in cmd)}")
                try:
                    with _log_context():
                        _run_collection_command(cmd)
                except subprocess.CalledProcessError as error:
                    _log_console(f"; collection failed with exit {error.returncode}; stopping without applying calibration")
                    return _finalize(2)
                reset_pending = False

                base_dataset = load_observations(work_path)
                new_dataset = load_observations(collector_output)
                if plan.get("force_args_applied") and isinstance(plan.get("force_tuning"), dict):
                    cfg = new_dataset.get("config")
                    if isinstance(cfg, dict):
                        cfg["force_tuning"] = dict(plan["force_tuning"])
                        _write_json(collector_output, new_dataset)

                merged = _merge_sweep_datasets(base_dataset, new_dataset)
                _write_json(work_path, merged)
                if stopping.stop_requested():
                    return _accept_best("stop-file")
                if new_dataset.get("sweeps"):
                    _log_console(f"Collected sweep nr {len(measurement_groups(merged))}")
                    if collector_output != work_path:
                        collector_output.unlink(missing_ok=True)
                    break
                if not new_dataset.get("acquisition_rejections"):
                    _log_console("; Collector returned neither measurements nor boundary evidence; stopping")
                    return _finalize(2)
                rejected_probe_count += 1
                _log_console("; boundary probe rejected; retaining evidence and planning another sweep without refitting")
                if step + rejected_probe_count >= max_steps:
                    return _accept_best("max-steps")
                collector_output = _unique_path(work_path.with_name(f"{work_path.stem}.new_{step:03d}.json"))
                frozen = {**plan, "dataset": merged}
                options = {**selected["planning_options"], "collector_output": collector_output}
                plan = plan_ellipse_sweep(frozen, work_path, **options)
    except KeyboardInterrupt:
        if applying_solution:
            _log_console("; application interrupted; firmware outcome is unknown, stopping without retry")
            if headless_sim is not None:
                headless_sim.manifest["stop_reason"] = "apply-interrupted"
            return _finalize(130)
        return _accept_best("Ctrl-C")

    if headless_sim is not None:
        headless_sim.manifest["stop_reason"] = "max-steps"
    _log_console(f"; reached max steps; dataset={work_path}")
    summary_plan, summary_meta = _newest_candidate()
    if summary_plan is not None:
        return _emit_summary_and_send(summary_plan, summary_meta=summary_meta)
    return _finalize(0)


def _resolve_sweep_density(parser, args, collector_args):
    """Normalize collector spellings before choosing the estimator."""
    density_flags = ("--sweepPoints", "--sweep-points")
    if _arg_has_flag(collector_args, *density_flags):
        from autocal.planning_pass import _strip_cli_option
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


def _select_sweep_strategy(parser, args, recording, machine_type, spool_opts, collector_args, full_auto_runs):
    """Resolve explicit choices and check eligibility for automatic joint calibration.

    Fresh automatic runs also check M666 when firmware is ready. A failed
    joint validation cannot change the estimator.
    """
    recorded = recorded_joint_strategy(recording)
    override = (args.base_radii is not None or args.buildup_factor is not None
                or _collector_has_base_radii_override(collector_args)
                or _arg_has_flag(collector_args, "--baseRadii", "--force-buildup-factor", "--forceBuildupFactor"))
    paired = args.matched_pairs or _arg_has_flag(collector_args, "--matched-pairs")
    ellipse_settings = ("solve_restarts", "solve_iterations", "solve_optimizer", "trf_solver_fallback",
                      "pointwise_residual", "pointwise_filtering", "pointwise_global_mad",
                      "sweep_wise_filtering", "sweep_metric", "sigma_source", "sigma_floor_mm")
    args.joint_option_error = None
    if any(getattr(args, name) != parser.get_default(name) for name in ellipse_settings):
        args.joint_option_error = "Custom ellipse settings cannot change joint validation"
    compatible = (
        _checked_bootstrap_enabled(machine_type, args.equal_strain, spool_opts["find_radii"],
                                   spool_opts["find_buildup_factor"])
        and args.shape == "ellipse" and args.fit == "point" and args.fit_home_offsets
        and not (override or args.fit_force_ripple or full_auto_runs or args.project_zero_tension
                 or args.sparse_recovery)
        and args.stretch_varpro and args.stable_step_mm > 0
        and (not paired or machine_type == "hangprinter_5_pulley_reduced")
        and not _arg_has_flag(collector_args, "--sensor-force-profile", "--no-extra-sensors")
    )
    automatic = args.joint_sweeps is None and not recorded
    if recorded:
        args.joint_sweeps = True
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
        # Existing live sessions can still append to their original recording.
        # Read-only acquisition uses every bound path, regardless of density.
        replay = compatible and args.no_collect and supports_joint_replay(
            recording, research_replay=args.research_replay, allow_buildup=args.joint_sweeps,
        )
        if args.joint_sweeps and not replay:
            parser.error("--joint-sweeps needs a fresh path or a profiled replay with recorded commands")
        args.joint_sweeps = replay
    elif automatic:
        args.joint_sweeps = (compatible and args.firmware == "rrf"
                             and not _arg_has_flag(collector_args, "--line-layering"))
    # Preserve user overrides independently of the defaults for either procedure.
    dense = (20 if args.max_steps is None else args.max_steps, args.sweep_points,
             41 if args.candidate_count is None else args.candidate_count,
             20. if args.min_fixed_delta_spacing_mm is None else args.min_fixed_delta_spacing_mm)
    args.auto_dense_settings = dense if automatic and args.joint_sweeps and not recording.exists() else None
    if args.use_noise_mean is None:
        args.use_noise_mean = True
    if args.compliance_estimator is None:
        args.compliance_estimator = "settled"
    if args.joint_sweeps:
        if override:
            parser.error("--joint-sweeps uses the current spool settings and cannot override M666")
        # Automatic runs still need M666 to decide whether these settings apply.
        if args.joint_option_error and args.auto_dense_settings is None:
            parser.error(args.joint_option_error)
        if not compatible:
            parser.error("--joint-sweeps needs the standard Hangprinter anchor fit and positive precision")
        if args.sweep_points is None:
            args.sweep_points = JOINT_POINTS
        if args.sweep_points < 3 and not args.no_collect:
            parser.error("--joint-sweeps needs at least three points per direction")
        if args.max_steps is None:
            args.max_steps = JOINT_ATTEMPTS
        if args.candidate_count is None:
            args.candidate_count = 7
        if args.min_fixed_delta_spacing_mm is None:
            args.min_fixed_delta_spacing_mm = 0.
        if args.max_steps < MIN_PROFILED_PATHS and not recording.exists() and not automatic:
            parser.error("Joint calibration needs at least three profiled paths. Increase --max-steps.")
        if (any(v is not None and not np.isfinite(v) for v in [args.delta_min, args.delta_max])
                or (args.delta_min is not None and args.delta_max is not None and args.delta_min >= args.delta_max)):
            parser.error("The candidate range must be finite with --delta-min below --delta-max")
    else:
        args.max_steps, args.sweep_points, args.candidate_count, args.min_fixed_delta_spacing_mm = dense


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_semi_auto_parser()
    parser.set_defaults(max_steps=None, candidate_count=None, min_fixed_delta_spacing_mm=None, use_noise_mean=None)
    parser.add_argument("--joint-sweeps", action="store_true", default=None,
                          help="Require joint validation (default on standard RRF Hangprinters with Q0 and positive S). "
                               "Nonzero buildup is report-only.")
    parser.add_argument("--dense-sweeps", action="store_true",
                        help=f"Collect {DENSE_POINTS} positions per direction unless --sweep-points is given. "
                             "Keeps the same estimator and validation.")
    parser.add_argument("--extended-recording", "--recording", "--record", action="store_true",
                        help='Record simulated collection beside the dataset.')
    parser.add_argument("--extended-reference-ws", metavar="URL",
                        help="Record timestamped logs and collector events in an --extended-reference flight recorder")
    parser.add_argument("--extended-reference", action="store_true",
                        help="Record headless physics and all autocal events in one RRD; starts an owned recorder unless a WebSocket URL is supplied")
    parser.add_argument("--recording-mode", choices=['none', 'events', 'sampled', 'full'],
                        help='Headless evidence: events, sampled physics, full physics, or none.')
    parser.add_argument("--headless-sim", action="store_true",
                        help='Collect in the headless production simulator; implies --sim')
    parser.add_argument("--compliance-bootstrap-sweeps", type=int, metavar="N",
                        help="Experiment only: probe during the first N profiled bootstrap sweeps")
    parser.add_argument("--compliance-probe-schedule", choices=("all", "adaptive"), default="all",
                        help="When compliance probes are enabled, probe on all sweeps ('all') or skip once "
                             "stiffness evidence across sensors is sufficient ('adaptive').")
    parser.add_argument("--compliance-probe-placement", choices=["subsweep", "sweep-end"], default=None,
                        help="Where within a sweep to run compliance probes: subsweep (default) or sweep-end (avoid sub-sweep 2 hysteresis)")
    parser.add_argument("--compliance-estimator", choices=("settled", "transient", "continued"),
                        help="Compliance probe stiffness estimator: settled (default), transient decomposition, or continued loading after a preload (experimental bearing probe).")
    parser.add_argument("--known-rope-ea", action="store_true",
                        help="Declare that configured M666 S is independently known intrinsic rope EA. "
                             "Keeps M666 S, enables strained storage on supported constant-radius drums, "
                             "and allows probes to identify structural compliance (M666.1 C).")
    args = parser.parse_args(argv)
    args.default_precision = args.precision is None
    if args.research_replay:
        args.no_collect = True
    try:
        args.fit = resolve_fit(args.shape, args.fit)
    except ValueError as error:
        parser.error(str(error))
    if args.shape == "ellipsoid" and args.compliance_estimator == "continued":
        parser.error("--compliance-estimator continued requires --ellipse-shape")
    try:
        args.stable_step_mm = resolve_precision_mm(args.precision)
    except ValueError as error:
        parser.error(str(error))
    if args.project_zero_tension and not args.no_collect:
        parser.error("--project-zero-tension collection was retired; use equal-strain collection with home-offset fitting. Historical projected datasets can still be replayed with --no-collect.")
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
        os.environ['AUTOCAL_REFERENCE_WS'] = args.extended_reference_ws
    if args.extended_reference and not args.headless_sim:
        parser.error("--extended-reference requires --headless-sim; use --extended-reference-ws for browser collection")
    if args.extended_reference and args.no_collect and not extended_reference.enabled():
        parser.error("--extended-reference requires collection; use --extended-reference-ws to record offline fitting events")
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
    _apply_optimizer_mode_env(str(args.optimizer_mode))
    recording = args.dataset or Path("autocal/data/default_dataset.json")
    if error := bootstrap_state_error(recording, research_replay=args.research_replay):
        parser.error(error)
    if args.dataset is not None and args.dataset.exists() and not args.no_collect:
        existing = load_observations(args.dataset)
        if error := (untraced_history_error(existing)
                     or profile_policy_error(existing, allow_force_contrast=bool(args.force_contrast))):
            parser.error(error)
    spool_opts = _resolve_spool_cli_options(parser, args)
    machine_type = _normalize_machine_type(str(args.machine_type))
    full_auto_runs = list(args.full_auto_run or [])
    if bool(args.shotgun):
        try:
            full_auto_runs.extend(_load_shotgun_runs())
        except FileNotFoundError as exc:
            parser.error(str(exc))
    collector_args = _clean_collector_args(args.collector_args)
    if _arg_has_flag(collector_args, "--joint-sweeps", "--dense-sweeps"):
        parser.error("Pass --joint-sweeps to Autocal, outside --collector-args")
    _resolve_sweep_density(parser, args, collector_args)
    _select_sweep_strategy(parser, args, recording, machine_type, spool_opts, collector_args, full_auto_runs)
    if _arg_has_flag(collector_args, "--probe-estimated-anchors"):
        parser.error("Compliance probe geometry comes from Autocal's encoder bootstrap")
    if args.compliance_bootstrap_sweeps is not None:
        if args.compliance_probe_schedule != "all":
            parser.error("--compliance-bootstrap-sweeps cannot be combined with --compliance-probe-schedule adaptive")
        if (args.compliance_bootstrap_sweeps < 1 or args.no_collect or args.shape != "ellipse"
                or not _checked_bootstrap_enabled(machine_type, args.equal_strain, spool_opts["find_radii"],
                                                  spool_opts["find_buildup_factor"])):
            parser.error("--compliance-bootstrap-sweeps requires checked equal-strain bootstrap and a positive N")
        if (args.dataset or Path("autocal/data/default_dataset.json")).exists():
            parser.error("--compliance-bootstrap-sweeps requires a fresh dataset")
        if args.compliance_probe is False or _arg_has_flag(collector_args, "--no-compliance-probe"):
            parser.error("--compliance-bootstrap-sweeps requires compliance probes")
        if not (args.compliance_probe or _arg_has_flag(collector_args, "--compliance-probe")):
            parser.error("--compliance-bootstrap-sweeps requires --compliance-probe")
    if args.physics_substeps is not None and not _arg_has_flag(collector_args, "--physics-substeps"):
        collector_args.extend(["--physics-substeps", str(args.physics_substeps)])
    if args.open_loop_motors and "--open-loop-motors" not in collector_args:
        collector_args.append("--open-loop-motors")
    if args.matched_pairs and "--matched-pairs" not in collector_args:
        collector_args.append("--matched-pairs")
    if args.speedup is not None and not _arg_has_flag(collector_args, "--speedup"):
        speedup_arg = (
            str(int(args.speedup))
            if float(args.speedup).is_integer()
            else str(args.speedup)
        )
        collector_args.extend(["--speedup", speedup_arg])
    if bool(args.project_zero_tension) and not _arg_has_flag(
        collector_args, "--project-zero-tension", "--projectZeroTension"
    ):
        collector_args.append("--project-zero-tension")
    if bool(args.debug_sweep_actions) and not _arg_has_flag(collector_args, "--debug-sweep-actions"):
        collector_args.append("--debug-sweep-actions")
    if args.compliance_probe is False and not _arg_has_flag(
        collector_args, "--no-compliance-probe", "--compliance-probe"
    ):
        collector_args.append("--no-compliance-probe")
    elif args.compliance_probe is True and not _arg_has_flag(
        collector_args, "--no-compliance-probe", "--compliance-probe"
    ):
        collector_args.extend(["--compliance-probe", "2,3,1"])
    if args.compliance_estimator == "continued" and "--redistribute-probe-forces" not in collector_args:
        collector_args.append("--redistribute-probe-forces")
    if args.compliance_probe_placement is not None and not _arg_has_flag(
        collector_args, "--compliance-probe-placement"
    ):
        collector_args.extend(["--compliance-probe-placement", str(args.compliance_probe_placement)])
    if args.no_collect and not (args.dataset or Path("autocal/data/default_dataset.json")).exists():
        parser.error("--no-collect needs an existing dataset; pass --dataset to one that exists")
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
        result = _run_full_auto(args, spool_opts, machine_type, full_auto_runs, collector_args, headless)
        if headless is not None and result:
            headless.manifest["exit_code"] = result
        return result


def _run_full_auto(args, spool_opts, machine_type, full_auto_runs, collector_args, headless):
    solve_optimizer = str(args.solve_optimizer)
    if solve_optimizer == "lbfgsb" and bool(args.trf_solver_fallback):
        solve_optimizer = "lbfgsb+trf-fallback"
    return full_auto_loop(
        work_dataset=args.dataset,
        machine_type=str(machine_type),
        max_steps=int(args.max_steps),
        solve_restarts=int(args.solve_restarts),
        solve_iterations=int(args.solve_iterations),
        solve_optimizer=solve_optimizer,
        pointwise_residual_mode=str(args.pointwise_residual),
        pointwise_filtering=bool(args.pointwise_filtering),
        pointwise_global_mad=bool(args.pointwise_global_mad),
        sweep_wise_filtering=bool(args.sweep_wise_filtering),
        sweep_metric=str(args.sweep_metric),
        use_noise_mean=bool(args.use_noise_mean),
        sigma_source=str(args.sigma_source),
        robust_debug=bool(args.robust_debug),
        residuals_csv=args.residuals_csv,
        generate_report=bool(args.report),
        find_radii=str(spool_opts["find_radii"]),
        find_buildup_factor=str(spool_opts["find_buildup_factor"]),
        base_radii=_parse_csv_floats(args.base_radii),
        buildup_factor=args.buildup_factor,
        r0_bounds=spool_opts["r0_bounds"],
        b_bounds=spool_opts["b_bounds"],
        r0_prior_sigma_mm=spool_opts["r0_prior_sigma_mm"],
        b_prior_sigma=spool_opts["b_prior_sigma"],
        spool_outer_iters=int(spool_opts["spool_outer_iters"]),
        theta0_mode=str(spool_opts["theta0_mode"]),
        line_width=float(spool_opts["line_width"]),
        sigma_floor_mm=(None if spool_opts.get("sigma_floor_mm") is None else float(spool_opts["sigma_floor_mm"])),
        fit_home_offsets=bool(args.fit_home_offsets),
        fit_force_ripple=bool(args.fit_force_ripple),
        fit_stretch_varpro=bool(args.stretch_varpro),
        joint_sweeps=args.joint_sweeps,
        auto_dense_settings=args.auto_dense_settings,
        joint_option_error=args.joint_option_error,
        fit=args.fit,
        equal_strain=bool(args.equal_strain),
        force_contrast=bool(args.force_contrast),
        candidate_count=int(args.candidate_count),
        delta_min=args.delta_min,
        delta_max=args.delta_max,
        regularization=float(args.regularization),
        min_fixed_delta_spacing_mm=float(args.min_fixed_delta_spacing_mm),
        shape=str(args.shape),
        write_cfg=args.write_sweep_config,
        collector_args=collector_args,
        sim=bool(args.sim),
        keep_sim_alive=bool(args.keep_sim_alive),
        hp_sim_reset=bool(args.hp_sim_reset),
        sweep_points=args.sweep_points,
        output_with_explanations=bool(args.output_with_explanations),
        full_auto_runs=full_auto_runs,
        full_auto_log=args.full_auto_log,
        patience=int(args.patience),
        stable_step_mm=float(args.stable_step_mm),
        verbose=bool(args.verbose),
        filter_schedule=spool_opts.get("filter_schedule"),
        no_collect=bool(args.no_collect),
        research_replay=bool(args.research_replay),
        sparse_recovery=bool(args.sparse_recovery),
        firmware=str(args.firmware),
        config=args.config,
        rrf_config=args.rrf_config,
        klipper_config=args.klipper_config,
        headless_sim=headless,
        stage_artifacts=args.stage_artifacts,
        compliance_bootstrap_sweeps=args.compliance_bootstrap_sweeps,
        compliance_probe_schedule=str(args.compliance_probe_schedule),
        compliance_estimator=str(args.compliance_estimator),
        stiffness_provenance="intrinsic_known" if bool(args.known_rope_ea) else None,
    )


if __name__ == "__main__":
    def interrupt(signum, frame):
        raise SystemExit(128 + signum)

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    try:
        exit_code = main()
    except KeyboardInterrupt:
        print("; interrupted; completed measurements and partial-point journals retained", file=sys.stderr)
        exit_code = 130
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"; autocal failed: {exc}", file=sys.stderr)
        exit_code = 1
    raise SystemExit(exit_code)
