#!/usr/bin/env python3
"""Regression test runner for autocal/autocal.py full-auto runs."""
from __future__ import annotations

import argparse
import ast
import concurrent.futures
import json
import math
import os
import re
import shutil
import subprocess
import sys
import uuid
from dataclasses import dataclass, field
from itertools import zip_longest
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

Coord = Tuple[float, ...]
REFERENCE_LOG_PREFIX = "full_auto_reference_run_"
MONTH_NAME_TO_NUMBER = {
    name: idx
    for idx, names in enumerate(
        (
            ("jan", "january"), ("feb", "february"), ("mar", "march"), ("apr", "april"),
            ("may",), ("jun", "june"), ("jul", "july"), ("aug", "august"),
            ("sep", "sept", "september"), ("oct", "october"), ("nov", "november"), ("dec", "december"),
        ),
        start=1,
    )
    for name in names
}

SIM_2D_TRUE_ANCHORS: List[Coord] = [(0.0, -1900.0, 0.0), (1645.44826719, 950.0, 0.0), (-1645.44826719, 950.0, 0.0)]
SIM_2D_TRUE_RADII = [39.184] * 3
SIM_3D_TRUE_ANCHORS: List[Coord] = [(0.0, -1900.0, -280.0), (1645.45, 950.0, -280.0), (-1645.45, 950.0, -280.0), (0.0, 0.0, 1900.0)]
SIM_3D_TRUE_RADII = [39.1845] * 4
SIM_HP5_TRUE_ANCHORS: List[Coord] = [(0.0, -1900.0, -280.0), (1900.0, 0.0, -280.0), (0.0, 1900.0, -280.0), (-1900.0, 0.0, -280.0), (0.0, 0.0, 1900.0)]

BENCHMARK_MACHINES = (
    ("hangprinter_3", SIM_3D_TRUE_ANCHORS),
    ("hangprinter_4", SIM_3D_TRUE_ANCHORS),
    ("hangprinter_5", SIM_HP5_TRUE_ANCHORS),
    ("hangprinter_5_pulley_reduced", SIM_HP5_TRUE_ANCHORS),
)


@dataclass(frozen=True)
class DatasetSpec:
    name: str
    machine_type: str
    base_radii: str
    buildup_factor: str
    true_anchors: List[Coord]
    true_radii: List[float]
    find_radii: str
    extra_args: Tuple[str, ...] = ()
    reference_log_names: Tuple[str, ...] = field(default_factory=tuple)


_SLIDE_2D_NAMES = (
    "five_points_bigger_deltas", "flexible_lines_2000", "layered_manual_some_bad_points",
    "ten_points_bigger_deltas", "ten_points_w_buildup", "ten_points_w_buildup2",
)
_HP4_BUILDUP_NAMES = (
    "fifth_hp3_dataset", "seventh_hp3_dataset", "sixteenth_hp3_dataset_even_more_pressure",
    "nineteenth_hp3_dataset_even_more_pressure", "23_april_2026",
)
_BENCHMARK_PREFIXES = (
    "benchmark_923c2baa", "disturbed_benchmark_923c2baa",
    "noisy_0p05mm_benchmark_923c2baa", "noisy_0p2mm_benchmark_923c2baa", "noisy_0p5mm_benchmark_923c2baa",
    "mesh_benchmark_ac9000fe",
)

DATASETS: List[DatasetSpec] = [
    *(DatasetSpec(n, "slideprinter", "30.0", "0.636619", SIM_2D_TRUE_ANCHORS, SIM_2D_TRUE_RADII, "global") for n in _SLIDE_2D_NAMES),
    *(DatasetSpec(n, "hangprinter_4", "30", "0.636619", SIM_3D_TRUE_ANCHORS, SIM_3D_TRUE_RADII, "global", ("--verbose", "--r0-bounds", "39,40")) for n in _HP4_BUILDUP_NAMES),
    DatasetSpec("hp4_no_buildup_Oct_16_2026_4x_substepping", "hangprinter_4", "30", "0", SIM_3D_TRUE_ANCHORS, [30.0] * 4, "off"),
    *(
        DatasetSpec(f"{prefix}_{machine}", machine, "30", "0", anchors, [30.0] * len(anchors), "off")
        for prefix in _BENCHMARK_PREFIXES
        for machine, anchors in BENCHMARK_MACHINES
    ),
]


@dataclass
class Params:
    anchors: Optional[List[Coord]]
    radii: Optional[List[float]]
    fit_score_ui: Optional[float]


@dataclass
class Iteration:
    anchors: Optional[List[Coord]]
    radii: Optional[List[float]]
    fit_score_ui: Optional[float] = None
    rank_score: Optional[float] = None
    history_rank_score: Optional[float] = None
    anchors_line: Optional[str] = None
    radii_line: Optional[str] = None
    fit_score_line: Optional[str] = None
    rank_score_line: Optional[str] = None


@dataclass
class ParsedLog:
    summary: Optional[Params]
    iterations: List[Iteration]
    summary_block_lines: List[str]
    collection_sweeps: Optional[int] = None
    collection_points: Optional[int] = None


@dataclass
class DatasetRunResult:
    name: str
    ok: bool
    lines: List[str]
    generated_log: Optional[Path]
    reference_log: Optional[Path]
    true_err_total_delta: Optional[float] = None
    true_iter_mean_delta: Optional[float] = None
    true_gen_iter_std: Optional[float] = None
    true_gen_iter_count: int = 0
    ref_sweeps: Optional[int] = None
    gen_sweeps: Optional[int] = None
    ref_points: Optional[int] = None
    gen_points: Optional[int] = None


_NUM = r"[+-]?\d+(?:\.\d+)?(?:e[+-]?\d+)?"
_RE_LOGPATH = re.compile(r"Writing additional info to log:\s*(.+)\s*$")
_RE_ANCHORS = re.compile(r"Anchors:\s*(\[\[.*\]\])")
_RE_EFFECTIVE = re.compile(r"effective=\[([^\]]+)\]")
_RE_LEGACY_FIT_SCORE = re.compile(r"\bScore:\s*([0-9.+-eE]+)\b")
_RE_SELECTED_FIT_SCORE_UI = re.compile(r"\b(?:fit_score_ui|score_ui)=([0-9.+-eE]+)\b")
_RE_SELECTED_RANK_SCORE = re.compile(r"\b(?:rank_score|anchor_uncertainty_mm)=([0-9.+-eE]+)\b")
_RE_SELECTED_HISTORY_RANK_SCORE = re.compile(r"\b(?:history_rank_score|selection_rank)=([0-9.+-eE]+)\b")
_RE_REPLAY_START = re.compile(r"; full-auto replay: starting from (\d+) sweeps, replaying (\d+) additional sweeps")
_RE_REPLAYED_SWEEP_TOTAL = re.compile(r"; replayed sweep \d+/\d+ -> .*? sweeps=(\d+)\s*$")
_RE_COLLECTED_SWEEP = re.compile(r"Collected sweep nr (\d+)\b")
_RE_M669_PARTS = re.compile(rf"([A-Z])\s*((?:{_NUM})(?::{_NUM})+)", re.IGNORECASE)
_RE_M666_R = re.compile(rf"\bR\s*((?:{_NUM})(?::{_NUM})+)", re.IGNORECASE)
_RE_FIT_SCORE = re.compile(r"(?:Fit(?:/UI)? quality score|Anchor uncertainty).*?:\s*([0-9.+-eE]+)\s*$")
_RE_ANSI = re.compile(r"\x1b\[[0-9;]*m")


def _safe_float(x: str) -> Optional[float]:
    try:
        return float(x)
    except Exception:
        return None


def parse_generated_log_path(run_output: str) -> Optional[str]:
    for line in run_output.splitlines():
        if m := _RE_LOGPATH.search(line):
            return m.group(1).strip()
    return None


def parse_iterations(text: str) -> List[Iteration]:
    iters: List[Iteration] = []
    cur: dict = {}
    for line in text.splitlines():
        if "Anchors:" in line and (m := _RE_ANCHORS.search(line)):
            cur["anchors_line"] = line.strip()
            try:
                cur["anchors"] = [tuple(float(v) for v in a) for a in ast.literal_eval(m.group(1))]
            except Exception:
                cur["anchors"] = None
        if "effective=[" in line and (m := _RE_EFFECTIVE.search(line)):
            cur["radii_line"] = line.strip()
            try:
                cur["radii"] = [float(x) for x in ast.literal_eval("[" + m.group(1) + "]")]
            except Exception:
                cur["radii"] = None
        if "; selected run=" in line:
            if "anchors" not in cur and "radii" not in cur:
                continue
            m_fit, m_rank, m_hist = _RE_SELECTED_FIT_SCORE_UI.search(line), _RE_SELECTED_RANK_SCORE.search(line), _RE_SELECTED_HISTORY_RANK_SCORE.search(line)
            iters.append(Iteration(
                anchors=cur.get("anchors"), radii=cur.get("radii"),
                fit_score_ui=_safe_float(m_fit.group(1)) if m_fit else None,
                rank_score=_safe_float(m_rank.group(1)) if m_rank else None,
                history_rank_score=_safe_float(m_hist.group(1)) if m_hist else None,
                anchors_line=cur.get("anchors_line"), radii_line=cur.get("radii_line"),
                fit_score_line=line.strip() if m_fit else None,
                rank_score_line=line.strip() if (m_rank or m_hist) else None,
            ))
            cur = {}
        elif "Score:" in line and cur and (m := _RE_LEGACY_FIT_SCORE.search(line)):
            iters.append(Iteration(
                anchors=cur.get("anchors"), radii=cur.get("radii"),
                fit_score_ui=_safe_float(m.group(1)),
                anchors_line=cur.get("anchors_line"), radii_line=cur.get("radii_line"),
                fit_score_line=line.strip(),
            ))
            cur = {}
    return iters


def extract_summary_block_lines(text: str, max_lines: int = 40) -> List[str]:
    idx = text.rfind("== Calibration summary ==")
    return [] if idx == -1 else text[idx:].splitlines()[:max_lines]


def parse_summary(text: str, fixed_radii: Optional[List[float]] = None) -> Optional[Params]:
    lines = extract_summary_block_lines(text, max_lines=60)
    if not lines:
        return None
    fit_score: Optional[float] = None
    anchors: Optional[List[Coord]] = None
    radii: Optional[List[float]] = fixed_radii
    for line in lines:
        if ("quality score" in line or "Anchor uncertainty" in line) and (m := _RE_FIT_SCORE.search(line)):
            fit_score = _safe_float(m.group(1))
        if "Parameters (M669)" in line or "Anchors (M669)" in line:
            parsed = []
            for _, coords in _RE_M669_PARTS.findall(line):
                vals = [_safe_float(p) for p in coords.split(":")]
                if any(v is None for v in vals):
                    parsed = []
                    break
                parsed.append(tuple(float(v) for v in vals if v is not None))
            if parsed:
                anchors = parsed
        if ("Line model (M666)" in line or "Spools (M666)" in line) and (m := _RE_M666_R.search(line)):
            vals = [_safe_float(p) for p in m.group(1).split(":")]
            radii = None if any(v is None for v in vals) else [float(v) for v in vals if v is not None]
    return Params(anchors=anchors, radii=radii, fit_score_ui=fit_score) if (radii is not None and anchors is not None) else None


def parse_collection_sweep_count(text: str) -> Optional[int]:
    lines = text.splitlines()
    starts = [int(m.group(1)) for l in lines if (m := _RE_REPLAY_START.search(l))]
    replays = [int(m.group(1)) for l in lines if (m := _RE_REPLAYED_SWEEP_TOTAL.search(l))]
    if starts:
        return replays[-1] if replays else starts[-1]
    collected = [int(m.group(1)) for l in lines if (m := _RE_COLLECTED_SWEEP.search(l))]
    return max(collected) if collected else None


def parse_log_file(path: Path, fixed_radii: Optional[List[float]] = None) -> ParsedLog:
    text = path.read_text(errors="replace")
    iters = parse_iterations(text)
    if fixed_radii is not None:
        for it in iters:
            if it.radii is None:
                it.radii = list(fixed_radii)
    return ParsedLog(
        summary=parse_summary(text, fixed_radii),
        iterations=iters,
        summary_block_lines=extract_summary_block_lines(text),
        collection_sweeps=parse_collection_sweep_count(text),
    )


def count_dataset_points(dataset_path: Path, sweep_count: Optional[int]) -> Optional[int]:
    if sweep_count is None:
        return None
    try:
        sweeps = json.loads(dataset_path.read_text()).get("sweeps")
        if not isinstance(sweeps, list) or sweep_count > len(sweeps):
            return None
        if any(not isinstance(s, dict) or not isinstance(s.get("data_points"), list) for s in sweeps[:sweep_count]):
            return None
        return sum(len(s["data_points"]) for s in sweeps[:sweep_count])
    except (OSError, json.JSONDecodeError, TypeError, AttributeError):
        return None


def _anchors_compatible(a: List[Coord], b: List[Coord]) -> bool:
    return len(a) == len(b) and all(len(l) == len(r) for l, r in zip(a, b))


def anchor_distance(a: List[Coord], b: List[Coord]) -> float:
    return sum(math.dist(l, r) for l, r in zip(a, b))


def _anchor_distance_common_dims(a: List[Coord], b: List[Coord]) -> Optional[float]:
    if len(a) != len(b):
        return None
    total = 0.0
    for l, r in zip(a, b):
        dim = min(len(l), len(r))
        if dim == 0:
            return None
        total += math.dist(l[:dim], r[:dim])
    return total


def radius_distance(r: List[float], r2: List[float]) -> float:
    return (2.0 * math.pi) * sum(abs(x - y) for x, y in zip(r, r2))


def total_param_distance(a1: Optional[List[Coord]], r1: Optional[List[float]], a2: Optional[List[Coord]], r2: Optional[List[float]]) -> Optional[Tuple[float, float, float]]:
    if a1 is None or a2 is None or r1 is None or r2 is None or not _anchors_compatible(a1, a2) or len(r1) != len(r2):
        return None
    ad, rd = anchor_distance(a1, a2), radius_distance(r1, r2)
    return ad + rd, ad, rd


def error_to_true(anchors: Optional[List[Coord]], radii: Optional[List[float]], true_anchors: List[Coord], true_radii: List[float]) -> Optional[Tuple[float, float, float]]:
    if anchors is None or radii is None or len(anchors) != len(true_anchors) or len(radii) != len(true_radii):
        return None
    ad = _anchor_distance_common_dims(anchors, true_anchors)
    if ad is None:
        return None
    rd = radius_distance(radii, true_radii)
    return ad + rd, ad, rd


def compute_true_gen_iter_stats(iterations: List[Iteration], true_anchors: List[Coord], true_radii: List[float]) -> Tuple[Optional[float], Optional[float], int]:
    vals = [float(v[0]) for it in iterations if (v := error_to_true(it.anchors, it.radii, true_anchors, true_radii)) is not None and math.isfinite(v[0])]
    if not vals:
        return None, None, 0
    mean = sum(vals) / len(vals)
    return mean, math.sqrt(sum((x - mean) ** 2 for x in vals) / len(vals)) if len(vals) > 1 else 0.0, len(vals)


def compute_true_iter_mean_delta(ref_iters: List[Iteration], gen_iters: List[Iteration], true_anchors: List[Coord], true_radii: List[float]) -> Tuple[Optional[float], int]:
    deltas = []
    for r, g in zip_longest(ref_iters, gen_iters):
        if r is None or g is None:
            continue
        rt, gt = error_to_true(r.anchors, r.radii, true_anchors, true_radii), error_to_true(g.anchors, g.radii, true_anchors, true_radii)
        if rt and gt and math.isfinite(rt[0]) and math.isfinite(gt[0]):
            deltas.append(float(gt[0] - rt[0]))
    return (sum(deltas) / len(deltas), len(deltas)) if deltas else (None, 0)


def dir_label(delta: float, eps: float = 0.0) -> str:
    return "equal" if abs(delta) <= eps else ("better" if delta < 0 else "worse")


def use_color(mode: str) -> bool:
    if mode in ("always", "never"):
        return mode == "always"
    return os.environ.get("NO_COLOR") is None and bool(getattr(sys.stdout, "isatty", lambda: False)())


def _ansi(code: str, text: str, enabled: bool) -> str:
    return f"\033[{code}m{text}\033[0m" if enabled else text


def verdict_text(delta: Optional[float], enabled: bool) -> str:
    if delta is None:
        return "N/A"
    label = dir_label(delta)
    return _ansi({"better": "32", "worse": "31"}.get(label, "33"), label, enabled)


def tol_status_text(exact: bool, small: bool, tol_mm_total: float, enabled: bool) -> str:
    if exact:
        return _ansi("36", "exact", enabled)
    return _ansi("32", f"within {fmt(tol_mm_total)}mm", enabled) if small else _ansi("31", f"exceeds {fmt(tol_mm_total)}mm", enabled)


def _visible_len(text: str) -> int:
    return len(_RE_ANSI.sub("", text))


def _pad_cell(text: str, width: int) -> str:
    return text + (" " * max(0, width - _visible_len(text)))


def format_table(headers: List[str], rows: List[List[str]]) -> List[str]:
    widths = [max([len(h), *(_visible_len(r[i]) for r in rows)]) for i, h in enumerate(headers)]
    return [
        " | ".join(_pad_cell(h, widths[i]) for i, h in enumerate(headers)),
        "-+-".join("-" * w for w in widths),
        *(" | ".join(_pad_cell(r[i], widths[i]) for i in range(len(headers))) for r in rows),
    ]


def _flatten_cli_args(args: Sequence[object]) -> List[str]:
    return [str(item) for a in args for item in (a if isinstance(a, (list, tuple)) else (a,))]


def run_autocal(repo_root: Path, dataset_path: Path, dataset_spec: DatasetSpec, full_auto_log: Optional[Path] = None, sparse_recovery: bool = False) -> Tuple[int, str]:
    cmd = [
        sys.executable, "-m", "autocal.autocal", "--sim", "--machine-type", dataset_spec.machine_type,
        "--dataset", str(dataset_path), "--find-radii", dataset_spec.find_radii,
        "--base-radii", dataset_spec.base_radii, "--buildup-factor", dataset_spec.buildup_factor, "--no-collect",
        *(("--sparse-recovery",) if sparse_recovery else ()), *_flatten_cli_args(dataset_spec.extra_args),
        *(("--full-auto-log", str(full_auto_log)) if full_auto_log is not None else ()),
    ]
    env = {**os.environ}
    for k, v in (("PYTHONHASHSEED", "0"), ("OMP_NUM_THREADS", "1"), ("OPENBLAS_NUM_THREADS", "1"), ("MKL_NUM_THREADS", "1"), ("NUMEXPR_NUM_THREADS", "1")):
        env.setdefault(k, v)
    proc = subprocess.run(cmd, cwd=str(repo_root), env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return proc.returncode, proc.stdout


def fmt(x: Optional[float], nd: int = 3) -> str:
    return "N/A" if x is None else (f"{x:.3e}" if abs(x) >= 1e6 else f"{x:.{nd}f}")


def compute_final_score(total_error_sum: float, mean_delta_sum: float) -> float:
    return total_error_sum + mean_delta_sum


def iteration_effective_rank_score(it: Iteration) -> Optional[float]:
    return it.history_rank_score if it.history_rank_score is not None else it.rank_score


def iteration_effective_rank_kind(it: Iteration) -> Optional[str]:
    return "history_rank" if it.history_rank_score is not None else ("rank_score" if it.rank_score is not None else None)


def history_ranking_audit(iterations: List[Iteration], spec: DatasetSpec) -> str:
    rows = [
        (idx, rank, err, iteration_effective_rank_kind(it))
        for idx, it in enumerate(iterations, start=1)
        if (err := error_to_true(it.anchors, it.radii, spec.true_anchors, spec.true_radii)) is not None
        and (rank := iteration_effective_rank_score(it)) is not None
        and math.isfinite(err[0]) and math.isfinite(rank)
    ]
    if not rows:
        return "HISTORY_AUDIT: unavailable (missing rank or ground-truth parameters)"
    if len({r[3] for r in rows}) > 1:
        return "HISTORY_AUDIT: unavailable (mixed history/raw rank scales)"
    mismatches = sum(r[0] == l[0] + 1 and (r[1] - l[1]) * (r[2][0] - l[2][0]) < 0 for l, r in zip(rows, rows[1:]))
    selected, best = min(rows, key=lambda r: r[1]), min(rows, key=lambda r: r[2][0])
    return (
        f"HISTORY_AUDIT: adjacent_rank_true_mismatches={mismatches} score_selected_iter={selected[0]} "
        f"physical_best_iter={best[0]} selected_anchor_error_sum_mm={fmt(selected[2][1])} "
        f"selected_radius_error_sum_mm={fmt(selected[2][2] / (2 * math.pi))} "
        f"selection_regret_mm={fmt(selected[2][0] - best[2][0])} (diagnostic)"
    )


def _saved_or_extra(ref_count: int, gen_count: int) -> str:
    delta = ref_count - gen_count
    return f"saved={delta}" if delta >= 0 else f"extra={-delta}"


def report_dataset(
    name: str, ref: ParsedLog, gen: ParsedLog, dataset_spec: DatasetSpec,
    tol_mm_total: float, fail_on_score_mismatch: bool, color: bool = False,
) -> Tuple[bool, List[str], Optional[float]]:
    lines = [f"\n========= {name} =========", history_ranking_audit(gen.iterations, dataset_spec)]
    ok, true_err_total_delta = True, None
    true_iter_mean_delta, _ = compute_true_iter_mean_delta(ref.iterations, gen.iterations, dataset_spec.true_anchors, dataset_spec.true_radii)
    _, true_gen_iter_std, true_gen_iter_count = compute_true_gen_iter_stats(gen.iterations, dataset_spec.true_anchors, dataset_spec.true_radii)

    for tag, parsed in (("REF", ref), ("GEN", gen)):
        if parsed.summary is None:
            lines.append(f"{tag}: ERROR: could not parse calibration summary")
            ok = False

    if ref.summary and gen.summary:
        exact = False
        delta = total_param_distance(gen.summary.anchors, gen.summary.radii, ref.summary.anchors, ref.summary.radii)
        fit_delta = (gen.summary.fit_score_ui - ref.summary.fit_score_ui) if (gen.summary.fit_score_ui is not None and ref.summary.fit_score_ui is not None) else None
        ref_true = error_to_true(ref.summary.anchors, ref.summary.radii, dataset_spec.true_anchors, dataset_spec.true_radii)
        gen_true = error_to_true(gen.summary.anchors, gen.summary.radii, dataset_spec.true_anchors, dataset_spec.true_radii)
        if delta is None:
            lines.append("SUMMARY: ERROR: missing params in summary parse")
            ok = False
        else:
            total_d, ad, rd = delta
            exact, small = (total_d == 0.0 and fit_delta in (None, 0.0)), (total_d < tol_mm_total)
            rows = [
                ["param_total", "-", "-", fmt(total_d), tol_status_text(exact, small, tol_mm_total, color)],
                ["param_anchors", "-", "-", fmt(ad), "-"],
                ["param_R*2π", "-", "-", fmt(rd), "-"],
                ["fit_score_ui", fmt(ref.summary.fit_score_ui), fmt(gen.summary.fit_score_ui), "N/A" if fit_delta is None else fmt(fit_delta), "optional" if fit_delta is None else verdict_text(fit_delta, color)],
            ]
            if ref_true and gen_true:
                true_err_total_delta = float(gen_true[0] - ref_true[0])
                rows.extend([
                    ["true_err_total", fmt(ref_true[0]), fmt(gen_true[0]), fmt(true_err_total_delta), verdict_text(true_err_total_delta, color)],
                    ["true_err_anchors", fmt(ref_true[1]), fmt(gen_true[1]), fmt(gen_true[1] - ref_true[1]), "-"],
                    ["true_err_R*2π", fmt(ref_true[2]), fmt(gen_true[2]), fmt(gen_true[2] - ref_true[2]), "-"],
                ])
                lines.append(
                    f"RUN_TRACKER: true_err_total delta(gen-ref)={fmt(true_err_total_delta)} [{dir_label(true_err_total_delta)}], "
                    f"true_iter_mean_delta={fmt(true_iter_mean_delta)} [{dir_label(true_iter_mean_delta) if true_iter_mean_delta is not None else 'N/A'}], "
                    f"true_gen_iter_std={fmt(true_gen_iter_std)} (n={true_gen_iter_count})"
                )
            lines.append("Calibration summary:")
            lines.extend("  " + l for l in format_table(["metric", "ref", "gen", "delta(gen-ref)", "verdict"], rows))
            if exact:
                lines.append("SUMMARY: EXACTLY EQUAL")
            elif small:
                lines.append(f"SUMMARY: CHANGED, but within {tol_mm_total}mm total-param tolerance")
            else:
                lines.append(f"SUMMARY: CHANGED and EXCEEDS tolerance ({tol_mm_total}mm) => FAIL")
                ok = False
        if not exact:
            for tag, blk in (("REF", ref.summary_block_lines), ("GEN", gen.summary_block_lines)):
                lines.append(f"{tag} summary block (for quick eyeballing):")
                lines.extend("  " + l for l in blk[:8])

    n_ref, n_gen = len(ref.iterations), len(gen.iterations)
    lines.append(f"ITERATIONS: ref={n_ref} gen={n_gen}")
    coll = [
        f"{lbl} ref={rv} gen={gv} {_saved_or_extra(rv, gv)}" if (rv is not None and gv is not None) else f"{lbl} ref/gen=N/A"
        for lbl, rv, gv in (("sweeps", ref.collection_sweeps, gen.collection_sweeps), ("points", ref.collection_points, gen.collection_points))
    ]
    lines.append("COLLECTION: " + "; ".join(coll))
    if n_ref != n_gen:
        lines.append("ITERATIONS: COUNT MISMATCH => FAIL")
        ok = False

    worst_iter_delta, mismatches, mixed_rank_scales, missing_rank_pairs = 0.0, 0, 0, 0
    detailed_rows: List[List[str]] = []
    for i in range(max(n_ref, n_gen)):
        r = ref.iterations[i] if i < n_ref else None
        g = gen.iterations[i] if i < n_gen else None
        if r is None or g is None:
            rt = error_to_true(r.anchors, r.radii, dataset_spec.true_anchors, dataset_spec.true_radii) if r else None
            gt = error_to_true(g.anchors, g.radii, dataset_spec.true_anchors, dataset_spec.true_radii) if g else None
            detailed_rows.append([
                str(i), "N/A", "N/A", "N/A", "missing", fmt(rt[0]) if rt else "N/A", fmt(gt[0]) if gt else "N/A", "N/A", "N/A",
                fmt(iteration_effective_rank_score(r)) if r else "N/A", fmt(iteration_effective_rank_score(g)) if g else "N/A",
                "N/A", "N/A", fmt(r.fit_score_ui) if r else "N/A", fmt(g.fit_score_ui) if g else "N/A", "N/A",
            ])
            ok = False
            continue
        d = total_param_distance(g.anchors, g.radii, r.anchors, r.radii)
        if d is None:
            detailed_rows.append([str(i), *(["N/A"] * 14), _ansi("31", "parse-error", color)])
            ok = False
            continue
        total_d, ad, rd = d
        worst_iter_delta = max(worst_iter_delta, total_d)
        rt = error_to_true(r.anchors, r.radii, dataset_spec.true_anchors, dataset_spec.true_radii)
        gt = error_to_true(g.anchors, g.radii, dataset_spec.true_anchors, dataset_spec.true_radii)
        rr, gr = iteration_effective_rank_score(r), iteration_effective_rank_score(g)
        rk, gk = iteration_effective_rank_kind(r), iteration_effective_rank_kind(g)
        mixed = rk is not None and gk is not None and rk != gk
        if mixed:
            mixed_rank_scales += 1
        elif rr is None or gr is None:
            missing_rank_pairs += 1
        rank_delta = (gr - rr) if (not mixed and rr is not None and gr is not None) else None
        fit_delta_i = (gt[0] - rt[0]) if (rt and gt) else None
        exact_i, small_i = (total_d == 0.0 and rank_delta in (None, 0.0)), (total_d < tol_mm_total)
        reflect, mismatch = "N/A", False
        if mixed:
            reflect = "mixed-scale"
        elif fit_delta_i is not None and rank_delta is not None:
            fd, rd_l = dir_label(fit_delta_i), dir_label(rank_delta)
            reflect = "OK" if (fd == rd_l or fd == "equal" or rd_l == "equal") else "MISMATCH"
            mismatch = reflect == "MISMATCH"
            mismatches += int(mismatch)
        detailed_rows.append([
            str(i), fmt(total_d), fmt(ad), fmt(rd), "exact" if exact_i else ("<tol" if small_i else ">=tol"),
            fmt(rt[0]) if rt else "N/A", fmt(gt[0]) if gt else "N/A", fmt(fit_delta_i), verdict_text(fit_delta_i, color),
            fmt(rr), fmt(gr), fmt(rank_delta), verdict_text(rank_delta, color),
            fmt(r.fit_score_ui), fmt(g.fit_score_ui), _ansi("31", reflect, color) if mismatch else reflect,
        ])
        if total_d >= tol_mm_total or (mismatch and fail_on_score_mismatch):
            ok = False

    lines.append(f"ITERATIONS: worst_param_delta_total={fmt(worst_iter_delta)} (tol={tol_mm_total}mm)")
    lines.append("ITERATIONS: rank columns use history_rank when present, otherwise raw rank_score")
    if mixed_rank_scales:
        lines.append(f"ITERATIONS: mixed rank scales in {mixed_rank_scales} rows (history_rank vs raw rank_score)")
    if missing_rank_pairs:
        lines.append(f"ITERATIONS: rank comparisons unavailable in {missing_rank_pairs} rows (missing rank score)")
    lines.append(f"ITERATIONS: rank/true direction mismatches: {mismatches}" + ("" if not mismatches else (" => FAIL" if fail_on_score_mismatch else " (warn-only)")))
    if not ok or worst_iter_delta > 0.0 or n_ref != n_gen:
        lines.append("ITERATIONS detail:")
        headers = ["iter", "Δparam_total", "Δanchors", "ΔR*2π", "tol", "true_ref", "true_gen", "Δtrue", "true_verdict", "rank_ref", "rank_gen", "Δrank", "rank_verdict", "fit_ui_ref", "fit_ui_gen", "reflect"]
        lines.extend("  " + l for l in format_table(headers, detailed_rows))
    return ok, lines, true_err_total_delta


def find_file_first_existing(candidates: List[Path]) -> Optional[Path]:
    return next((p for p in candidates if p.exists()), None)


def find_file_case_insensitive(directory: Path, filename: str) -> Optional[Path]:
    if not directory.exists():
        return None
    target = filename.casefold()
    return next((c for c in directory.iterdir() if c.is_file() and c.name.casefold() == target), None)


def reference_log_sort_key(path: Path) -> Tuple[int, int, int, Tuple[Tuple[int, object], ...], str]:
    name = path.name.casefold()
    if not name.endswith(".log"):
        return (0, 0, 0, (), name)
    stem, marker = name[:-4], f".{REFERENCE_LOG_PREFIX}"
    if marker in stem:
        tail = stem.split(marker, 1)[1]
    elif stem.startswith(REFERENCE_LOG_PREFIX):
        tail = stem[len(REFERENCE_LOG_PREFIX) :]
    else:
        return (0, 0, 0, (), name)
    parts = tail.split("_")
    if len(parts) < 2:
        return (0, 0, 0, (), name)
    month = MONTH_NAME_TO_NUMBER.get(parts[0], 0)
    try:
        day = int(parts[1])
    except ValueError:
        return (0, 0, 0, (), name)
    suffix = parts[2:]
    year = int(suffix.pop()) if (suffix and len(suffix[-1]) == 4 and suffix[-1].isdigit()) else 0
    return (month, day, year, tuple((0, int(p)) if p.isdigit() else (1, p) for p in suffix), name)


def resolve_reference_log_path(dataset_name: str, ref_dir: Path, alt_dir: Path, reference_log_names: Tuple[str, ...]) -> Optional[Path]:
    if reference_log_names:
        for rn in reference_log_names:
            for d in (ref_dir, alt_dir):
                if (c := find_file_case_insensitive(d, f"{dataset_name}.{rn}")) is not None:
                    return c
        return None
    prefix = f"{dataset_name}.".casefold()
    cands = [
        c for d in (ref_dir, alt_dir) if d.exists() for c in d.iterdir()
        if c.is_file() and c.name.casefold().startswith(prefix) and c.name.casefold().endswith(".log") and reference_log_sort_key(c)[:3] != (0, 0, 0)
    ]
    return max(cands, key=reference_log_sort_key) if cands else None


def prepare_isolated_dataset_copy(dataset_name: str, dataset_path: Path, scratch_root: Path) -> Path:
    run_dir = scratch_root / f"{dataset_name}_{uuid.uuid4().hex[:8]}"
    run_dir.mkdir(parents=True, exist_ok=False)
    isolated = run_dir / dataset_path.name
    shutil.copy2(dataset_path, isolated)
    return isolated


def run_one_dataset(
    dataset_spec: DatasetSpec, repo_root: Path, dataset_path: Path, ref_log_path: Path,
    tol_mm_total: float, fail_on_score_mismatch: bool, color: bool, scratch_root: Path, sparse_recovery: bool = False,
) -> DatasetRunResult:
    name = dataset_spec.name
    isolated = prepare_isolated_dataset_copy(name, dataset_path, scratch_root)
    rc, output = run_autocal(repo_root, isolated, dataset_spec, isolated.with_name(f"{isolated.stem}.full_auto_log.jsonl"), sparse_recovery)

    def _err(msg: str, gen_log: Optional[Path] = None) -> DatasetRunResult:
        return DatasetRunResult(name, False, [f"=== {name} ===", f"ERROR: {msg}", "---- combined stdout/stderr ----", output.rstrip()], gen_log, ref_log_path)

    if rc != 0:
        return _err(f"autocal.py exited with {rc}")
    gen_rel = parse_generated_log_path(output)
    if not gen_rel:
        return _err("could not find generated log path in stdout/stderr (looked for 'Writing additional info to log:')")
    gen_log_path = (Path(gen_rel) if Path(gen_rel).is_absolute() else (repo_root / gen_rel)).resolve()
    if not gen_log_path.exists():
        return _err(f"generated log path does not exist: {gen_log_path}", gen_log_path)

    fixed_radii = None
    if dataset_spec.find_radii == "off":
        fixed_radii = [float(v) for v in dataset_spec.base_radii.split(",")]
        if len(fixed_radii) == 1:
            fixed_radii *= len(dataset_spec.true_anchors)
    ref_p, gen_p = parse_log_file(ref_log_path, fixed_radii), parse_log_file(gen_log_path, fixed_radii)
    ref_p.collection_points = count_dataset_points(dataset_path, ref_p.collection_sweeps)
    gen_p.collection_points = count_dataset_points(dataset_path, gen_p.collection_sweeps)
    mean_d, _ = compute_true_iter_mean_delta(ref_p.iterations, gen_p.iterations, dataset_spec.true_anchors, dataset_spec.true_radii)
    _, gen_std, gen_cnt = compute_true_gen_iter_stats(gen_p.iterations, dataset_spec.true_anchors, dataset_spec.true_radii)
    ok, lines, true_delta = report_dataset(name, ref_p, gen_p, dataset_spec, tol_mm_total, fail_on_score_mismatch, color)
    return DatasetRunResult(
        name, ok, lines, gen_log_path, ref_log_path, true_delta, mean_d, gen_std, gen_cnt,
        ref_p.collection_sweeps, gen_p.collection_sweeps, ref_p.collection_points, gen_p.collection_points,
    )


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo-root", type=str, default=".", help="Path to repo root (must contain autocal/autocal.py).")
    ap.add_argument("--data-dir", type=str, default="autocal/data/references", help="Directory containing the datasets (.json).")
    ap.add_argument("--ref-dir", type=str, default="autocal/data/references", help="Directory containing the reference logs (.log).")
    ap.add_argument("--tol-mm", type=float, default=0.01, help="Tolerance on total parameter distance (anchors + 2*pi*R).")
    ap.add_argument("--fail-score-mismatch", action=argparse.BooleanOptionalAction, default=False, help="Fail on score/fit direction mismatch (default: warn only).")
    ap.add_argument("--keep-going", action=argparse.BooleanOptionalAction, default=True, help="Run all datasets in parallel even if one fails (default: enabled); --no-keep-going runs sequentially and stops on failure.")
    ap.add_argument("--sparse-recovery", action="store_true", help="Pass --sparse-recovery to each full-auto regression run.")
    ap.add_argument("--color", choices=["auto", "always", "never"], default="auto", help="Colorize output verdicts.")
    ap.add_argument("--jobs", type=int, default=None, help="Maximum concurrent dataset replays (default: all datasets).")
    ap.add_argument("--dataset-name", action="append", choices=[s.name for s in DATASETS], help="Replay only these named fixtures (repeatable).")
    ap.add_argument("--only", choices=sorted({s.machine_type for s in DATASETS}), help="Run only datasets for one machine type.")
    args = ap.parse_args()
    if args.jobs is not None and args.jobs < 1:
        ap.error("--jobs must be at least 1")
    color = use_color(args.color)
    repo_root = Path(args.repo_root).resolve()
    if not (repo_root / "autocal" / "autocal.py").exists():
        print(f"ERROR: repo_root={repo_root} does not contain autocal/autocal.py", file=sys.stderr)
        return 1
    data_dir = (Path(args.data_dir) if Path(args.data_dir).is_absolute() else (repo_root / args.data_dir)).resolve()
    ref_dir = (Path(args.ref_dir) if Path(args.ref_dir).is_absolute() else (repo_root / args.ref_dir)).resolve()
    alt_dir = Path("/mnt/data")

    specs = [s for s in DATASETS if (args.only is None or s.machine_type == args.only) and (not args.dataset_name or s.name in args.dataset_name)]
    overall_ok, jobs = True, []
    for spec in specs:
        ds_path = find_file_first_existing([data_dir / f"{spec.name}.json", alt_dir / f"{spec.name}.json"])
        ref_log = resolve_reference_log_path(spec.name, ref_dir, alt_dir, spec.reference_log_names)
        if ds_path is None or ref_log is None:
            print(f"=== {spec.name} ===")
            print(f"ERROR: dataset not found (tried {data_dir}/{spec.name}.json and /mnt/data/{spec.name}.json)" if ds_path is None else f"ERROR: reference log not found for {spec.name} in {ref_dir} or {alt_dir}")
            overall_ok = False
            if not args.keep_going:
                return 1
            continue
        jobs.append((spec, ds_path, ref_log))

    scratch_root = (repo_root / "autocal" / "data" / ".regress_parallel_runs").resolve()
    scratch_root.mkdir(parents=True, exist_ok=True)
    if jobs:
        completed: List[DatasetRunResult] = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs or len(jobs)) as pool:
            def _sub(j):
                return pool.submit(
                    run_one_dataset, dataset_spec=j[0], repo_root=repo_root, dataset_path=j[1], ref_log_path=j[2],
                    tol_mm_total=float(args.tol_mm), fail_on_score_mismatch=args.fail_score_mismatch,
                    color=color, scratch_root=scratch_root, sparse_recovery=bool(args.sparse_recovery),
                )
            if args.keep_going:
                fut_to_name = {_sub(j): j[0].name for j in jobs}
                stream = ((fut_to_name[f], f) for f in concurrent.futures.as_completed(fut_to_name))
            else:
                stream = ((j[0].name, _sub(j)) for j in jobs)
            for ds, fut in stream:
                try:
                    res = fut.result()
                except Exception as exc:
                    print(f"=== {ds} ===\nERROR: unexpected worker failure: {exc}")
                    overall_ok = False
                    if not args.keep_going:
                        break
                    continue
                print("\n".join(res.lines))
                if res.generated_log is not None:
                    print(f"Generated log: {res.generated_log}")
                if res.reference_log is not None:
                    print(f"Reference log: {res.reference_log}")
                completed.append(res)
                if not res.ok:
                    overall_ok = False
                    if not args.keep_going:
                        break

        if completed:
            ordered = sorted(completed, key=lambda r: r.name)
            rows = [
                [r.name, fmt(r.true_err_total_delta) if (r.true_err_total_delta is not None and math.isfinite(r.true_err_total_delta)) else "N/A",
                 dir_label(r.true_err_total_delta) if (r.true_err_total_delta is not None and math.isfinite(r.true_err_total_delta)) else "N/A",
                 fmt(r.true_iter_mean_delta), fmt(r.true_gen_iter_std), str(r.true_gen_iter_count)]
                for r in ordered
            ]
            print("\nRUN_TRACKER: true_err_total delta(gen-ref) and true_iter mean delta by dataset")
            for line in format_table(["dataset", "delta(gen-ref)", "verdict", "true_iter_mean_delta", "true_gen_std", "n_true_gen"], rows):
                print("  " + line)
            fin_d = [float(r.true_err_total_delta) for r in ordered if r.true_err_total_delta is not None and math.isfinite(r.true_err_total_delta)]
            sum_mean = sum(float(r.true_iter_mean_delta) for r in ordered if r.true_iter_mean_delta is not None and math.isfinite(r.true_iter_mean_delta))
            if fin_d:
                sum_d = sum(fin_d)
                print(f"RUN_TRACKER: sum_true_err_total_delta(gen-ref)={fmt(sum_d)} over {len(fin_d)} datasets [{dir_label(sum_d)}]")
                print(f"RUN_TRACKER: final_score={fmt(compute_final_score(sum_d, sum_mean))} (sum_true_err_total_delta + sum_true_mean_delta, sum_true_mean_delta={fmt(sum_mean)}) [diagnostic only; does not establish selected calibration improvement]")
            else:
                print("RUN_TRACKER: sum_true_err_total_delta(gen-ref)=N/A (parse missing)")
            for lbl, r_attr, g_attr in (("sweeps", "ref_sweeps", "gen_sweeps"), ("points", "ref_points", "gen_points")):
                pairs = [(getattr(r, r_attr), getattr(r, g_attr)) for r in ordered if getattr(r, r_attr) is not None and getattr(r, g_attr) is not None]
                if pairs:
                    rs, gs = sum(a for a, _ in pairs), sum(b for _, b in pairs)
                    print(f"COLLECTION_TOTAL: {lbl} ref={rs} gen={gs} {_saved_or_extra(rs, gs)} ({len(pairs)} datasets)")
                else:
                    print(f"COLLECTION_TOTAL: {lbl} ref/gen=N/A (parse missing)")

    print("\nALL DATASETS: PASS" if overall_ok else "\nONE OR MORE DATASETS: FAIL")
    return 0 if overall_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
