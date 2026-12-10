"""One cell of the A14 traced-probe accuracy study: build an imperfect HP3, collect, analyse.

Run from the repository root (the Colab runner embeds this file in a `command` spec):

    python run_cell.py SCRATCH --seed 1 --line stock --prewind-strand-n 0 --probe 2,3,1

1. Draws the seeded imperfect HP3 of `autocal.tools.imperfect_machine` (low-anchor heights,
   top-anchor offset, every line's EA times a scale in 1 +- 0.2). `--line soft` divides the scene
   EA and the configured `M666 S` by 10. `--prewind-strand-n` prewinds every drum at that strand
   tension in the scene (`cablePath:initialStorageTension`) and declares it to the firmware as
   `M666 Z = U * N * tension`, a known S6 prewind.
2. Runs headless full-auto autocal (`--max-steps 1`) with probe force multiples `--probe`.
3. `analyse` scores every compliance-probe step against simulator truth (the drum's stored rest
   material, `drum_stored_rest_m`, in each level's force observation) for three conversions of
   the same encoder data: the shared trace replay (traced), the probe-local fallback (untraced)
   and no conversion (raw). It also compares the probe compliance estimators on the same dataset
   with and without the probe levels' trace places.

`--analyse-only` rescores an existing SCRATCH without collecting, keeping the cell parameters and
collection wall time of an `a14_analysis.json` already there.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

import numpy as np

ROOT = Path.cwd()
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

MACHINE = "hangprinter_3"
SOFT_FACTOR = 0.1
VSD_SYS = ROOT / "RRF/run/vsd/sys"


def build_inputs(scratch: Path, seed: int, line: str, prewind_strand_n: float) -> tuple[Path, str, dict]:
    from autocal._autocal_common import catalogued_machine
    from autocal.tools.imperfect_machine import draw, nominal_anchors, perturbed_scene

    factor = SOFT_FACTOR if line == "soft" else 1.0
    machine = catalogued_machine(MACHINE)
    imp = draw(MACHINE, seed)
    scene, _ = perturbed_scene((ROOT / machine["scene"]).read_text(encoding="utf-8"),
                               imp["shifts_mm"], imp["stiffness_scale"] * factor)
    base_ea = [float(v) for v in re.findall(r"cablePath:stiffnessPerUnitLength\s*=\s*([-+\d.eE]+)",
                                            (ROOT / machine["scene"]).read_text(encoding="utf-8"))]
    if prewind_strand_n > 0:
        scene, count = re.subn(
            r"^(\s*)(custom double cablePath:stiffnessPerUnitLength\s*=\s*[-+\d.eE]+)\s*$",
            lambda m: f"{m[1]}{m[2]}\n{m[1]}custom double cablePath:initialStorageTension = {prewind_strand_n:.12g}",
            scene, flags=re.M)
        if not count:
            raise ValueError("no cable paths to prewind")
    scene_path = scratch / "scene.usda"
    scene_path.write_text(scene, encoding="utf-8")

    config = (ROOT / machine["rrf_config"]).read_text(encoding="utf-8")
    s_nominal = float(re.search(r"^M666 S([-\d.]+)", config, flags=re.M)[1])
    config, count = re.subn(r"^M666 S[-\d.]+", f"M666 S{s_nominal * factor:.1f}", config, flags=re.M)
    if count != 1:
        raise ValueError("expected one M666 S line")
    advantage = [float(v) for v in re.search(r"^M666 U([\d.:]+)", config, flags=re.M)[1].split(":")]
    strands = [float(v) for v in re.search(r"^M666 N([\d.:]+)", config, flags=re.M)[1].split(":")]
    z_axis = [prewind_strand_n * u * n for u, n in zip(advantage, strands)]
    config += f"\nM666 Z{':'.join(f'{z:.3f}' for z in z_axis)} ; A14 study: known S6 prewind\n"
    config_name = f"a14_{scratch.name}.g"
    (VSD_SYS / config_name).write_text(config, encoding="utf-8")
    (scratch / "firmware-config.g").write_text(config, encoding="utf-8")

    truth = {
        "machine": MACHINE, "seed": seed, "line": line, "prewind_strand_n": prewind_strand_n,
        "shifts_mm": imp["shifts_mm"], "stiffness_scale": imp["stiffness_scale"],
        "scene_ea_per_path_n": sorted({round(v * imp["stiffness_scale"] * factor, 6) for v in base_ea}),
        "configured_m666_s_n": s_nominal * factor, "m666_z_n": z_axis,
        "anchors_mm": {k: [a + s for a, s in zip(v, imp["shifts_mm"][k])]
                       for k, v in nominal_anchors(MACHINE).items()},
        "scene_sha256": hashlib.sha256(scene.encode()).hexdigest(),
        "firmware_config_sha256": hashlib.sha256(config.encode()).hexdigest(),
    }
    (scratch / "truth.json").write_text(json.dumps(truth, indent=1), encoding="utf-8")
    return scene_path, f"sys/{config_name}", truth


def collect(scratch: Path, scene: Path, rrf_config: str, probe: str, sweep_points: int, max_steps: int) -> float:
    env = dict(os.environ, HP_SIM5_AUTOCAL_SCENE=str(scene), HP_SIM5_COMPLIANCE_PROBE=probe, PYTHONUNBUFFERED="1")
    # The Colab bundle ships a prebuilt native engine but no Rust toolchain, and the headless build's
    # freshness check runs rustc. Use the shipped engine there, as the runner's own probe does.
    shipped = ROOT / "src/wasm/cable_solver/target/native/physics.node"
    if not shutil.which("rustc") and shipped.is_file():
        env.setdefault("HP_SIM5_NATIVE_ENGINE", str(shipped))
    cmd = [sys.executable, "autocal/autocal.py", "--headless-sim", "--machine-type", MACHINE,
           "--dataset", str(scratch / "sweeps.json"), "--recording-mode", "none", "--rrf-config", rrf_config,
           "--max-steps", str(max_steps), "--sweep-points", str(sweep_points)]
    started = time.monotonic()
    with open(scratch / "autocal.log", "w", encoding="utf-8") as log:
        rc = subprocess.run(cmd, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT).returncode
    if rc:
        raise SystemExit(f"autocal exited with {rc}; see autocal.log")
    return time.monotonic() - started


def _truth_material_mm(observation: dict | None, axis_names: list[str]) -> np.ndarray:
    """Rest material paid out per axis (mm, up to a constant): minus the drum's stored material.

    Parallel paths on one drum wind the same arc; their mean is the axis value.
    """
    out = np.full(len(axis_names), np.nan)
    for motor in (observation or {}).get("motors", []):
        stored = [s["drum_stored_rest_m"] for s in motor.get("strands", [])
                  if s.get("proximal") and isinstance(s.get("drum_stored_rest_m"), (int, float))]
        if motor.get("axis") in axis_names and stored:
            out[axis_names.index(motor["axis"])] = -1000.0 * float(np.mean(stored))
    return out


def _estimates(dataset: dict, anchors: np.ndarray) -> dict:
    from autocal.compliance import estimate_compliance_scale, estimate_rope_and_structural_compliance

    out = {}
    for label, kw in (("settled", {}), ("continued", {"estimator": "continued"}),
                      ("loading", {"branch": "loading"}), ("unloading", {"branch": "unloading"})):
        r = estimate_compliance_scale(dataset, anchors, **kw)
        out[label] = None if r is None else {k: r.get(k) for k in (
            "stiffness_n", "k_std", "num_steps", "num_traced_probes", "fallback_unknown_payout_mm")}
    j = estimate_rope_and_structural_compliance(dataset, anchors)
    out["joint"] = None if j is None else {k: j.get(k) for k in (
        "rope_stiffness_n", "structural_compliance_mm_per_n", "num_steps", "num_traced_steps", "rms_mm",
        "export_acceptable")}
    return out


def _travel(path: np.ndarray) -> np.ndarray:
    """Per-axis encoder distance travelled along `(R, N)` rows (mm)."""
    return np.abs(np.diff(path, axis=0)).sum(axis=0) if len(path) > 1 else np.zeros(path.shape[1])


def analyse(scratch: Path) -> dict:
    """Score both arms through the production `ProbeMaterial` (traced: shared replay; untraced: the
    same dataset without level trace places, i.e. the whole-cycle probe-local replay)."""
    from autocal.compliance import ProbeMaterial, _probe_rows, _trace_samples
    from autocal.flex import FlexModel
    from autocal.pose_fit import (ProbeSpoolReplay, _trace_force_context, dataset_spool_corrections,
                                  winding_tensions_with_sources)

    ds = json.loads((scratch / "sweeps.json").read_text(encoding="utf-8"))
    truth = json.loads((scratch / "truth.json").read_text(encoding="utf-8"))
    n = int(ds["num_anchors"])
    axis_names = list(truth["anchors_mm"])
    m666 = ds["config"]["m666_before_data_collection"]
    mm_per_deg = np.asarray(ds["config"]["mm_per_degree"], dtype=float)
    model = FlexModel.from_m666(m666, num_axes=n)
    anchors = np.array([truth["anchors_mm"][a] for a in axis_names])  # scene truth, for both arms
    replay = ProbeSpoolReplay(ds)
    levels_by_probe = {(si, pi): p["levels"] for si, s in enumerate(ds["sweeps"])
                       for pi, p in enumerate((s.get("metadata") or {}).get("compliance_probes") or [])}
    untraced = copy.deepcopy(ds)
    for s in untraced["sweeps"]:
        for p in (s.get("metadata") or {}).get("compliance_probes") or []:
            for level in p["levels"]:
                level.pop("spool_trace_reads", None)
    traced_material, untraced_material = ProbeMaterial(ds), ProbeMaterial(untraced)
    untraced_rows = {(row[0], row[1]): row for row in _probe_rows(untraced)}

    # Trace rows of every traced level and the densities the traced replay can wind at: the
    # prewound base and the strand tension of any trace row (whole collection, so conservative).
    entries = [(probe, level) for probe, levels in levels_by_probe.items() if probe in replay.keys
               for level in levels]
    inputs, direction, sources = _trace_force_context(ds, [(None, level) for _, level in entries])
    tensions, _ = winding_tensions_with_sources(model, inputs, direction, sources)
    level_row = {}
    for (probe, _), end in zip(entries, inputs.row_ends):
        level_row.setdefault(probe, []).append(int(end) - 1)
    rho_init = np.asarray(model._arrays_for(n)["rho_init"], dtype=float)
    rho_traced = np.fmin(rho_init, np.nanmin(model.spool_rho_strand_matrix(tensions), axis=0))

    steps = []
    for row in _probe_rows(ds):
        si, pi, *_, sensor, held, forces, lengths, levels, _, _ = row
        lengths = np.asarray(lengths, dtype=float)
        coords_t = traced_material.coordinates(model, row)
        coords_u = untraced_material.coordinates(model, untraced_rows[(si, pi)])
        true_m = np.array([_truth_material_mm(level.get("force_observation"), axis_names) for level in levels])
        # The encoder at the truth sample's instant: the level's last settle-trace sample (the
        # baseline has no trace; its window mean stands in). `lengths` are quiet-window means.
        instant = np.array([np.asarray(level["trace"]["angles_deg"][-1] if level.get("trace") else level["mu_deg"],
                                       dtype=float) * mm_per_deg for level in levels])
        # Untraced densities: every axis winds at the interval mean commanded sensor force.
        rho_untraced = model.spool_rho_matrix(np.full((1, n), float(np.max(forces))))[0]
        rho_min = np.fmin(rho_traced, np.fmin(rho_untraced, rho_init))
        rows_t = level_row.get((si, pi))
        axes = [sensor, *held]
        for k in range(1, len(forces)):
            d_raw = lengths[k] - lengths[k - 1]
            d_instant = instant[k] - instant[k - 1]
            d_true = true_m[k] - true_m[k - 1]
            d_traced = coords_t.material_mm[k] - coords_t.material_mm[k - 1] if coords_t.traced else None
            d_untraced = coords_u.material_mm[k] - coords_u.material_mm[k - 1]
            unknown = coords_u.unknown_payout_mm[k] - coords_u.unknown_payout_mm[k - 1]
            # Accumulated motion. Each arm's material increment integrates densities in
            # [rho_min, 1] along its own path, so with c = (1 + rho_min) / 2 both differ from
            # c * d_raw by at most (1 - rho_min) / 2 per mm travelled. The traced arm walks every
            # trace row between the levels' reads and then steps from the trace row to the window
            # mean at 1:1; the untraced arm walks window mean, settle samples, window mean.
            samples = _trace_samples(levels[k], mm_per_deg)
            path_u = np.vstack([lengths[k - 1], *([] if samples is None else samples), lengths[k]])
            travel_u = _travel(path_u)
            if rows_t is not None:
                path_t = inputs.lengths_mm[rows_t[k - 1]:rows_t[k] + 1]
                travel_t = _travel(path_t)
                window = np.abs(d_raw - (path_t[-1] - path_t[0]))
            else:
                travel_t = window = np.full(n, np.nan)
            bound = (1 - rho_min) / 2 * (travel_t + travel_u + window)
            steps.append({
                "probe": [si, pi], "step": k, "sensor": sensor, "held": list(held),
                "force_n": [float(forces[k - 1]), float(forces[k])],
                "raw_mm": float(d_raw[sensor]), "true_mm": float(d_true[sensor]),
                "instant_mm": float(d_instant[sensor]), "from_baseline": not levels[k - 1].get("trace"),
                "traced_mm": None if d_traced is None else float(d_traced[sensor]),
                "untraced_mm": float(d_untraced[sensor]),
                "untraced_unknown_payout_mm": float(unknown[sensor]),
                "bound_mm": float(bound[sensor]),
                "held_raw_mm": d_raw[held].tolist(), "held_true_mm": d_true[held].tolist(),
                "held_instant_mm": d_instant[held].tolist(),
                "held_traced_mm": None if d_traced is None else d_traced[held].tolist(),
                "held_untraced_mm": d_untraced[held].tolist(),
                "held_bound_mm": bound[held].tolist(),
                # Components, per axis in `[sensor, *held]` order: the untraced arm's payout into
                # storage of unknown tension, each arm's travel, and motion the untraced arm does
                # not see (traced travel minus untraced travel).
                "axes": axes,
                "rho_min": rho_min[axes].tolist(),
                "unknown_arc_mm": unknown[axes].tolist(),
                "travel_traced_mm": travel_t[axes].tolist(),
                "travel_untraced_mm": travel_u[axes].tolist(),
                "window_offset_mm": window[axes].tolist(),
                "net_raw_mm": np.abs(d_raw[axes]).tolist(),
            })

    # Probe and data-point corrections at shared reads.
    points = [p for s in ds["sweeps"] for p in s.get("data_points", [])]
    point_reads = {(p["spool_trace_session"], p["spool_trace_reads"]): i for i, p in enumerate(points)}
    corr_points = dataset_spool_corrections(ds, model)
    shared = [float(np.max(np.abs(r.correction_mm[k] - corr_points[point_reads[key]])))
              for probe, r in replay.replays(model).items()
              for k, level in enumerate(levels_by_probe[probe])
              if (key := (level.get("spool_trace_session"), level.get("spool_trace_reads"))) in point_reads]

    probe_levels = [l for ls in levels_by_probe.values() for l in ls]
    return {
        "truth": truth,
        "m666": {k: m666.get(k) for k in ("S", "K", "V", "Z", "U", "N")},
        "trace_rows": sum(len(s["read"]) for s in ds["spool_trace"]),
        "points": len(points), "probes": len(levels_by_probe), "levels": len(probe_levels),
        "levels_traced": sum("spool_trace_reads" in l for l in probe_levels),
        "levels_with_truth": sum(bool(np.isfinite(_truth_material_mm(l.get("force_observation"), axis_names)).all())
                                 for l in probe_levels),
        "shared_reads": len(shared), "shared_read_max_abs_diff_mm": max(shared) if shared else None,
        "dataset_motion_sha256": hashlib.sha256(json.dumps(
            [s["angles_deg"] for s in ds["spool_trace"]]).encode()).hexdigest(),
        "steps": steps,
        "estimates": {"traced": _estimates(ds, anchors), "untraced": _estimates(untraced, anchors)},
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scratch", type=Path)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--line", choices=("stock", "soft"), default="stock")
    parser.add_argument("--prewind-strand-n", type=float, default=0.0)
    parser.add_argument("--probe", default="2,3,1")
    parser.add_argument("--sweep-points", type=int, default=4)
    parser.add_argument("--max-steps", type=int, default=1)
    parser.add_argument("--analyse-only", action="store_true")
    args = parser.parse_args()
    scratch = args.scratch.resolve()
    scratch.mkdir(parents=True, exist_ok=True)
    wall_s = None
    if not args.analyse_only:
        scene, rrf_config, _ = build_inputs(scratch, args.seed, args.line, args.prewind_strand_n)
        try:
            wall_s = collect(scratch, scene, rrf_config, args.probe, args.sweep_points, args.max_steps)
        finally:
            (ROOT / "RRF/run/vsd" / rrf_config).unlink(missing_ok=True)
    previous = scratch / "a14_analysis.json"
    previous = json.loads(previous.read_text(encoding="utf-8")) if args.analyse_only and previous.is_file() else {}
    result = analyse(scratch)
    # Rescoring keeps the collected cell's parameters and wall time.
    result["cell"] = previous.get("cell") or {k: getattr(args, k) for k in (
        "seed", "line", "prewind_strand_n", "probe", "sweep_points", "max_steps")}
    result["collection_wall_s"] = previous.get("collection_wall_s", wall_s)
    (scratch / "a14_analysis.json").write_text(json.dumps(result, indent=1, default=float), encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k not in ("steps", "truth")}, default=float)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
