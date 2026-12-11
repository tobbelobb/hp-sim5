"""Refit an archived HP3 stress run on hardware-visible inputs, one acquired path at a time."""
import argparse
import json
import lzma
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from autocal._autocal_common import _plan_covariance_summary, _plan_hits_underconstrained_penalty, _plan_primary_cost
from autocal.anchor_uncertainty import newest_trusted_index, plan_anchor_uncertainty_details
from autocal.autocal import _apply_optimizer_mode_env
from autocal.bootstrap_validation import bootstrap_path_errors
from autocal.dataset_roles import normalize_dataset_point_roles
from autocal.fit_stage import fit_ellipse_dataset
from autocal.stopping import StoppingPolicy
from autocal.tools.benchmark_history import prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame


def replay(source, bias_mm, after_active, output):
    if source.is_dir():
        from pack_recording import recording
        session = recording(source)
    else:
        session = json.loads(lzma.decompress(source.read_bytes()))
    rough, refined, data = (session[key] for key in ("rough", "refined", "data"))
    normalize_dataset_point_roles(rough)
    first = len(refined["sweeps"])
    options = dict(session["fit_settings"])
    _apply_optimizer_mode_env(options.pop("optimizer_mode"))
    options.update(robust_debug=False, residuals_csv=None, fd_eps_mm=1., regularization=1e-6, collector_args=())
    # Persistent displacement on the torque-controlled line after the specified number of active sweeps.
    # Both orientations retain the collector's canonical drive/sensor fields.
    normalize_dataset_point_roles(data)
    for sweep in data["sweeps"][first + after_active:]:
        for point in sweep["data_points"]:
            sensor = point.get("source_sensor_anchor", sweep["sensor_anchor"])
            key = "l_sensor" if sensor == sweep["sensor_anchor"] else "l_drive"
            for field in (key, key + "_mu"):
                if point.get(field) is not None:
                    point[field] += bias_mm

    rows, history, stopped = [], [], {}
    with TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        policies = {name: StoppingPolicy(patience=8, stop_file=tmp / "stop") for name in ("previous", "validation")}
        _, _, truth = prepare_benchmark_scene("hangprinter_3_hyst_stickslip", tmp)
        truth = convention_frame(np.array(list(truth.values())))[0]
        for n in range(first, len(data["sweeps"]) + 1):
            prefix = refined if n == first else {**data, "sweeps": data["sweeps"][:n]}
            path = tmp / "prefix.json"
            path.write_text(json.dumps(prefix))
            # The replay compares policies on the same fit. Cold starts throughout
            # avoid seed-path differences between policies or historical revisions.
            fit = fit_ellipse_dataset(path, **options)
            uncertainty = plan_anchor_uncertainty_details(fit)["uncertainty_mm"]
            entry = dict(iteration=len(rows)+1, plan=fit, anchor_uncertainty_mm=uncertainty,
                         max_std_mm=fit["confidence_intervals"]["max_std_mm"],
                         bootstrap_path_errors_mm=bootstrap_path_errors(rough, fit))
            if (not _plan_covariance_summary(fit)[2] or not np.isfinite(_plan_primary_cost(fit))
                    or _plan_hits_underconstrained_penalty(fit)):
                raise ValueError(f"Unusable fit at {n} sweeps")
            history.append(entry)
            error = float(np.max(np.abs(convention_frame(fit["anchors"])[0] - truth)))
            rows.append(dict(sweeps=n, error_mm=error, jackknife_mm=uncertainty,
                             path_errors_mm=entry["bootstrap_path_errors_mm"]))
            for name, policy in policies.items():
                if name in stopped:
                    continue
                candidates = history if name == "validation" else [dict(c, bootstrap_path_errors_mm=None) for c in history]
                stop = policy.update(candidates, iteration=entry["iteration"],
                                     admissible=True,
                                     refit_failed=bool((fit.get("measured_stiffness") or {}).get("corrective_refit_failed")),
                                     underconstrained=False, log_line=lambda _: None)
                if stop.reason or n == len(data["sweeps"]):
                    chosen = stop.checkpoint
                    if chosen is None:
                        chosen = newest_trusted_index([c["anchor_uncertainty_mm"] for c in candidates])
                    stopped[name] = dict(collected=n, used=rows[chosen]["sweeps"] if chosen is not None else None,
                                         error_mm=rows[chosen]["error_mm"] if chosen is not None else None,
                                         stop=stop.reason or "recording-ended")
            output.write_text(json.dumps(dict(bias_mm=bias_mm, after_active=after_active, rows=rows, stopped=stopped), indent=2)+"\n")
            if len(stopped) == 2:
                break


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--bias-mm", type=float, default=0.)
    parser.add_argument("--after-active", type=int, default=2)
    args = parser.parse_args()
    replay(args.directory, args.bias_mm, args.after_active, args.output)
