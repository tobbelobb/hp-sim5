"""Fit the first four, five and six archived HP3 stress sweeps without a simulator."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from autocal import compliance, fit_stage, pose_fit, pose_observations, stretch_varpro
from autocal.autocal import _apply_optimizer_mode_env
from autocal.contact_observation import aligned_span_forces, simulator_contact_routes
from autocal.dataset_roles import measurement_groups
from autocal.tools.autocal_benchmark import scene_stiffness_n
from autocal.tools.benchmark_history import prepare_benchmark_scene
from autocal.tools.imperfect_machine import convention_frame
from autocal.spool_replay import ProbeSpoolReplay, dataset_spool_corrections


MODES = (
    "default", "ripple-off", "force-period-50", "freeze-stiffness",
    "freeze-stiffness-ripple-off", "true-rope-stiffness", "observed-sensor-load",
    "observed-all-loads", "raw-angles",
)


def read_json(path):
    return json.loads(path.read_text())


def selected_metrics(row):
    return next(run["metrics"] for run in row["runs"] if run["id"] == row["selected_run"])


def observed_stretch(load_all_axes):
    original = pose_fit.dataset_stretch

    def replace_loads(dataset, *args, **kwargs):
        stretch = original(dataset, *args, **kwargs)
        if stretch is None:
            return None
        model = stretch["model"]
        span_loads = []
        for sweep in dataset["sweeps"]:
            for point in sweep["data_points"]:
                routes = simulator_contact_routes(point["force_observation"], "ABCD")
                span_loads.append([
                    aligned_span_forces(routes[axis], model.mechanical_advantage[i], model.lines_per_axis[i])
                    for i, axis in enumerate("ABCD")
                ])
        loads = np.asarray(span_loads)
        if load_all_axes:
            return {**stretch, "simulator_span_forces": loads}
        return {**stretch, "forces": loads[np.arange(len(loads)), stretch["sensors"], 1]}

    return replace_loads


def separate_winding_histories(dataset):
    """Keep spool replay anchored to the start of each independent CI run."""
    for trace in dataset["spool_trace"]:
        session = trace["session_id"]
        sweeps = {
            index: sweep for index, sweep in enumerate(dataset["sweeps"])
            if sweep["data_points"][0]["spool_trace_session"] == session
        }
        partition = dict(dataset, sweeps=list(sweeps.values()), spool_trace=[trace])
        yield list(sweeps), partition


def crossed_spool_corrections(dataset, model):
    by_sweep = {}
    for indices, partition in separate_winding_histories(dataset):
        sizes = [len(sweep["data_points"]) for sweep in partition["sweeps"]]
        corrections = dataset_spool_corrections(partition, model)
        by_sweep.update(zip(indices, np.split(corrections, np.cumsum(sizes)[:-1])))
    return np.concatenate([by_sweep[i] for i in range(len(by_sweep))])


class CrossedProbeReplay:
    def __init__(self, dataset):
        self.partitions = [
            (indices, ProbeSpoolReplay(partition))
            for indices, partition in separate_winding_histories(dataset)
        ]
        self.keys = frozenset(
            (indices[sweep], probe)
            for indices, replay in self.partitions for sweep, probe in replay.keys
        )

    def replays(self, model):
        return {
            (indices[sweep], probe): result
            for indices, replay in self.partitions for (sweep, probe), result in replay.replays(model).items()
        }

    def sample_replays(self, model):
        return {
            (indices[sweep], probe): result
            for indices, replay in self.partitions for (sweep, probe), result in replay.sample_replays(model).items()
        }


def fit_prefix(path, options, mode, first_stiffness, true_stiffness):
    detect = stretch_varpro._detect_ripple_period
    resolve = fit_stage.resolve_measured_stiffness
    selected_harmonics = []

    def record_harmonic(*args, **kwargs):
        found = detect(*args, **kwargs)
        selected_harmonics.append(found)
        if mode in ("ripple-off", "freeze-stiffness-ripple-off"):
            return None
        if mode == "force-period-50" and found is None:
            return (50, 0.0)
        return found

    def fixed_stiffness(*args, **kwargs):
        result = resolve(*args, **kwargs)
        if result is None or result.get("source") != "compliance_probe":
            return result
        return {
            **result,
            "spring_k_multiplier": fixed_ea / result["stiffness_cfg_n"],
            "stiffness_n": fixed_ea,
        }

    fixed_ea = {
        "freeze-stiffness": first_stiffness,
        "freeze-stiffness-ripple-off": first_stiffness,
        "true-rope-stiffness": true_stiffness,
    }.get(mode)
    with ExitStack() as stack:
        stack.enter_context(patch.object(stretch_varpro, "_detect_ripple_period", record_harmonic))
        if fixed_ea is not None:
            stack.enter_context(patch.object(fit_stage, "resolve_measured_stiffness", fixed_stiffness))
        if mode in ("observed-sensor-load", "observed-all-loads"):
            stack.enter_context(patch.object(
                pose_fit, "dataset_stretch", observed_stretch(mode == "observed-all-loads")
            ))
            options = {**options, "fit_stretch_varpro": False}
        if mode == "raw-angles":
            options = {**options, "use_noise_mean": False}
        fit = fit_stage.fit_ellipse_dataset(path, **options)
    return fit, selected_harmonics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("artifact", type=Path, help="Artifact directory containing sweeps.json and the fit log")
    parser.add_argument("--modes", choices=MODES, nargs="+", default=MODES)
    parser.add_argument("--cross-with", type=Path, help="Fit sweep five from another HP3 stress artifact")
    parser.add_argument("--swap-bootstrap", type=int, choices=range(1, 5),
                        help="Exchange just this bootstrap sweep with the other artifact")
    args = parser.parse_args()
    if args.swap_bootstrap is not None and args.cross_with is None:
        parser.error("--swap-bootstrap requires --cross-with")

    dataset = read_json(args.artifact / "sweeps.json")
    bootstrap = read_json(args.artifact / "sweeps.refining_bootstrap.json")
    groups = measurement_groups(dataset)
    if len(measurement_groups(bootstrap)) != 4 or len(groups) < 6:
        parser.error("Expected the archived HP3 stress protocol with four bootstrap sweeps and at least six total")
    log = (args.artifact / "sweeps.full_auto_log.jsonl").read_text().splitlines()
    rows = {row["num_sweeps"]: row for line in log if "selected_run" in (row := json.loads(line))}
    options = dict(rows[4]["runs"][0]["settings"])
    _apply_optimizer_mode_env(options.pop("optimizer_mode"))
    options.update(robust_debug=False, residuals_csv=None, fd_eps_mm=1.0, regularization=1e-6, collector_args=())

    previous = {}
    counts = (4, 5, 6)
    donor = None
    donor_bootstrap = None
    if args.cross_with is not None:
        counts = (4, 5)
        donor = read_json(args.cross_with / "sweeps.json")
        if args.swap_bootstrap is not None:
            donor_bootstrap = read_json(args.cross_with / "sweeps.refining_bootstrap.json")
        # Travel limits and diagnostic noise-phase origins are learned separately.
        local_config, remote_config = dataset["config"], donor["config"]
        for field in ("m669", "m666_before_data_collection", "mm_per_degree", "force_tuning"):
            if local_config[field] != remote_config[field]:
                parser.error(f"The artifacts use different {field} settings.")
    with TemporaryDirectory() as tmp:
        scratch = Path(tmp)
        _, scene, truth = prepare_benchmark_scene("hangprinter_3_hyst_stickslip", scratch)
        truth = convention_frame(np.array(list(truth.values())))[0]
        true_stiffness = scene_stiffness_n(scene.read_text())
        first_stiffness = selected_metrics(rows[4])["measured_stiffness_n"]
        for count in counts:
            prefix = dict(dataset, sweeps=[dataset["sweeps"][i] for group in groups[:count] for i in group])
            prefix.pop("acquisition_rejections", None)
            if count == 4:
                prefix = dict(bootstrap, sweeps=list(bootstrap["sweeps"]))
            crossed = None
            if args.swap_bootstrap is not None:
                crossed = args.swap_bootstrap
            elif donor is not None and count == 5:
                crossed = 5
            if crossed is not None:
                source = donor_bootstrap if count == 4 else donor
                prefix["sweeps"][crossed - 1] = source["sweeps"][crossed - 1]
                prefix["spool_trace"] = [*prefix["spool_trace"], *source["spool_trace"]]
            path = scratch / f"sweeps_{count}.json"
            path.write_text(json.dumps(prefix))
            for mode in args.modes:
                with ExitStack() as stack:
                    if crossed is not None:
                        stack.enter_context(patch.object(
                            pose_observations, "dataset_spool_corrections", crossed_spool_corrections
                        ))
                        stack.enter_context(patch.object(compliance, "ProbeSpoolReplay", CrossedProbeReplay))
                    fit, harmonics = fit_prefix(path, options, mode, first_stiffness, true_stiffness)
                pose = fit["pose_fit"]
                anchors = fit["anchors"]
                prior = previous.get(mode)
                previous[mode] = anchors
                ci_anchors = selected_metrics(rows[count])["pose_fit_anchors"]
                print(json.dumps({
                    "sweeps": count,
                    "mode": mode,
                    "crossed_sweep": crossed,
                    "largest_anchor_step_mm": None if prior is None else float(np.max(np.abs(anchors - prior))),
                    "largest_anchor_error_mm": float(np.max(np.abs(convention_frame(anchors)[0] - truth))),
                    "largest_difference_from_ci_fit_mm": float(np.max(np.abs(anchors - ci_anchors))),
                    "range_rms_mm": pose["rms_mm"],
                    "ripple_period": (pose.get("varpro") or {}).get("ripple_period"),
                    "detector_matches": harmonics,
                    "anchors_mm": anchors.tolist(),
                }), flush=True)


if __name__ == "__main__":
    main()
