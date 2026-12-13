"""Replay one calibration stage, with no firmware or collector startup."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import tempfile
import time

from autocal.fit_stage import fit_ellipse_dataset
from autocal.planning_pass import plan_ellipse_sweep
from autocal.stage_artifacts import read_stage_artifact, write_stage_artifact


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("fit", "plan"))
    parser.add_argument("artifact", type=Path)
    parser.add_argument("--options", type=Path, help="JSON object overriding this stage's saved keyword options")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    artifact = read_stage_artifact(args.artifact)
    payload = artifact["payload"]
    overrides = json.loads(args.options.read_text()) if args.options else {}
    removed_flex = {"use_flex", "spring_k_multiplier"}
    if removed_flex.intersection(overrides):
        parser.error("removed options: " + ", ".join(sorted(removed_flex.intersection(overrides))))
    started = time.perf_counter()
    if artifact["kind"] == "joint_fit":
        from autocal.design import joint_fit
        from autocal.observations import hardware_observations
        if args.stage != "fit":
            parser.error("A joint fit snapshot supports fit replay only")
        if set(overrides) - {"precision_mm", "use_noise_mean", "compliance_estimator", "stiffness_provenance"}:
            parser.error("Unsupported joint fit override")
        options = {**payload, **overrides}
        for key in ("rough", "profiles"):
            if options[key] is not None:
                options[key] = hardware_observations(options[key])
        plan, checks = joint_fit(**options, log=lambda _: None, dataset_path=args.artifact)
        output = {"anchors": plan["anchors"], "home_offsets_mm": plan["home_offsets_mm"],
                  "measured_stiffness": plan["measured_stiffness"], "checks": checks}
        kind = "joint_result"
    elif artifact["kind"] == "joint_plan":
        from autocal.design import design_profile
        from autocal.observations import hardware_observations
        if args.stage != "plan":
            parser.error("A joint planning snapshot supports plan replay only")
        options = {**payload.pop("planning_options"), **overrides}
        payload["dataset"] = hardware_observations(payload["dataset"])
        profile = args.output.with_suffix(".force.json")
        cfg = design_profile(**payload, profile=profile, **options)
        output = {"plan": cfg, "force_profile": json.loads(profile.read_text()), "planning_options": options}
        kind = "joint_plan_result"
    elif artifact["kind"] != "fit":
        parser.error("fit and plan require a fit artifact")
    elif args.stage == "fit":
        # Version-1 artifacts included removed fit options.
        # Keep old snapshots replayable, but reject new requests for them.
        removed = {"objective_schedule", "residual_threshold", "sigma_used_mm", "scale_fix", "spool_inner_iters", "fit_structure"} | removed_flex
        if removed.intersection(overrides):
            parser.error("removed fit options: " + ", ".join(sorted(removed.intersection(overrides))))
        saved = payload["fit_options"]
        if any(level != 1 for level in saved.get("objective_schedule") or []):
            parser.error("cannot replay retired spool objectives")
        if saved.get("use_flex"):
            parser.error("cannot replay removed flex correction; only flex-disabled fits are supported")
        if "scale_fix" in saved and saved["scale_fix"] != [3]:
            parser.error("cannot replay removed scale_fix policy; only the former default [3] is supported")
        if "spool_inner_iters" in saved and saved["spool_inner_iters"] != 30:
            parser.error("cannot replay removed spool_inner_iters budget; only the former default 30 is supported")
        options = {key: value for key, value in payload["fit_options"].items()
                   if key not in removed}
        options.update(overrides)
        # Use the embedded sweep snapshot, never the growing live dataset.
        with tempfile.TemporaryDirectory(prefix="autocal-fit-") as temporary:
            dataset_path = Path(temporary) / "sweeps.json"
            dataset_path.write_text(json.dumps(payload["fit"]["dataset"]))
            options["residuals_csv"] = None
            options["generate_report"] = False
            result = fit_ellipse_dataset(dataset_path, **options)
        output = {**payload, "fit": result, "fit_options": options}
        kind = "fit"
    else:
        options = {**payload["planning_options"], **overrides,
                   "write_cfg": args.output.with_suffix(".cfg.txt"),
                   "collector_output": args.output.with_suffix(".sweeps.json")}
        result = plan_ellipse_sweep(payload["fit"], payload["dataset_path"], **options)
        output = {"plan": result, "planning_options": options}
        kind = "plan"
    seconds = time.perf_counter() - started
    output["stage_seconds"] = seconds
    output["input_artifact"] = args.artifact.resolve()
    write_stage_artifact(args.output, kind, output)
    print(json.dumps({"stage": args.stage, "seconds": seconds, "output": str(args.output)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
