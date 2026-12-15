"""Replay one joint calibration stage, with no firmware or collector startup."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

from autocal.design import design_profile, joint_fit
from autocal.observations import hardware_observations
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
    started = time.perf_counter()
    if artifact["kind"] == "joint_fit":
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
        if args.stage != "plan":
            parser.error("A joint planning snapshot supports plan replay only")
        options = {**payload.pop("planning_options"), **overrides}
        payload["dataset"] = hardware_observations(payload["dataset"])
        profile = args.output.with_suffix(".force.json")
        cfg = design_profile(**payload, profile=profile, **options)
        output = {"plan": cfg, "force_profile": json.loads(profile.read_text()), "planning_options": options}
        kind = "joint_plan_result"
    else:
        parser.error("replay_stage supports joint_fit and joint_plan stage artifacts")
    seconds = time.perf_counter() - started
    output["stage_seconds"] = seconds
    output["input_artifact"] = args.artifact.resolve()
    write_stage_artifact(args.output, kind, output)
    print(json.dumps({"stage": args.stage, "seconds": seconds, "output": str(args.output)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
