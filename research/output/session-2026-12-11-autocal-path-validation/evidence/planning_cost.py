"""Measure fit and planning work for the same two offline iterations in a fresh process."""
import argparse
import json
import shutil
import time
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from autocal import autocal, planning_pass


def measure(source):
    start = time.process_time()
    with TemporaryDirectory() as tmp:
        dataset = Path(tmp) / "sweeps.json"
        shutil.copyfile(source, dataset)
        original = planning_pass.plan_ellipse_sweep
        planning_seconds = []
        def timed(*args, **kwargs):
            before = time.process_time()
            result = original(*args, **kwargs)
            planning_seconds.append(time.process_time() - before)
            return result
        with patch.object(planning_pass, "plan_ellipse_sweep", timed), patch.object(autocal, "plan_ellipse_sweep", timed):
            code = autocal.main(["--sim", "--no-collect", "--machine-type", "hangprinter_3",
                                 "--dataset", str(dataset), "--max-steps", "2"])
        if code:
            raise RuntimeError(f"Replay exited with status {code}")
        events = [json.loads(line) for line in dataset.with_suffix(".full_auto_log.jsonl").read_text().splitlines()]
        return dict(iterations=sum(bool(event.get("selected_run")) for event in events), plan_calls=len(planning_seconds),
                    planning_cpu_s=sum(planning_seconds), total_cpu_s=time.process_time() - start,
                    m669=next(event["m669"] for event in events if event.get("event") == "summary"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(measure(args.source), indent=2) + "\n")
