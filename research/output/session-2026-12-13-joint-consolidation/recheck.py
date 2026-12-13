"""Run from the extracted joint-default archive with the repository on PYTHONPATH."""
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np

from autocal import autocal as cli
from autocal.tools.anchor_errors import parse_anchor_coordinates
from autocal.tools.imperfect_machine import convention_frame


def replay(folder):
    with tempfile.TemporaryDirectory() as work:
        for name in ("sweeps.json", "sweeps.bootstrap_state.json", "sweeps.rough_bootstrap.json"):
            shutil.copy(folder / name, work)
        path = Path(work) / "sweeps.json"
        machine = json.loads(path.read_text())["machine_type"]
        log = Path(work) / "log.jsonl"
        code = cli.main(["--machine-type", machine, "--dataset", str(path),
                         "--research-replay", "--full-auto-log", str(log)])
        assert code == 0, (machine, code)
        events = [json.loads(row) for row in log.read_text().splitlines()]
        assert any(row.get("checks", {}).get("accepted") for row in events)
        command = next(row["m669"] for row in events if row["event"] == "summary")
    truth = json.loads((folder / "truth.json").read_text())
    previous = json.loads((folder / "result.json").read_text())
    anchors = parse_anchor_coordinates(command)
    diff = convention_frame([anchors[key] for key in truth])[0] - convention_frame(list(truth.values()))[0]
    return dict(machine=machine, original_mm=previous["max_mm"], replay_mm=float(np.max(abs(diff))), command=command)


if __name__ == "__main__":
    results = [replay(folder) for folder in sorted(Path("dense").glob("pair*"))]
    assert len(results) == 4
    Path("dense-replay.json").write_text(json.dumps(results, indent=2) + "\n")
