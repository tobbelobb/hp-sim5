"""Recreate seed-1 scenes and run the five controlled force probes sequentially."""
from pathlib import Path
import json
import hashlib
import subprocess
from autocal.tools.imperfect_machine import draw, perturbed_scene, with_wheel_bearing_friction

here = Path(__file__).resolve().parent
directory = Path("output/experiments/b1-probe-20261205")
directory.mkdir(parents=True, exist_ok=True)
original = Path("public/usd_scenes/hp5_pulley_reduced.usda").read_text()
impairment = draw("hangprinter_5_pulley_reduced", 1, stiffness_scale=0.9)
clean, _ = perturbed_scene(original, impairment["shifts_mm"], impairment["stiffness_scale"])
scenes = {"clean": clean, "worn": with_wheel_bearing_friction(clean, 0.002)}
for condition, scene in scenes.items():
    path = directory / f"{condition}.usda"
    reference = json.loads((here / "evidence" / f"{condition}-archive-split.json").read_text())
    if hashlib.sha256(scene.encode()).hexdigest() != reference["sceneSha256"]:
        raise ValueError(f"{condition} scene has changed")
    path.write_text(scene)
    for pose, schedule in [("archive", "split"), ("shorter", "split"), ("archive", "single")]:
        if condition == "clean" and schedule == "single":
            continue
        result = subprocess.run(["node", str(here / "probe.mjs"), str(path), pose, schedule],
                                check=True, capture_output=True, timeout=75)
        output = directory / f"{condition}-{pose}-{schedule}.json"
        json.loads(result.stdout)
        output.write_bytes(result.stdout)
