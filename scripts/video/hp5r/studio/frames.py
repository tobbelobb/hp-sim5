"""Render only missing exposures for a fixed scene and sampling preset."""

from pathlib import Path
import sys
import bpy
import json

sys.path.insert(0, str(Path(__file__).parent))
from device import setup

folder, mode, frames = sys.argv[sys.argv.index("--") + 1 :]
s = bpy.context.scene
full = mode == "full"
reel = mode == "reel"
setup(s, 44 if reel else 64 if full else 6, full or reel)
if reel:
    s.cycles.adaptive_min_samples = 12
    s.cycles.adaptive_threshold = 0.032
elif full:
    s.cycles.adaptive_min_samples = 24
    s.cycles.adaptive_threshold = 0.021
    s.render.resolution_x, s.render.resolution_y = 1600, 900
else:
    s.cycles.device = "CPU"
    s.cycles.denoising_use_gpu = False
    s.render.resolution_x, s.render.resolution_y = 640, 360
s.render.resolution_percentage = 100
s.render.use_motion_blur = False
for f in json.loads(frames):
    dest = Path(folder) / f"{f:04d}.png"
    if dest.exists():
        continue
    tmp = dest.with_name("." + dest.name)
    s.frame_set(f)
    s.render.filepath = str(tmp)
    bpy.ops.render.render(write_still=True)
    tmp.replace(dest)
