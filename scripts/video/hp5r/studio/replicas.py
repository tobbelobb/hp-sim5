"""Combine the three independently verified machines on the workshop timeline."""

import json
from pathlib import Path
import sys
import bpy
import numpy as np

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here.parent))
from blender_rig import Take

scene = bpy.context.scene
d = bpy.data
paths = [Path(p) for p in sys.argv[sys.argv.index("--") + 1 :]]
assert len(paths) == 3
assert scene.frame_end == 250
for channel, (start, path) in enumerate(zip((79, 151), paths[1:]), 2):
    take = Take(path)
    assert take.frames + start == 250
    before = set(d.actions)
    with d.libraries.load(str(path / "Print.blend"), link=False) as (src, dest):
        dest.collections = ["Recorded replica"]
    group = dest.collections[0]
    scene.collection.children.link(group)
    for act in set(d.actions) - before:
        for layer in act.layers:
            for strip in layer.strips:
                for bag in strip.channelbags:
                    for curve in bag.fcurves:
                        for kp in curve.keyframe_points:
                            kp.co_ui.x += start
                        curve.update()
    scene.frame_set(start + 1)
    for obj in group.objects:
        for prop in ("hide_render", "hide_viewport"):
            obj.keyframe_insert(prop, frame=start + 1)
            setattr(obj, prop, True)
            obj.keyframe_insert(prop, frame=start)
    sound = scene.sequence_editor.strips.new_sound(
        "Replica " + str(channel), str(path / "motors.wav"), channel=channel, frame_start=start + 1
    )
    sound.sound.pack()
    body = next(o for o in group.objects if o.get("hp5r_body") == "Effector")
    for f in (1, take.frames // 2, take.frames):
        scene.frame_set(f + start)
        assert not body.hide_render
        assert np.linalg.norm(np.array(body.location) - take.tracks["Effector"][f - 1, :3]) < 1e-5
scene.frame_set(1)
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=str(paths[0] / "Workshop.blend"), compress=True)
