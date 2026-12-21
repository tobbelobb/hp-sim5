"""Replace the archived rig and trails for a single Makers printing edit."""

from pathlib import Path
import sys
from types import SimpleNamespace

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent)]
from shop import *
import blender_rig as rig, device

D, library = map(Path, sys.argv[sys.argv.index("--") + 1 :])
take = rig.Take(D)
track = take.tracks
layout = take.layout
film = layout["film"]
cfg = film["profile"]
tool = cfg["tool"]
origin = V(film["origin_m"])
angle = rz(radians(film["yaw"]))
deck = (film["deck_m"] - origin.z) / film.get("model_scale", 1.0)
tip_offset = (
    Q((track["Effector"][0, 6], *track["Effector"][0, 3:6])).inverted()
    @ V(track["tip"][0] - track["Effector"][0, :3])
).z
s.frame_set(1)
s.timeline_markers.clear()
s.name = film["slug"] + " • native print passes"
s.frame_start = 1
s.frame_end = take.frames
s.render.fps = 25
s.render.fps_base = 1.0
passes = film["passes"]
cuts = layout["cuts"]
# Match the archived shots to the new exposures without crossing an edit.
map_x = []
map_y = []
for cmd, a, h in zip(passes, cuts, cuts[1:]):
    map_x.extend([cmd["start"] + 1, cmd["stop"]])
    map_y.extend([a + 1, h])
    s.timeline_markers.new(cmd["label"], frame=a + 1)


def remap(t):
    if film["slug"] == "record" and passes[0]["start"] == 115 and take.frames == 135:
        return t - 115
    if film["slug"] == "record" and passes[0]["start"] == 115 and take.frames == 135:
        return t - 115
    if film["slug"] == "family" and film.get("exposures"):
        return t - map_x[0] + 1
    if t < map_x[0]:
        return t - map_x[0] + 1
    if t > map_x[-1]:
        return t - map_x[-1] + take.frames
    return float(np.interp(t, map_x, map_y))


old = sorted(
    [obj for obj in s.objects if obj.type == "CURVE" and obj.name.startswith("Last pass")],
    key=lambda o: o.name,
)
first = film["trail_index"]
inks = [o.data.materials[0] for o in old[first : first + len(passes)]]
if len(inks) != len(passes):
    raise ValueError("Check the archived bead names")
scrap = set(old)
for obj in list(s.objects):
    if obj.name.endswith("  /  layout") or obj.name.split(".")[0] == "Hoist":
        scrap.update([obj, *obj.children_recursive])
d.batch_remove(list(scrap))
for action in d.actions:
    for layer in action.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                for fc in bag.fcurves:
                    for kp in fc.keyframe_points:
                        kp.co_ui.x = remap(kp.co.x)
                    fc.update()
s.frame_set(1)
# Extend the slab and legs to support all four fixed skids. Keep the
# 50 mm cutting mat at its original scale.
bench = s.objects.get("Workbench")
if bench:
    half = max(cfg["reach"] + 0.78, max(film["tower"]) + 0.39)
    width, depth = (9.63, 2 * half + 0.36) if film["slug"] == "family" else (2 * half, 2 * half)
    bench.scale.x *= max(1, width / bench.dimensions.x)
    bench.scale.y *= max(1, depth / bench.dimensions.y)
set_parts = set(s.objects)
exec(compile((here / "machine_scene.py").read_text(), "machine_scene.py", "exec"), globals())

# Keep the nearest fixed station out of the sightline as the camera descends.
if film["slug"] == "wind" and passes[0]["start"] == 116:
    for f in range(take.frames):
        t = f / (take.frames - 1)
        view(f, (0, 0, 1.42 - .26*t), 3.94 + 1.91*t, 37 - 16*t, 36 - 27*t, 47, 10)
if film["slug"] == "record" and passes[0]["start"] == 0 and len(passes) == 1:
    for f in range(take.frames):
        t = f / (take.frames - 1)
        view(f, (0, 0, 2.81 + 1.12*t), 17.84 - 5.73*t, 32 - 13*t, 15 - 7*t, 41, 9)

# Keep the nearest fixed station out of the sightline as the camera descends.
if film["slug"] == "wind" and passes[0]["start"] == 116:
    for f in range(take.frames):
        t = f / (take.frames - 1)
        view(f, (0, 0, 1.42 - .26*t), 3.94 + 1.91*t, 37 - 16*t, 36 - 27*t, 47, 10)
if film["slug"] == "record" and passes[0]["start"] == 0 and len(passes) == 1:
    for f in range(take.frames):
        t = f / (take.frames - 1)
        view(f, (0, 0, 2.81 + 1.12*t), 17.84 - 5.73*t, 32 - 13*t, 15 - 7*t, 41, 9)

# Preserve the wide height reveal while deposition continues through the last shot.
if film["slug"] == "record" and passes[0]["start"] == 115 and take.frames == 135:
    for f in range(71, 135):
        t = (f - 71) / 63
        view(f, (0, 0, 8.34 - 0.72 * t), 34.99 + 2.25 * t, -29 + 10 * t, 3 + 9 * t, 42, 18)

# Follow the material marks through the BL turn, including the reversal
# near the end of the backpack's first course. Keep the same native clock.
if film["slug"] in ("open", "pack") and passes[0]["start"] == 0 and len(cuts) == 4:
    start, stop = (0, 27) if film["slug"] == "open" else (cuts[1] - 30, cuts[1])
    cam.data.clip_start = 0.004
    for f in range(start, stop):
        t = (f - start) / (stop - start - 1)
        focus = deck_position(track["WheelBL_top"][f, :3])
        target = focus + angle @ V((0.016 - 0.004 * t, 0, 0.002))
        view(
            f,
            target,
            0.106 - 0.024 * t,
            film["yaw"] + 23 - 10 * t,
            16 - 7 * t,
            73,
            14,
            focus + 0.002 * Z,
        )

reports = []
for i, (cmd, a, h, ink) in enumerate(zip(passes, cuts, cuts[1:], inks)):
    xyz = track[f"course{i}"]
    ticks = track[f"time{i}"]
    ndx = track[f"sample{i}"]
    radius = cmd["radius_m"]
    bead = curve(xyz, radius, ink, "New course " + str(i))
    for f, hidden in [(1, a > 0), (a + 1, False), (h + 1, True)]:
        bead.hide_render = bead.hide_viewport = hidden
        bead.keyframe_insert("hide_render", frame=f)
        bead.keyframe_insert("hide_viewport", frame=f)
    bead.data.bevel_factor_mapping_end = "RESOLUTION"
    for f, q in enumerate(ndx, a):
        bead.data.bevel_factor_end = q / (len(xyz) - 1)
        key(bead.data, f, "bevel_factor_end")
    reports.append(
        relax(
            film["slug"],
            SimpleNamespace(id=i),
            bead,
            xyz,
            ticks,
            ndx,
            a,
            h,
            track["time"][a:h],
            cmd["length_m"],
            radius,
            set(s.objects) - set_parts,
        )
    )
(D / "beads.json").write_text(json.dumps(reports, indent=2))
if film["slug"] == "family":
    # Store only the replacement robot and its own wet beads for instancing.
    actors = d.collections.new("Recorded replica")
    s.collection.children.link(actors)
    for obj in set(s.objects) - set_parts:
        actors.objects.link(obj)
if s.sequence_editor:
    s.sequence_editor_clear()
stem = s.sequence_editor_create().strips.new_sound(
    "Shaft synthesis", str(D / "motors.wav"), channel=1, frame_start=1
)
stem.sound.pack()
device.setup(s, 64, False)
s.render.resolution_x = 1280
s.render.resolution_y = 720
s.frame_set(1)
s.render.filepath = "//plates/"
b.context.preferences.filepaths.save_version = 0
d.orphans_purge(do_recursive=True)
b.ops.file.pack_all()
b.ops.wm.save_as_mainfile(filepath=str(D / "Print.blend"), compress=True)
