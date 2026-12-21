"""Pack a self-contained, schematic inspection rig in stock Blender."""

from pathlib import Path
import math
import sys
import json

import bpy
import numpy as np
from mathutils import Quaternion, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import blender_rig as rig


def paint(name, color, metal=0.0):
    m = bpy.data.materials.new(name)
    m.diffuse_color = (*color, 1.0)
    if m.node_tree is None:
        m.use_nodes = True
    shader = m.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = m.diffuse_color
    shader.inputs["Metallic"].default_value = metal
    shader.inputs["Roughness"].default_value = 0.32
    return m


def cord_material(name, color, label=None):
    m = paint(name, color)
    tree = m.node_tree
    meter = rig.shader_coordinate(tree, (-1440, 60))
    tint = rig.dye(tree, (*color, 1.0), meter, (-1200, 0), double_mark=label)
    tree.links.new(tint, tree.nodes.get("Principled BSDF").inputs["Base Color"])
    return m


def lathe(name, profile, surface, stripe=None):
    """Reusable surfaces of revolution in local metres. Z is the bearing axis."""
    pts = []
    quads = []
    slots = []
    count = 64
    for j, (radius, z) in enumerate(profile):
        for i in range(count):
            angle = math.tau * i / count
            pts.append((radius * math.cos(angle), radius * math.sin(angle), z))
            if j:
                a = (j - 1) * count + i
                b = (j - 1) * count + (i + 1) % count
                quads.append((a, b, b + count, a + count))
                slots.append(1 if stripe is not None and i < 4 else 0)
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(pts, [], quads)
    mesh.materials.append(surface)
    if stripe is not None:
        mesh.materials.append(stripe)
    mesh.polygons.foreach_set("material_index", np.asarray(slots, "i"))
    mesh.update()
    return mesh


def ring(name, major, minor, mat):
    return lathe(
        name,
        [(major + minor * math.cos(t), minor * math.sin(t)) for t in np.linspace(0, math.tau, 17)],
        mat,
    )


def link(collection, name, data, parent=None, position=(0, 0, 0), axis=None):
    o = bpy.data.objects.new(name, data)
    collection.objects.link(o)
    o.parent = parent
    o.location = position
    if axis is not None:
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = Vector(axis).to_track_quat("Z", "Y")
    return o


def frame_parts(take, bodies, collection):
    tracks = take.tracks
    steel = paint("Turned faces", (0.43, 0.48, 0.52), 0.85)
    charcoal = paint("Frame", (0.038, 0.062, 0.10), 0.3)
    red = paint("Witness paint", (1.0, 0.139, 0.018))
    clay = paint("Guide ceramic", (0.86, 0.76, 0.55))
    wheel = lathe(
        "6.5 mm pitch",
        [
            (0.0016, -0.002),
            (0.0074, -0.002),
            (0.0074, -0.00126),
            (0.00596, -0.00075),
            (0.00564, -0.00032),
            (0.00562, 0),
            (0.00564, 0.00032),
            (0.00596, 0.00075),
            (0.0074, 0.00126),
            (0.0074, 0.002),
            (0.0016, 0.002),
            (0.0016, -0.002),
        ],
        steel,
        red,
    )
    drum = lathe(
        "Drum",
        [
            (0, -0.021),
            (0.038, -0.021),
            (0.038, -0.018),
            (0.0292, -0.018),
            (0.0292, 0.018),
            (0.038, 0.018),
            (0.038, 0.021),
            (0, 0.021),
        ],
        charcoal,
        red,
    )
    eye = ring("Lateral eye", 0.0032, 0.00138, clay)
    guide = ring("Overhead eye", 0.00198, 0.00067, clay)
    pin = lathe("Tie", [(0, -0.003), (0.004, -0.003), (0.004, 0.003), (0, 0.003)], red)
    tube = lathe("Reference beam", [(0, 0), (1, 0), (1, 1), (0, 1)], charcoal)
    eff = bodies["Effector"]
    origin = tracks["Effector"][0]
    inverse = Quaternion((origin[6], *origin[3:6])).inverted()

    def local(point):
        return inverse @ Vector(point - origin[:3])

    def rod(parent, a, b, radius):
        delta = Vector(b) - Vector(a)
        o = link(collection, "Reference", tube, parent, a, delta)
        o.scale = (radius, radius, delta.length)

    for entry in take.layout["bodies"]:
        k = entry["name"]
        if k.startswith("Wheel"):
            link(collection, "Sheave", wheel, bodies[k])
            pose = tracks[k][0]
            axis = Quaternion((pose[6], *pose[3:6])) @ Vector((0, 0, 0.0038))
            c = Vector(pose[:3])
            if entry["parent"]:
                axis = inverse @ axis
                c = local(pose[:3])
            rod(eff if entry["parent"] else None, c - axis, c + axis, 0.0015)
        elif k.startswith("Spool"):
            link(collection, "Winding", drum, bodies[k])
        elif k.startswith("PinholeI"):
            link(collection, "Guide", guide, bodies[k])
        elif k.startswith("Pinhole") or (k.startswith("Anchor") and k.endswith("_top")):
            axis = dict(A=(0, -1, 0), B=(1, 0, 0), C=(0, 1, 0), D=(-1, 0, 0))[k.split("_")[0][-2]]
            link(collection, "Eye", eye, bodies[k], axis=axis)
        elif k.startswith(("Anchor", "Attach")):
            link(collection, "Tie", pin, bodies[k])
    corners = [local(tracks["Corner" + k][0, :3]) for k in ("SW", "SE", "NE", "NW")]
    for a, b in zip(corners, corners[1:] + corners[:1]):
        rod(eff, a * 0.88, b * 0.88, 0.0075)
        rod(eff, a * 0.88, (0, 0, 0), 0.0055)
    tip = local(tracks["tip"][0])
    rod(eff, tip, (0, 0, 0), 0.012)
    tip_mesh = lathe("Tool", [(0, 0), (0.015, 0.021), (0.015, 0.032), (0, 0.032)], red)
    link(collection, "Nozzle", tip_mesh, eff, tip)


def build(directory):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    s = bpy.context.scene
    take = rig.Take(directory)
    s.name = "HP5r  /  recorded motion"
    s.unit_settings.system = "METRIC"
    s.frame_start = 1
    s.frame_end = take.frames
    s.render.fps = take.layout["fps"]
    s.render.fps_base = 1.0
    s.render.resolution_x = 1280
    s.render.resolution_y = 720
    s.render.resolution_percentage = 100
    s.render.engine = "CYCLES"
    s.cycles.samples = 16
    s.world = bpy.data.worlds.new("Studio")
    if s.world.node_tree is None:
        s.world.use_nodes = True
    background = s.world.node_tree.nodes.get("Background")
    background.inputs["Color"].default_value = (0.105, 0.157, 0.211, 1.0)
    background.inputs["Strength"].default_value = 0.5
    for yaw in [0.6, 3.8]:
        light = bpy.data.lights.new("Sun", "SUN")
        light.energy = 3
        light.angle = 0.34
        item = link(s.collection, "Light", light)
        item.rotation_euler = (0.88, 0.21, yaw)
    label = float(take.tracks["CablePathAL_material"][0, 2, 0] + 0.018)
    side = cord_material("Marked side", (0.91, 0.40, 0.062))
    control = cord_material("Witness pair", (0.94, 0.56, 0.14), label)
    lift = cord_material("Lift", (0.93, 0.91, 0.75))

    def select(name):
        if name == "CablePathAL":
            return control
        return lift if name.startswith("CablePathI") else side

    bodies, cords = take.apply(s.collection, select)
    frame_parts(take, bodies, s.collection)
    s.frame_set(1)
    bpy.context.view_layer.update()

    def camera(name, parent, focus, delta, width):
        data = bpy.data.cameras.new(name)
        data.type = "ORTHO"
        data.clip_start = 0.001
        data.ortho_scale = width
        o = link(s.collection, name, data, parent, Vector(focus) + Vector(delta))
        o.rotation_euler = (-Vector(delta)).to_track_quat("-Z", "Y").to_euler()
        return o

    span = np.concatenate([take.tracks[k][:, :3] for k in bodies])
    midpoint = 0.5 * (span.max(axis=0) + span.min(axis=0))
    distance = 2 * np.linalg.norm(np.ptp(span, axis=0))
    s.camera = camera("Overview", None, midpoint, Vector((7, -11, 6)).normalized() * distance, 1.0)
    basis = s.camera.rotation_euler.to_matrix()
    extent = (span - midpoint) @ np.asarray(basis)
    shift = 0.5 * (extent.max(axis=0) + extent.min(axis=0))
    s.camera.location += basis @ Vector((shift[0], shift[1], 0))
    width, height, _ = np.ptp(extent, axis=0)
    s.camera.data.ortho_scale = 1.12 * max(width + 0.085, (height + 0.085) * 16 / 9)
    s.camera.data.clip_end = max(100, 2 * distance)
    eff = take.tracks["Effector"][0]
    q = Quaternion((eff[6], *eff[3:6])).inverted()
    center = q @ Vector(take.tracks["PinholeAL_top"][0, :3] - eff[:3])
    camera("Inspect eye AL", bodies["Effector"], center, (0.2, -0.055, 0.046), 0.094)
    camera("Inspect the lift", bodies["Effector"], (-0.25, -0.25, 0), (-0.035, -0.115, 0.063), 0.11)
    s["inspection_mark_m"] = label
    for start in take.layout["cuts"][:-1]:
        s.timeline_markers.new("Step " + str(take.tracks["step"][start]), frame=start + 1)
    wav = directory / "motors.wav"
    sound = s.sequence_editor_create().strips.new_sound(
        "Shafts", str(wav), channel=1, frame_start=1
    )
    sound.sound.pack()
    errors = {}
    for frame in sorted(set([1, take.frames, (take.frames + 1) // 2])):
        errors[frame] = take.check_frame(frame, bodies, cords)
    (directory / "preview-checks.json").write_text(json.dumps(errors, indent=2))
    s.frame_set(1)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                view = area.spaces.active
                view.region_3d.view_perspective = "CAMERA"
                view.overlay.show_overlays = False
                view.shading.color_type = "MATERIAL"
                view.clip_start = 0.001
    bpy.ops.wm.save_as_mainfile(filepath=str(directory / "Inspection.blend"), compress=True)


if __name__ == "__main__":
    build(Path(sys.argv[sys.argv.index("--") + 1]).resolve())
