"""Recover the hardware of Cobalt and the surface finishes of Running gear."""

from pathlib import Path
import bpy as b, bmesh, json, math
from mathutils import Vector as V, Matrix

D = Path(__file__).resolve().parents[4] / "output/makers-hp5r/studio"
D.mkdir(parents=True, exist_ok=True)
d = b.data
s = b.context.scene
s.frame_set(1)
root = d.objects["Effector • rigid tool"]
keep = {root, *root.children_recursive}
spins = [o for o in s.objects if o.type == "EMPTY" and o.name.startswith(("Wheel", "Spool"))]
assert len(spins) == 37
for o in spins:
    keep.add(o)
    keep.update(o.children_recursive)
# The new tool gets its own barrel, heater bands and nozzle.
for o in root.children:
    radius = max(abs(o.location.x), abs(o.location.y))
    if (radius < 0.080 and o.location.z < 0.165) or (radius < 0.265 and o.location.z > 0.2075):
        keep.remove(o)
for o in keep:
    o.animation_data_clear()
    o.hide_viewport = False
    o.hide_render = False
    if o.data:
        o.data.animation_data_clear()
drop = [o for o in d.objects if o not in keep]
d.batch_remove(drop)
root.name = "Ash frame"
root.location = (0, 0, 0)
root.rotation_mode = "QUATERNION"
root.rotation_quaternion = (1, 0, 0, 0)
# Use the actual turned face maps and shoulder hardware finishes.
names = [
    "Polished rim",
    "Ground stainless",
    "A2 socket caps",
    "Anodised cheek",
    "Oil on birch",
    "Ivory alumina",
    "Iron oxide",
    "Seal",
    "Waxed braid",
]
with d.libraries.load(str(D / "../../filament/Running gear.blend"), link=False) as (source, dest):
    dest.materials = names.copy()
finish = dict(zip(names, dest.materials))


def assign(o, k):
    o.data.materials[0] = finish[k]


def bevel(o, bw):
    mod = o.modifiers.new("Broken edge", "BEVEL")
    mod.width = bw
    mod.segments = 3
    mod.limit_method = "ANGLE"
    mod.angle_limit = 0.64
    mod.harden_normals = True


def bar(a, z):
    a = V(a)
    z = V(z)
    mesh = d.meshes.new("Bridge")
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=((z - a).length + 0.0016, 0.004, 0.012), verts=bm.verts)
    bm.to_mesh(mesh)
    bm.free()
    o = d.objects.new("Return bridge", mesh)
    s.collection.objects.link(o)
    o.parent = root
    o.location = (a + z) * 0.5
    o.rotation_euler = (z - a).to_track_quat("X", "Z").to_euler()
    mesh.materials.append(finish["Anodised cheek"])
    bevel(o, 0.0002)


for o in list(root.children):
    if (
        o.name.startswith("Anodised cheek")
        and 0.043 < o.dimensions.x < 0.046
        and abs(o.location.z - 0.191) < 0.001
    ):
        # Keep the outer arm on its own side of the vertical return.
        i = 0 if abs(o.location.x) > abs(o.location.y) else 1
        if abs(o.location[1 - i]) > 0.241:
            a = o.location.copy()
            z = o.location.copy()
            a[i] = math.copysign(0.2675, a[i])
            z[i] = math.copysign(0.228, z[i])
            a[1 - i] = math.copysign(0.2544, a[1 - i])
            z[1 - i] = math.copysign(0.232, z[1 - i])
            elbow = a.copy()
            elbow[i] = math.copysign(0.255, elbow[i])
            bar(a, elbow)
            bar(elbow, z)
            d.objects.remove(o, do_unlink=True)
            continue
    if o.name.startswith(("M3 socket head", "M3 hex nut", "Axle bush", "M3 washer")):
        bevel(o, 0.000046)
    if o.name.startswith("M3 clearance") and o.modifiers:
        o.modifiers[0].segments = 4
    if o.name.startswith(("Oiled ash", "Birch cleats")):
        assign(o, "Oil on birch")
    if o.name.startswith("Oxide red nylon"):
        assign(o, "Iron oxide")
    if o.name.startswith("Polished zirconia"):
        assign(o, "Ivory alumina")
    if o.data and len(o.data.materials):
        name = o.data.materials[0].name
        if name in ["Anodised cheek", "A2 socket caps", "Ground stainless"]:
            assign(o, name)
for body in spins:
    body.rotation_mode = "QUATERNION"
    body.rotation_quaternion = (1, 0, 0, 0)
    body.location = (0, 0, 0)
    for o in body.children:
        if o.name.startswith("Turned sheave"):
            m = o.data
            if m.uv_layers.get("Pitch"):
                continue
            assign(o, "Ground stainless")
            m.materials.append(finish["Polished rim"])
            for poly in m.polygons:
                if poly.index // 60 in [0, 1, 2, 13, 14, 15]:
                    poly.material_index = 1
            uv = m.uv_layers.new(name="Pitch")
            for loop in m.loops:
                v = m.vertices[loop.vertex_index].co
                r = math.hypot(v.x, v.y)
                extra = max(0.0, min(0.00042, 0.00178 - abs(v.z))) if r > 0.00741 else 0
                uv.data[loop.index].uv = [a * (1 + extra / r) / 0.016 + 0.5 for a in v[:2]]
        if o.name.startswith("Outer race"):
            assign(o, "A2 socket caps")
            bevel(o, 0.000055)
        if o.name.startswith("Bearing seal"):
            assign(o, "Seal")
        if o.name.startswith("Inner race"):
            assign(o, "Ground stainless")
for o in list(d.objects):
    if o.data and hasattr(o.data, "materials"):
        for m in o.data.materials:
            if m and m.node_tree:
                m.node_tree.animation_data_clear()
objs = list(d.objects)
assert len([o for o in objs if o.name.startswith("Return bridge")]) == 16
print("Housing", len(objs), sum(1 for o in objs if "ceiling" in o), flush=True)
d.libraries.write(
    str(D / "Machine.blend"), set(objs) | set(finish.values()), fake_user=False, compress=True
)
