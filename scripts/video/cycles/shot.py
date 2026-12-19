"""Build the animated, packed Blender 5.3 HP5r macro study from the recorded take."""

import os
import sys
import math
import runpy
from pathlib import Path
import numpy as np
import bpy as B
from mathutils import Vector as V, Matrix
from math import sin, cos, pi

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "output/filament"
sys.path.insert(0, str(ROOT / "output/nocturne2"))
import davit

take = dict(np.load(OUT / "travel.npz"))
N = len(take["clock"])
B.ops.wm.read_factory_settings(use_empty=True)
d = B.data
s = B.context.scene
s.name = "HP5r  •  Running gear"
s.frame_start = 1
s.frame_end = N
s.render.fps = 24
s.render.engine = "CYCLES"
p = B.context.preferences.addons["cycles"].preferences
p.compute_device_type = "OPTIX"
p.refresh_devices()
for gpu in p.devices:
    gpu.use = gpu.type == "OPTIX"
print("Cycles devices", [(gpu.name, gpu.type, gpu.use) for gpu in p.devices], flush=True)
if not any(g.use for g in p.devices):
    raise RuntimeError("No OptiX GPU")
s.cycles.device = "GPU"
s.cycles.samples = int(os.getenv("SPP", "48"))
s.cycles.use_adaptive_sampling = True
s.cycles.adaptive_min_samples = min(16, s.cycles.samples)
s.cycles.adaptive_threshold = 0.026
s.cycles.use_denoising = True
s.cycles.denoiser = "OPENIMAGEDENOISE"
s.cycles.denoising_quality = "HIGH"
s.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
s.cycles.denoising_use_gpu = True
s.cycles.max_bounces = 5
s.cycles.diffuse_bounces = 2
s.cycles.glossy_bounces = 3
s.cycles.sample_clamp_indirect = 3.0
s.cycles.sample_clamp_direct = 18.0
s.cycles.use_animated_seed = False
s.render.use_persistent_data = True
s.render.resolution_x = 1920
s.render.resolution_y = 800
s.render.resolution_percentage = int(os.getenv("SIZE", "100"))
s.render.use_motion_blur = True
s.render.motion_blur_shutter = 0.082
s.render.motion_blur_position = "CENTER"
s.render.image_settings.file_format = "PNG"
s.render.image_settings.color_mode = "RGB"
s.render.image_settings.color_depth = "8"
s.render.image_settings.compression = 15
s.render.filepath = "//frames/gear-"
s.view_settings.view_transform = "AgX"
s.view_settings.look = "AgX - Medium High Contrast"
s.view_settings.exposure = -0.865
s.render.film_transparent = False


def obj(name, data=None, par=None):
    o = d.objects.new(name, data)
    s.collection.objects.link(o)
    o.parent = par
    if data is None:
        o.empty_display_size = 0.007
    return o


def mesh(name, pts, faces, ma, par=None, smooth=True):
    m = d.meshes.new(name)
    m.from_pydata(pts, [], faces)
    m.materials.append(ma)
    m.update()
    if smooth:
        m.polygons.foreach_set("use_smooth", np.ones(len(m.polygons), dtype=bool))
    return obj(name, m, par)


def bevel(o, amount):
    if amount:
        b = o.modifiers.new("Broken edge", "BEVEL")
        b.width = amount
        b.segments = 4
        b.harden_normals = True
        b.angle_limit = 0.62
    return o


def solid(pos, size, ma, par=None, be=0.00027, n=0):
    if n:
        r, h = size
        pts = [(r * cos(t * 2 * pi / n), r * sin(t * 2 * pi / n)) for t in range(n)]
    else:
        x, y, h = size
        pts = [(-x / 2, -y / 2), (x / 2, -y / 2), (x / 2, y / 2), (-x / 2, y / 2)]
    n = len(pts)
    v = [(x, y, z) for z in (-h / 2, h / 2) for x, y in pts]
    faces = [tuple(range(n - 1, -1, -1)), tuple(range(n, n * 2))] + [
        (k, (k + 1) % n, n + (k + 1) % n, n + k) for k in range(n)
    ]
    o = mesh(ma.name, v, faces, ma, par, False)
    o.location = pos
    if n > 12:
        for poly in list(o.data.polygons)[2:]:
            poly.use_smooth = True
    return bevel(o, min(min(size) * 0.21, be))


def cyl(pos, r, h, ma, par=None, n=64, be=0.00012):
    return solid(pos, (r, h), ma, par, be, n)


def beam(a, z, w, h, ma, par=None):
    if par is root and (w, h) == (0.004, 0.012):
        # The outer brace used to cut diagonally across the 13.5 mm
        # return. Reach the back of the cable plane before turning in.
        a, z = V(a), V(z)
        side = 1 if abs(a.x) > abs(a.y) else 0
        if a[side] < -0.25:
            elbow = a.copy()
            elbow[1 - side] = -0.255
            start = a.copy()
            start[1 - side] = -0.2675
            link = solid(
                (start + elbow) / 2, ((elbow - start).length + 0.0018, w, h), ma, par, 0.00018
            )
            link.rotation_euler = (elbow - start).to_track_quat("X", "Z").to_euler()
            a = elbow
    v = V(z) - V(a)
    o = solid((V(a) + V(z)) / 2, (v.length, w, h), ma, par, min(0.00017, 0.09 * min(w, h)))
    o.rotation_euler = v.to_track_quat("X", "Z").to_euler()
    return o


def ring(pos, major, minor, ma, parent=None, axis=(0, 0, 1)):
    na, nb = 88, 32
    v = []
    faces = []
    for i in range(na):
        a = 2 * pi * i / na
        for j in range(nb):
            b = 2 * pi * j / nb
            r = major + minor * cos(b)
            v.append((r * cos(a), r * sin(a), minor * sin(b)))
            faces.append(
                tuple((i + p) % na * nb + (j + q) % nb for p, q in ((0, 0), (1, 0), (1, 1), (0, 1)))
            )
    o = mesh(ma.name, v, faces, ma, parent)
    o.location = pos
    o.rotation_euler = V(axis).to_track_quat("Z", "Y").to_euler()
    return o


def mat(name, c, metal=0, rough=0.35):
    m = d.materials.new(name)
    m.use_nodes = True
    m.diffuse_color = (*c, 1)
    bs = m.node_tree.nodes.get("Principled BSDF").inputs
    bs["Base Color"].default_value = (*c, 1)
    bs["Metallic"].default_value = metal
    bs["Roughness"].default_value = rough
    return m


def graph(m):
    t = m.node_tree
    return t.nodes.new, t.links.new, t.nodes.get("Principled BSDF").inputs


def ramp(add, link, value, colors):
    n = add("ShaderNodeValToRGB")
    for el, (x, c) in zip(n.color_ramp.elements, colors):
        el.position = x
        el.color = (*c, 1)
    link(value, n.inputs[0])
    return n.outputs[0]


def coords(add, link, src, scale, op="MULTIPLY"):
    v = add("ShaderNodeVectorMath")
    v.operation = op
    link(src, v.inputs[0])
    v.inputs[1].default_value = scale
    return v.outputs[0]


def noise(add, link, uv, k, detail=2.2, distort=0.0):
    n = add("ShaderNodeTexNoise")
    link(uv, n.inputs["Vector"])
    n.inputs["Scale"].default_value = k
    n.inputs["Detail"].default_value = detail
    n.inputs["Distortion"].default_value = distort
    return n.outputs[0]


def finish(m, c, metal, rgh, scale, depth, contrast=0.34, coat=0.09):
    add, link, bs = graph(m)
    uv = add("ShaderNodeTexCoord").outputs["Object"]
    local = coords(add, link, uv, scale)
    stain = noise(add, link, local, 1, 3.8, 0.26)
    grain = noise(add, link, local, 7.4, 2.4, 0.15)
    link(
        ramp(
            add,
            link,
            stain,
            [(0.24, np.array(c) * (1 - contrast)), (0.77, np.array(c) * (1 + contrast))],
        ),
        bs["Base Color"],
    )
    link(
        ramp(add, link, grain, [(0.24, [rgh - 0.058] * 3), (0.77, [rgh + 0.062] * 3)]),
        bs["Roughness"],
    )
    bs["Metallic"].default_value = metal
    bs["Coat Weight"].default_value = coat
    bs["Coat Roughness"].default_value = 0.31
    b = add("ShaderNodeBump")
    b.inputs["Distance"].default_value = depth * 1e-6
    b.inputs["Strength"].default_value = 0.37
    link(grain, b.inputs["Height"])
    link(b.outputs[0], bs["Normal"])
    return m


def timber(name, c):
    m = mat(name, c)
    add, link, bs = graph(m)
    uv = add("ShaderNodeTexCoord").outputs["Object"]
    vel = coords(add, link, uv, (48, 495, 660))
    fig = noise(add, link, vel, 1.3, 4, 0.52)
    fine = noise(add, link, vel, 5.7, 3.3, 0.19)
    pore = noise(add, link, coords(add, link, uv, (1050, 4300, 4900)), 1.0, 2, 0.34)
    mul = add("ShaderNodeMath")
    mul.operation = "MULTIPLY"
    link(fig, mul.inputs[0])
    link(fine, mul.inputs[1])
    grain = ramp(
        add,
        link,
        mul.outputs[0],
        [(0.085, np.array(c) * [0.56, 0.44, 0.33]), (0.405, np.array(c) * [1.26, 1.25, 1.33])],
    )
    vessel = noise(add, link, coords(add, link, uv, (530, 2160, 3100)), 1.0, 1.4, 0.15)
    dark = ramp(add, link, vessel, [(0.23, (0.095, 0.055, 0.039)), (0.36, (1, 1, 1))])
    mix = add("ShaderNodeMixRGB")
    mix.blend_type = "MULTIPLY"
    mix.inputs[0].default_value = 0.89
    link(grain, mix.inputs[1])
    link(dark, mix.inputs[2])
    link(mix.outputs[0], bs["Base Color"])
    link(ramp(add, link, pore, [(0.3, (0.6,) * 3), (0.66, (0.30,) * 3)]), bs["Roughness"])
    last = None
    for v, depth in [(fine, 53), (pore, 79), (dark, 74)]:
        b = add("ShaderNodeBump")
        b.inputs["Strength"].default_value = 0.44
        b.inputs["Distance"].default_value = depth * 1e-6
        link(v, b.inputs["Height"])
        if last:
            link(last, b.inputs["Normal"])
        last = b.outputs[0]
    link(last, bs["Normal"])
    bs["Coat Weight"].default_value = 0.097
    bs["Coat Roughness"].default_value = 0.4
    return m


def mapped(m, spool=False):
    add, link, bs = graph(m)
    uv = add("ShaderNodeTexCoord").outputs["UV"]
    if spool:
        v = add("ShaderNodeVectorMath")
        v.operation = "ADD"
        link(uv, v.inputs[0])
        for frame, value in enumerate(take["travel52"], 1):
            v.inputs[1].default_value = (0, -value / 31.68, 0)
            v.inputs[1].keyframe_insert("default_value", frame=frame)
        uv = v.outputs[0]

    def tex(name, color=False):
        a = add("ShaderNodeTexImage")
        a.image = d.images.load(str(OUT / "maps" / (name + ".png")), check_existing=True)
        a.image.colorspace_settings.name = "sRGB" if color else "Non-Color"
        link(uv, a.inputs[0])
        return a.outputs[0]

    turning = m.name == "Polished rim"
    albedo = tex("turning" if turning else "flax", True)
    if m.name == "Marked braid":
        separate = add("ShaderNodeSeparateXYZ")
        link(uv, separate.inputs[0])

        def mathnode(op, x, y=None):
            n = add("ShaderNodeMath")
            n.operation = op
            link(x, n.inputs[0])
            if y is not None:
                if isinstance(y, float):
                    n.inputs[1].default_value = y
                else:
                    link(y, n.inputs[1])
            return n.outputs[0]

        fleck = noise(add, link, coords(add, link, uv, (19, 175, 1)), 2.3)
        v = mathnode("ADD", separate.outputs[1], mathnode("MULTIPLY", fleck, 0.012))
        a = mathnode("ABSOLUTE", mathnode("SUBTRACT", v, 0.134))
        b = mathnode("ABSOLUTE", mathnode("SUBTRACT", v, 0.161))
        dyed = mathnode(
            "MAXIMUM", mathnode("LESS_THAN", a, 0.012), mathnode("LESS_THAN", b, 0.0045)
        )
        ink = add("ShaderNodeMixRGB")
        ink.blend_type = "MULTIPLY"
        link(dyed, ink.inputs[0])
        link(albedo, ink.inputs[1])
        ink.inputs[2].default_value = (0.105, 0.12, 0.19, 1)
        albedo = ink.outputs[0]
    link(albedo, bs["Base Color"])
    link(tex("grit" if turning else "dressing"), bs["Roughness"])
    if turning:
        link(tex("oxide"), bs["Metallic"])
    n = add("ShaderNodeNormalMap")
    n.inputs["Strength"].default_value = 0.84 if turning else 1.15
    link(tex("toolmarks" if turning else "silk"), n.inputs["Color"])
    link(n.outputs[0], bs["Normal"])
    if not turning:
        bs["Sheen Weight"].default_value = 0.24
        bs["Sheen Roughness"].default_value = 0.42
        bs["Specular IOR Level"].default_value = 0.49
    return m


def texcoords(m, uv):
    layer = m.uv_layers.new(name="Pitch")
    layer.data.foreach_set("uv", np.asarray(uv, dtype="f").ravel())
    m.update()


ash = timber("Oil on birch", (0.66, 0.41, 0.226))
resin = finish(
    mat("Iron oxide", (0.3, 0.04, 0.01)),
    (0.20, 0.037, 0.019),
    0.02,
    0.52,
    (410, 410, 580),
    51,
    0.24,
)
steel = mat("Bright steel", (0.36, 0.38, 0.4), 0.9, 0.26)
black = mat("Black oxide", (0.02, 0.03, 0.044), 0.67, 0.33)
rub = mat("Seal", (0.012, 0.009, 0.007), 0, 0.41)
ceramic = finish(
    mat("Ivory alumina", (0.77, 0.64, 0.48)),
    (0.77, 0.64, 0.46),
    0.08,
    0.22,
    (110, 110, 110),
    2,
    0.09,
    0.38,
)
al = mat("Satin alloy", (0.5, 0.52, 0.56), 0.88, 0.27)
marked = mapped(mat("Marked braid", (0.74, 0.37, 0.075)))
gold = mapped(mat("Waxed braid", (0.74, 0.37, 0.075)))
returnline = mapped(mat("Return braid", (0.74, 0.37, 0.075)), True)
strand = mat("Spun flax", (0.76, 0.44, 0.155), 0, 0.29)
strand.node_tree.nodes.get("Principled BSDF").inputs["Sheen Weight"].default_value = 0.65
shield = mapped(mat("Polished rim", (0.47, 0.5, 0.5)))
root = obj("Effector")
root.rotation_mode = "QUATERNION"
for n in range(N):
    root.location = take["origin"][n]
    root.rotation_quaternion = take["attitude"][n]
    root.keyframe_insert("location", frame=n + 1)
    root.keyframe_insert("rotation_quaternion", frame=n + 1)

davit.setup(globals())
finish(davit.zinc, (0.45, 0.44, 0.428), 0.89, 0.242, (370, 370, 2650), 2.6, 0.12)
finish(davit.inox, (0.59, 0.589, 0.59), 0.93, 0.246, (510, 520, 1600), 5, 0.27)
finish(davit.cast, (0.05, 0.085, 0.134), 0.79, 0.325, (260, 1100, 1500), 4.3, 0.24)
davit.corner(-1, -1)
for o in root.children:
    o.location.z += 0.120
# The photograph crops the southwest corner. Only that corner is populated.
take["guides"] = take["guides"].copy()
davit.overhead()
for o in list(root.children):
    if o.location.x > 0 or o.location.y > 0:
        B.data.objects.remove(o, do_unlink=True)
for o in list(s.objects):
    if not o.parent and o.type == "MESH":
        d.objects.remove(o, do_unlink=True)
for z in (0.179, 0.204):
    solid((-0.2225, -0.2225, z), (0.051, 0.051, 0.006), ash, root, 0.00093)
solid((-0.22575, -0.22575, 0.192), (0.037, 0.037, 0.021), resin, root, 0.0036)
for a, b in [
    ((-0.225, -0.222, 0.192), (0.225, -0.222, 0.192)),
    ((-0.222, -0.225, 0.192), (-0.222, 0.225, 0.192)),
    ((-0.215, -0.215, 0.184), (-0.021, -0.021, 0.184)),
]:
    beam(a, b, 0.019, 0.019, ash, root)
for o in list(root.children):
    if o.name.startswith(("M3 socket head", "M3 hex nut", "Axle bush", "M3 washer")):
        bevel(o, 0.000046)
    if o.name.startswith("M3 clearance"):
        o.modifiers[0].segments = 4

# Clamp the inner race to the shoulder. Only the outer race, seal and
# sheave are on the spinning part. The initial finish angle is arbitrary.
angles = {9: 1.26, 11: 0.58, 52: 0.08, 54: 1.75, 59: 0.25, 60: 1.52}
wheels = {}
for i, phi in angles.items():
    c = take[f"center{i}"] * 0.001
    axis = V(take[f"axis{i}"]).normalized()
    x = V((0, 0, 1))
    y = axis.cross(x).normalized()

    holder = obj(f"Axle {i}", None, root)
    holder.location = c
    holder.rotation_euler = Matrix((x, y, axis)).transposed().to_euler()
    wheel = obj(f"Sheave {i}", None, holder)
    wheels[i] = wheel
    davit.sheave(wheel)
    for o in list(wheel.children):
        if o.name.startswith("Inner race"):
            o.parent = holder
        if o.name.startswith("Turned sheave"):
            m = o.data
            if len(m.materials) == 1:
                m.materials.append(shield)
                for poly in m.polygons:
                    if poly.index // 60 in [0, 1, 2, 13, 14, 15]:
                        poly.material_index = 1
                uv = []
                for l in m.loops:
                    v = m.vertices[l.vertex_index].co
                    r = math.hypot(v.x, v.y)
                    extra = max(0.0, min(0.00042, 0.00178 - abs(v.z))) if r > 0.00741 else 0
                    uv.append([a * (1 + extra / r) / 0.016 + 0.5 for a in v[:2]])
                texcoords(m, uv)
        if o.name.startswith("Outer race"):
            bevel(o, 0.000055)
    for frame, angle in enumerate(take[f"angle{i}"], 1):
        wheel.rotation_euler.z = phi + angle
        wheel.keyframe_insert("rotation_euler", index=2, frame=frame)


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def shape(o, coords):
    # Sparse animation curves on relative shape keys keep the saved blend
    # scrub-able with scripts disabled. Adjacent poses drive deformation blur.
    o.shape_key_add(name="Basis", from_mix=False)
    for k in range(1, len(coords)):
        key = o.shape_key_add(name=f"Pose {k+1:02}", from_mix=False)
        key.data.foreach_set("co", np.asarray(coords[k], dtype="f").ravel())
        for frame, value in [(k, 0.0), (k + 1, 1.0), (k + 2, 0.0)]:
            key.value = value
            key.keyframe_insert("value", frame=frame)
    o.data.update()
    o.cycles.use_deform_motion = True


def cord(i, ma, na):
    path = take[f"path{i}"].astype(float)
    arc = take[f"s{i}"].astype(float)
    t = unit(np.gradient(path, axis=1))
    # Project each wheel axle into the cross section. The moving weave
    # follows the same material point through both bends, without twisting.
    ax = np.array(take[f"axis{i}"])
    a = unit(ax - t * (t @ ax)[:, :, None])
    b = np.cross(t, a)
    ang = np.arange(na) * 2 * pi / na
    u = ang[None, :] / (2 * pi)
    phase = arc[:, None] / 31.68 + (i % 7) * 0.16
    rad = (
        0.761
        + 0.0095 * np.cos((4 * u + 16 * phase) * 2 * pi)
        + 0.0095 * np.cos((4 * u - 16 * phase) * 2 * pi)
    )
    if i == 52:
        rad = np.full_like(rad, 0.772)

    def frame(n):
        co = path[n, :, None, :] + rad[..., None] * (
            np.cos(ang)[:, None] * a[n, :, None, :] + np.sin(ang)[:, None] * b[n, :, None, :]
        )
        return (co * 0.001).reshape((-1, 3)).astype("f")

    rows = np.arange(len(arc) - 1)[:, None]
    col = np.arange(na)[None, :]
    corners = [(0, 0), (1, 0), (1, 1), (0, 1)]
    faces = np.stack([(rows + y) * na + (col + x) % na for x, y in corners], -1).reshape(-1, 4)
    o = mesh(f"Travelling cord {i}", frame(0), faces, ma, root)
    uv = np.zeros((len(rows), na, 4, 2), dtype="f")
    for corner, (x, y) in enumerate(corners):
        uv[:, :, corner, 0] = (col + x) / na
        uv[:, :, corner, 1] = phase[y : y + len(rows)]
    texcoords(o.data, uv)
    shape(o, [frame(k) for k in range(N)])
    if i != 52:
        # A few raised filaments travel with their parent yarn. Limit the
        # envelope to 0.836 mm even on the inside of a sheave.
        rng = np.random.default_rng(i)
        nf = 380 if i == 9 else 155
        j = np.arange(8)
        start = rng.integers(
            np.searchsorted(arc, -109 if i == 9 else -53), np.searchsorted(arc, 80), size=nf
        )
        ix = start[:, None] + j
        angle = (
            rng.uniform(-pi, pi, size=(nf, 1))
            + rng.choice([-1, 1], (nf, 1)) * rng.uniform(0.016, 0.14, (nf, 1)) * j
        )
        rr = 0.713 + rng.uniform(0.072, 0.11, (nf, 1)) * np.sin(j * pi / 7)
        side = np.arange(4) * pi / 2

        def raised(n):
            radial = a[n, ix] * np.cos(angle[..., None]) + b[n, ix] * np.sin(angle[..., None])
            across = np.cross(t[n, ix], radial)
            # The nap lies down in the groove. Keep the raised fibres
            # inside the same radius as the cord at the pitch circle.
            dist = np.minimum.reduce(
                [
                    np.linalg.norm(path[n, ix] - take[f"center{wheel}"], axis=2)
                    for wheel in ((9, 11) if i == 9 else (i,))
                ]
            )
            envelope = 0.753 + 0.071 * np.clip((dist - 7.5) / 2.0, 0, 1)
            ctr = path[n, ix] + radial * np.minimum(rr, envelope)[..., None]
            co = ctr[:, :, None, :] + 0.012 * (
                radial[:, :, None, :] * np.cos(side)[:, None]
                + across[:, :, None, :] * np.sin(side)[:, None]
            )
            return (co * 0.001).reshape((-1, 3)).astype("f")

        first = np.arange(nf)[:, None, None] * 32 + np.arange(7)[None, :, None] * 4
        indices = np.stack([first + 4 * y + (np.arange(4) + x) % 4 for x, y in corners], -1)
        fibers = mesh(f"Loose fibre {i}", raised(0), indices.reshape(-1, 4), strand, root)
        shape(fibers, [raised(k) for k in range(N)])
    print("Cord", i, len(o.data.vertices), "vertices", flush=True)


for i in [9, 59, 60, 52]:
    cord(i, returnline if i == 52 else marked if i == 9 else gold, 12 if i == 52 else 20)

# Distant lengths from the other anchors provide depth cues behind the bracket.
far = mat("Distant waxed cord", (0.54, 0.229, 0.062), 0.06, 0.5)
for k, frame in enumerate(take["far"][0]):
    if k not in (4, 5, 6, 7):
        continue
    cu = d.curves.new("Distant length", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = 0.00078
    cu.bevel_resolution = 2
    cu.materials.append(far)
    o = obj("Background cord", cu, root)
    spl = cu.splines.new("POLY")
    spl.points.add(len(frame) - 1)
    for j in range(0, N, 4):
        for pt, p0 in zip(spl.points, take["far"][j, k] * 0.001):
            pt.co = (*p0, 1.0)
            pt.keyframe_insert("co", frame=j + 1)


def area(name, pos, at, power, color, sx, sy):
    l = d.lights.new(name, "AREA")
    l.energy = power
    l.color = color
    l.shape = "RECTANGLE"
    l.size = sx
    l.size_y = sy
    o = obj(name, l)
    o.location = pos
    o.rotation_euler = (V(at) - V(pos)).to_track_quat("-Z", "Y").to_euler()
    return o


world = s.world = d.worlds.new("Studio • Poly Haven")
world.use_nodes = True
nodes = world.node_tree.nodes
link = world.node_tree.links.new
sky = nodes.new("ShaderNodeTexEnvironment")
source = Path(B.utils.system_resource("DATAFILES")) / "studiolights/world/studio.exr"
sky.image = d.images.load(str(source))
link(sky.outputs[0], nodes.get("Background").inputs[0])
nodes.get("Background").inputs[1].default_value = 0.12
center = V((-0.299, -0.727, 0.213))


def lamp(name, offset, watt, color, width, height):
    return area(name, center + V(offset), center, watt, color, width, height)


lamp("Kicker", (-0.21, 0.39, 0.165), 1.85, (1, 0.74, 0.535), 0.58, 0.035)
lamp("Rim card", (0.45, 0.32, -0.095), 0.28, (1, 0.8, 0.58), 0.14, 0.017)
lamp("Edge reflection", (0.52, -0.17, 0.071), 0.43, (0.79, 0.88, 1), 0.023, 0.285)
lamp("Window • warm silk", (0.014, -0.425, 0.49), 7.4, (1, 0.667, 0.43), 0.51, 0.145)
lamp("Strip • back edge", (-0.34, 0.23, 0.47), 11.7, (1, 0.70, 0.44), 0.6, 0.062)
lamp("Cool card • steel", (0.51, 0.21, 0.23), 1.65, (0.54, 0.71, 1), 0.1, 0.52)
lamp("Rake • weave", (-0.42, -0.31, 0.15), 2.3, (1, 0.54, 0.243), 0.053, 0.37)
lamp("Short strip", (0.29, 0.322, -0.031), 0.49, (1, 0.94, 0.88), 0.12, 0.032)
lamp("Cool diffusion", (0.39, -0.62, 0.029), 1.21, (0.65, 0.795, 1), 0.43, 0.087)
lamp("Bench bounce", (0.47, -0.15, -0.14), 0.29, (0.8, 0.85, 1), 0.36, 0.025)
deck = finish(
    mat("Worktop", (0.012, 0.009, 0.008)), (0.016, 0.011, 0.008), 0.07, 0.6, (1, 25, 76), 130, 0.46
)
solid((0, 0, -0.071), (9, 9, 0.12), deck, None, 0)
solid((-2, 0, 0.54), (0.1, 7, 3), black, None, 0)
solid((0, 2, 0.54), (7, 0.1, 3), black, None, 0)
cam = s.camera = obj("HP5r close-up", d.cameras.new("Macro"), root)
cam.data.clip_start = 0.005
cam.data.clip_end = 8.0
cam.data.lens = 64.0
cam.data.sensor_width = 36
cam.data.dof.use_dof = True
cam.data.dof.aperture_fstop = 59.0
cam.data.dof.aperture_blades = 9
for n in range(N):
    f = n / (N - 1)
    az = math.radians(float(os.getenv("AZ", "60")) + float(os.getenv("SWEEP", "3.75")) * f)
    dist = 0.231 - 0.009 * f
    target = V((-0.251, -0.2675, 0.214))
    delta = V((dist * cos(az), -dist * sin(az), 0.056 + 0.011 * f))
    cam.location = target + delta
    cam.rotation_euler = (-delta).to_track_quat("-Z", "Y").to_euler()
    cam.data.dof.focus_distance = delta.length - 0.013
    for attr in ["location", "rotation_euler"]:
        cam.keyframe_insert(attr, frame=n + 1)
    cam.data.dof.keyframe_insert("focus_distance", frame=n + 1)
# Linear keys give a centred shutter an actual velocity at every sample.
for act in d.actions:
    for layer in act.layers:
        for strip in layer.strips:
            for bag in strip.channelbags:
                for channel in bag.fcurves:
                    for key in channel.keyframe_points:
                        key.interpolation = "LINEAR"

tree = s.compositing_node_group = d.node_groups.new("Print finish", "CompositorNodeTree")
tree.interface.new_socket(name="Image", in_out="OUTPUT", socket_type="NodeSocketColor")
nodes = tree.nodes
link = tree.links.new
rl = nodes.new("CompositorNodeRLayers")
sat = nodes.new("CompositorNodeHueSat")
sat.inputs["Saturation"].default_value = 1.006
link(rl.outputs["Image"], sat.inputs["Image"])
glow = nodes.new("CompositorNodeGlare")
glow.inputs["Type"].default_value = "Fog Glow"
glow.inputs["Threshold"].default_value = 3.8
glow.inputs["Strength"].default_value = 0.035
glow.inputs["Size"].default_value = 0.18
link(sat.outputs[0], glow.inputs["Image"])
end = nodes.new("NodeGroupOutput")
link(glow.outputs[0], end.inputs[0])
for j, node in enumerate([rl, sat, glow, end]):
    node.location = (j * 275, 0)
s.frame_set(1)
B.context.view_layer.update()
for screen in d.screens:
    for area_ in screen.areas:
        if area_.type == "VIEW_3D":
            area_.spaces.active.region_3d.view_perspective = "CAMERA"
            area_.spaces.active.overlay.show_overlays = False
            area_.spaces.active.shading.color_type = "MATERIAL"
if os.getenv("CHECK"):
    runpy.run_path(str(Path(__file__).with_name("check.py")))
    s.frame_set(1)
if os.getenv("SAVE"):
    B.ops.file.pack_all()
    B.ops.wm.save_as_mainfile(filepath=str(OUT / "Running gear.blend"), compress=True)
for arg in sys.argv[sys.argv.index("--") + 1 :]:
    for k in (
        [int(arg)] if "-" not in arg else range(int(arg.split("-")[0]), int(arg.split("-")[1]) + 1)
    ):
        s.frame_set(k)
        s.render.filepath = str(OUT / (os.getenv("PLATE", "frames/gear-") + f"{k:04d}.png"))
        B.ops.render.render(write_still=True)
