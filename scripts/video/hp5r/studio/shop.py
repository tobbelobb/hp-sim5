"""Selected geometry and wet polymer routines from Makers Cycles."""

import bpy as b, os, sys, json, time, random, warnings
from math import *
from mathutils import Vector as V, Matrix as M, Quaternion as Q
from mathutils.geometry import tessellate_polygon
from pathlib import Path
import numpy as np
from functools import lru_cache

warnings.simplefilter("ignore", DeprecationWarning)
d = b.data
s = b.context.scene
cam = s.camera
R = random.Random(920)
O = V((0, 0, 0))
X = V((1, 0, 0))
Y = V((0, 1, 0))
Z = V((0, 0, 1))
I = M.Identity(3)
sg = (-1, 1)
bright = d.materials["Turned aluminium"]


def clamp(t, a=0, b=1):
    return min(b, max(a, t))


def ease(t, a=0, b=1):
    t = clamp((t - a) / (b - a))
    return t * t * (3 - 2 * t)


def flow(u):
    return 0.65 * u + 0.35 * ease(u)


def lerp(a, b, t):
    return a + (b - a) * t


def polar(a, r=1, z=0):
    return V((r * cos(a), r * sin(a), z))


def rx(a):
    return M.Rotation(a, 3, "X")


def ry(a):
    return M.Rotation(a, 3, "Y")


def rz(a):
    return M.Rotation(a, 3, "Z")


def circle(n):
    return (tau * j / n for j in range(n))


def seq(n):
    return (j / n for j in range(n + 1))


def new(k, data=None, parent=None, loc=O, A=I):
    o = d.objects.new(k, data)
    s.collection.objects.link(o)
    o.parent = parent
    o.location = loc
    o.rotation_euler = A.to_euler()
    if data is None:
        o.empty_display_size = 0.06
    return o


def group(k, loc=O, A=I, parent=None):
    return new(k, None, parent, loc, A)


def key(o, f, *props):
    for p in props:
        o.keyframe_insert(p, frame=int(f) + 1)


def visible(ob, start=0, end=350, children=True):
    if start == 0 and end == 350:
        return
    for o in [ob, *ob.children_recursive] if children else [ob]:
        for f, h in [(0, start > 0), (start, False), (end, True)]:
            if f >= 350:
                continue
            o.hide_render = o.hide_viewport = h
            key(o, f, "hide_render", "hide_viewport")


def marker(title, f):
    s.timeline_markers.new(title, frame=f + 1)


def aim(o, v):
    o.rotation_euler = V(v).to_track_quat("-Z", "Y").to_euler()


def camera(f, at, target, lens=45, fstop=8, focus=None, shift=0):
    cam.location = at
    aim(cam, V(target) - V(at))
    c = cam.data
    c.lens = lens
    c.shift_y = shift
    c.dof.focus_distance = (V(target if focus is None else focus) - V(at)).length
    c.dof.aperture_fstop = fstop
    key(cam, f, "location", "rotation_euler")
    key(c, f, "lens", "dof.focus_distance", "dof.aperture_fstop", "shift_y")


def view(f, target, width, bearing=28, elev=22, lens=48, ap=8, focus=None, shift=0):
    t = V(target)
    r = width * lens / 36
    p = t + rz(radians(bearing)) @ rx(-radians(elev)) @ (-Y) * r
    camera(f, p, t, lens, ap, focus, shift)


def light(k, kind, h, power, loc, size, dir=None, parent=None, shadows=True):
    l = d.lights.new(k, kind)
    l.energy = power
    l.color = col(h)
    l.use_shadow = shadows
    o = new(k, l, parent, loc)
    if kind == "SUN":
        l.angle = size
    elif kind == "AREA":
        l.shape = "DISK"
        l.size = size
    else:
        l.shadow_soft_size = size
    if dir is not None:
        aim(o, dir)
    return o


def panel(at, tgt, h, energy, size, parent=None, shadows=True):
    return light("Softbox", "AREA", h, energy, at, size, V(tgt) - V(at), parent, shadows)


def col(h):
    if type(h) != str:
        return h
    return tuple(((int(h[i : i + 2], 16) / 255 + 0.055) / 1.055) ** 2.4 for i in [0, 2, 4])


def node(k, **kw):
    x = tree.nodes.new("ShaderNode" + k)
    for key, v in kw.items():
        setattr(x, key, v)
    return x


def wire(a, x, k):
    if isinstance(a, b.types.NodeSocket):
        tree.links.new(a, x.inputs[k])
    else:
        x.inputs[k].default_value = a


def n(k, *args, **kw):
    x = node(k, **kw)
    for j, v in enumerate(args):
        if v is not None:
            wire(v, x, j)
    return x.outputs[0] if x.outputs else None


def noise(vec, scale, detail=3, rough=0.57):
    x = node("TexNoise")
    wire(vec, x, 0)
    wire(scale, x, "Scale")
    wire(detail, x, "Detail")
    wire(rough, x, "Roughness")
    return x.outputs[0]


def mix(t, a, b):
    return n("MixRGB", t, a, b)


def vm(q, k):
    return n(
        "VectorMath",
        q[:3] if type(q) == tuple else q,
        k if isinstance(k, (tuple, b.types.NodeSocket)) else (k, k, k),
        operation="MULTIPLY",
    )


def mul(q, k):
    return n("Math", q, k, operation="MULTIPLY")


def add(q, k):
    return n("Math", q, k, operation="ADD")


def surf(k, h, rough=0.42, metal=0, emit=0, grit=0, texkey="", scale=1, grain=None, rib=0, coat=0):
    global tree
    m = d.materials.new(k)
    m.use_nodes = True
    tree = m.node_tree
    tree.nodes.clear()
    bs = node("BsdfPrincipled")
    n("OutputMaterial", bs.outputs[0])
    loc = node("TexCoord").outputs["Object"]
    a = (*col(h), 1)
    m.diffuse_color = a
    wire(rough, bs, "Roughness")
    wire(metal, bs, "Metallic")
    wire(coat, bs, "Coat Weight")
    if emit:
        wire(a, bs, "Emission Color")
        wire(emit, bs, "Emission Strength")
    if texkey:
        tx = n(
            "TexImage", vm(loc, scale), image=tex(texkey), projection="BOX", projection_blend=0.23
        )
        if texkey == "wood_floor":
            tx = mix(0.40, tx, n("RGBToBW", tx))
        a = vm(tx, tuple(2.4 * i for i in col(h)))
    bump = None
    if grain:
        q = noise(vm(loc, grain), 1, 3)
        a = vm(a, add(0.37, mul(1.13, q)))
        bump = q
        dist = 0.0014
    if grit:
        q = noise(loc, grit, 4)
        a = vm(a, add(0.63, mul(0.74, q)))
        wire(add(rough - 0.09, mul(0.18, q)), bs, "Roughness")
        bump = q
        dist = 0.065 / grit
    if rib:
        z = node("SeparateXYZ")
        wire(loc, z, 0)
        q = n("Math", mul(z.outputs[2], tau / rib), operation="COSINE")
        a = vm(a, add(0.95, mul(0.062, q)))
        bump = q
        dist = rib * 0.135
    if bump is not None:
        bn = node("Bump")
        wire(bump, bn, "Height")
        wire(0.31, bn, "Strength")
        wire(dist, bn, "Distance")
        wire(bn.outputs[0], bs, "Normal")
    wire(a, bs, "Base Color")
    return m


class Batch:
    def __init__(self):
        self.v = []
        self.f = []
        self.mat = {}
        self.mi = []
        self.sm = []

    def mesh(self, vs, fs, m, smooth=False):
        l = len(self.v)
        self.v.extend(vs)
        ix = self.mat.setdefault(m, len(self.mat))
        for f in fs:
            self.f.append(tuple(i + l for i in f))
            self.mi.append(ix)
            self.sm.append(smooth)

    def box(self, p, size, m, A=I):
        a, b, c = [v * k * 0.5 for v, k in zip(A.col, size)]
        p = V(p)
        self.mesh(
            [
                p - a - b - c,
                p + a - b - c,
                p + a + b - c,
                p - a + b - c,
                p - a - b + c,
                p + a - b + c,
                p + a + b + c,
                p - a + b + c,
            ],
            [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)],
            m,
        )

    def beam(self, a, b, w, h, m):
        a, b = V(a), V(b)
        self.box(
            (a + b) * 0.5, (w, h, (b - a).length), m, (b - a).to_track_quat("Z", "Y").to_matrix()
        )

    def cylinder(self, a, b, r, m, N=24, r2=None):
        a, b = V(a), V(b)
        v = b - a
        U = v.orthogonal().normalized()
        W = v.normalized().cross(U)
        ring = [U * cos(j * tau / N) + W * sin(j * tau / N) for j in range(N)]
        if r2 is None:
            r2 = r
        vs = [a + r * u for u in ring] + [b + r2 * u for u in ring]
        self.mesh(
            vs,
            [(j, (j + 1) % N, (j + 1) % N + N, j + N) for j in range(N)]
            + [tuple(reversed(range(N))), tuple(range(N, 2 * N))],
            m,
            N > 8,
        )
        self.sm[-2:] = [False, False]

    def cyl(self, p, r, h, m, axis=Z, N=24, r2=None):
        self.cylinder(V(p) - axis * h * 0.5, V(p) + axis * h * 0.5, r, m, N, r2)

    def tube(self, ps, r, m, N=8, loop=False):
        ps = list(map(V, ps))
        L = len(ps)
        vertices = []
        faces = []
        for j, pt in enumerate(ps):
            w = (
                ps[(j + 1) % L if loop else min(j + 1, L - 1)] - ps[j - 1 if loop or j else 0]
            ).normalized()
            u = w.orthogonal().normalized() if not j else (u - w * u.dot(w)).normalized()
            v = w.cross(u)
            vertices.extend(
                pt + r * (u * cos(k * tau / N) + v * sin(k * tau / N)) for k in range(N)
            )
            if j or loop:
                q = (j - 1) % L
                faces.extend(
                    (q * N + k, q * N + (k + 1) % N, j * N + (k + 1) % N, j * N + k)
                    for k in range(N)
                )
        self.mesh(vertices, faces, m, True)

    def ring(self, p, r, w, m, axis=Z, N=48):
        a = axis.orthogonal().normalized()
        b = axis.cross(a)
        self.tube(
            [V(p) + r * (a * cos(t) + b * sin(t)) for t in (tau * j / N for j in range(N))],
            w,
            m,
            8,
            True,
        )

    def finish(self, k, parent=None, bev=0, loc=O):
        mesh = d.meshes.new(k)
        mesh.from_pydata(self.v, [], self.f)
        for m in self.mat:
            mesh.materials.append(m)
        mesh.polygons.foreach_set("material_index", np.array(self.mi, dtype=np.int32))
        mesh.polygons.foreach_set("use_smooth", np.array(self.sm, dtype=bool))
        mesh.update()
        o = new(k, mesh, parent)
        o.location = loc
        if bev:
            mod = o.modifiers.new("machined edges", "BEVEL")
            mod.width = bev
            mod.segments = 3
            mod.limit_method = "ANGLE"
            mod.angle_limit = 0.64
            mod.harden_normals = True
        self.__init__()
        return o

    def ell(self, p, rad, m, A=I, N=20, H=12):
        self.skin(
            [
                [
                    V(p)
                    + A
                    @ V(
                        (
                            rad[0] * cos(a) * sin(t * pi),
                            rad[1] * sin(a) * sin(t * pi),
                            -rad[2] * cos(t * pi),
                        )
                    )
                    for a in circle(N)
                ]
                for t in seq(H)
            ],
            m,
            True,
        )

    def skin(self, rows, m, closed=True, smooth=True, ends=False):
        rows = [list(r) for r in rows]
        h = len(rows)
        n = len(rows[0])
        assert all(len(r) == n for r in rows)
        faces = [
            (i * n + j, i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j)
            for i in range(h - 1)
            for j in range(n if closed else n - 1)
        ]
        if ends:
            faces.extend([tuple(reversed(range(n))), tuple(range((h - 1) * n, h * n))])
        self.mesh([v for row in rows for v in row], faces, m, smooth)
        if ends:
            self.sm[-2:] = [False, False]

    def profile(self, outline, z0, z1, m, A=I, loc=O):
        ps = [V((u[0], u[1], 0)) for u in outline]
        if sum(p.cross(q).z for p, q in zip(ps, ps[1:] + ps[:1])) < 0:
            ps.reverse()
        n = len(ps)
        faces = [(j, (j + 1) % n, n + (j + 1) % n, n + j) for j in range(n)]
        for f in tessellate_polygon([ps]):
            faces.extend([tuple(reversed(f)), tuple(n + j for j in f)])
        self.mesh([V(loc) + A @ (p + z * Z) for z in (z0, z1) for p in ps], faces, m)

    def ribbon(self, ps, w, h, m, loop=True, A=I, loc=O):
        ps = list(map(V, ps))
        L = len(ps)
        rows = []
        for j, p in enumerate(ps):
            t = (
                ps[(j + 1) % L if loop else min(j + 1, L - 1)] - ps[j - 1 if loop or j else 0]
            ).normalized()
            side = t.cross(Z).normalized()
            half = 0.5 * (w(j / L) if callable(w) else w) * side
            rows.append(
                [
                    V(loc) + A @ (p + v * half + k * Z * h * 0.5)
                    for v, k in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
                ]
            )
        if loop:
            rows.append(rows[0])
        self.skin(rows, m, True, False, not loop)

    def bolts(self, p, rad, size, axis=Z, count=6, mat=bright):
        u = axis.orthogonal().normalized()
        v = axis.cross(u)
        for t in circle(count):
            pos = V(p) + rad * (u * cos(t) + v * sin(t))
            self.cyl(pos, size, size * 0.8, mat, axis, 6)

    def plate(self, p, size, r, mat, A=I):
        self.profile(roundrect(size[0], size[1], r, 6), -size[2] / 2, size[2] / 2, mat, A, p)


def roundrect(w, h, r, N=8, z=0):
    return [
        V((sx * (w / 2 - r), sy * (h / 2 - r), z)) + polar((i + t) * pi / 2, r)
        for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)])
        for t in seq(N)
    ]


def oval(x, y, z=0, N=96, power=1, phase=0):
    def sp(v):
        return copysign(abs(v) ** power, v)

    return [V((x * sp(cos(t + phase)), y * sp(sin(t + phase)), z)) for t in circle(N)]


def smoothpath(ps, sub=6, loop=True):
    p = list(map(V, ps))
    v = p[-1:] + p + p[:2] if loop else p[:1] + p + p[-1:]
    out = []
    for a, x, y, c in zip(v, v[1:], v[2:], v[3:]):
        for j in range(sub):
            t = j / sub
            out.append(
                x
                + 0.5 * t * (y - a + t * (2 * a - 5 * x + 4 * y - c + t * (3 * x - 3 * y + c - a)))
            )
    if not loop:
        out.append(p[-1])
    return out


def move(ps, p=O, A=I):
    return [V(p) + A @ V(v) for v in ps]


def curve(ps, r, m, title, parent=None, closed=False):
    c = d.curves.new(title, "CURVE")
    c.dimensions = "3D"
    c.resolution_u = 1
    c.bevel_depth = r
    c.bevel_resolution = 3
    c.use_fill_caps = True
    u = c.splines.new("POLY")
    u.points.add(len(ps) - 1)
    u.use_cyclic_u = closed
    u.points.foreach_set("co", np.c_[np.array(ps), np.ones(len(ps))].astype("f").ravel())
    c.materials.append(m)
    return new(title, c, parent)


def shot(start, end):
    for f in range(start, end):
        yield f, flow((f - start) / (end - start - 1))


def solve_bed(xyz, r, ignored):
    # Query the already printed workpiece at three points across each extrusion.
    from mathutils.bvhtree import BVHTree

    gr = b.context.evaluated_depsgraph_get()
    tangent = np.gradient(xyz, axis=0)
    right = np.cross(tangent, [0.0, 0.0, 1.0])
    right /= np.maximum(1.0e-8, np.linalg.norm(right, axis=1)[:, None])
    origins = (xyz + np.array((0, 0, 1.1 * r)))[:, None, :] + right[:, None, :] * np.array(
        [-0.62, 0, 0.62]
    )[None, :, None] * r
    origins = origins.reshape(-1, 3)
    gaps = np.full(len(origins), 4.1 * r)
    low, high = xyz.min(0) - 3.4 * r, xyz.max(0) + 1.2 * r
    for ob in s.objects:
        if ob.type != "MESH" or ob.hide_render or ob in ignored:
            continue
        mat = ob.matrix_world
        box = np.array([mat @ V(x) for x in ob.bound_box])
        lo = box.min(0)
        hi = box.max(0)
        if (hi < low).any() or (lo > high).any():
            continue
        inv = mat.inverted_safe()
        v = inv.to_3x3() @ (-Z)
        tree = BVHTree.FromObject(ob, gr)
        mask = ((origins >= lo) & (origins <= hi + [0, 0, 4.1 * r])).all(1)
        for i in np.where(mask)[0]:
            hit = tree.ray_cast(inv @ V(origins[i]), v, gaps[i] * v.length)
            if hit[0] is not None:
                gaps[i] = min(gaps[i], hit[3] / v.length)
    return gaps.reshape(-1, 3) / r - 1.1


def relax(nm, rig, o, xyz, ticks, ndx, a, b, ft, travel, r, ignored):
    # A one-mode gravitational creep model. Scale stress by the layer height.
    # Integrate the exponentially declining fluidity of the cooling extrudate.
    # The underlayer limits compression. At an overhang the unsupported side
    # pulls lower. Smooth over the molten contact patch, roughly two radii.
    s.frame_set(a + 1)
    bed = solve_bed(xyz, r, ignored)
    wet = nm in ("record", "dome", "chair")
    cold = nm in ("open", "bike", "pack", "skate", "family")
    rho = 1780.0 if wet else 1160.0
    eta = 1090.0 if wet else (940.0 if cold else 730.0)
    cool = 1.5 if wet else (0.72 if cold else 0.94)
    spread = 1.12 if wet else 1.0
    # Effective section compliance at nominal machine scale. The illustrative
    # viscosity and layer sizes scale together on the large installations.
    viscosity = eta * (r / 0.006)
    sigma = rho * 9.81 * (2 * r)
    weight = np.array([0.23, 0.54, 0.23])
    back = np.clip((bed - 0.36) / 1.07, 0.0, 1.0) @ weight
    free = np.clip((bed - 0.85) / 0.62, 0.0, 1.0) @ weight
    x, y, z = xyz.T / r
    mobility = (
        (0.61 + 0.82 * back + 1.05 * free)
        * spread
        * (1 + 0.075 * np.sin(x * 0.71 + z * 0.91) * np.cos(y * 0.68 - 0.2))
    )
    creep = (sigma * cool / viscosity) * mobility
    depth = np.minimum(creep, np.clip((bed @ weight) * 0.32, 0.052, 0.56))

    def smooth(v):
        for _ in range(5):
            v = np.convolve(np.pad(v, (1, 1), mode="edge"), [0.23, 0.54, 0.23], "valid")
        return v

    depth = smooth(depth)
    bias = smooth(np.clip(bed[:, 2] - bed[:, 0], -1, 1))
    tangent = np.gradient(xyz, axis=0)
    right = np.cross(tangent, [0.0, 0.0, 1.0])
    right /= np.maximum(1.0e-8, np.linalg.norm(right, axis=1)[:, None])
    flowerr = 0.021 * np.cos(0.49 * x - 0.34 * y + 0.53 * z) + 0.011 * np.sin(0.92 * y + 0.72 * x)
    # Curves remain fully editable even after freezing the solver result.
    o.shape_key_add(name="Uncompressed", from_mix=False)
    o.data.shape_keys.use_relative = False
    peak = 0
    contact = 0
    points = o.data.splines[0].points
    sk = None
    after = np.clip(np.median(np.diff(ft)), 0.04, 0.22)
    for f in range(a, min(b + 25, s.frame_end)):
        now = ft[f - a] if f < b else ft[-1] + after * (f - b + 1)
        age = np.maximum(0, now - ticks)
        phase = -np.expm1(-age / cool)
        drop = depth * phase
        if f < b:
            drop[ndx[f - a]] = 0.0
            contact = max(contact, abs(drop[ndx[f - a]] * r))
        peak = max(peak, float(drop.max()))
        pos = xyz + right * (bias * 0.31 * drop * r)[:, None]
        pos[:, 2] -= r * drop
        swell = 1.0 - 0.094 * np.exp(-age / 0.082) + flowerr * phase + 0.33 * drop
        sk = o.shape_key_add(name="Relaxation %03d" % f, from_mix=False)
        sk.data.foreach_set("co", pos.astype("f").ravel())
        sk.data.foreach_set("radius", swell.astype("f"))
        o.data.shape_keys.eval_time = sk.frame
        key(o.data.shape_keys, f, "eval_time")
    o["model"] = "Exponential cooling / gravity / raycast support"
    o["max_drop_m"] = peak * r
    return dict(
        rig=rig.id,
        start=a,
        end=b,
        radius=r,
        material=o.data.materials[0].name,
        points=len(xyz),
        path_m=float(travel),
        cooling_s=cool,
        viscosity_Pa_s=viscosity,
        density_kg_m3=rho,
        bridge_fraction=float(np.mean(free)),
        max_drop_mm=peak * r * 1000,
        max_drop_radii=peak,
        contact_m=float(contact),
    )
