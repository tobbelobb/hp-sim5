"""Blender-side HP5r film adapter. Requires only bpy, mathutils and NumPy.

Store the material coordinate for each ring in a loose control vertex of
the same absolute shape key. Geometry Nodes reads it and removes the controls
before rendering. The packed file animates with no handler or Python runtime.
"""

from pathlib import Path
import json

import bpy
import numpy as np
from mathutils import Quaternion


def node(tree, kind, xy, **attrs):
    result = tree.nodes.new(kind)
    result.location = xy
    for name, value in attrs.items():
        setattr(result, name, value)
    return result


def coordinate_nodes():
    tree = bpy.data.node_groups.new("HP5r  /  read metres from fixed tie", "GeometryNodeTree")
    tree.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    tree.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    link = tree.links.new
    source = node(tree, "NodeGroupInput", (-800, 240)).outputs[0]
    output = node(tree, "NodeGroupOutput", (620, 240))
    pos = node(tree, "GeometryNodeInputPosition", (-800, -50))
    read = node(tree, "GeometryNodeInputNamedAttribute", (-800, -200), data_type="INT")
    read.inputs["Name"].default_value = "meter_index"
    sample = node(
        tree, "GeometryNodeSampleIndex", (-570, -50), data_type="FLOAT_VECTOR", domain="POINT"
    )
    link(source, sample.inputs["Geometry"])
    link(pos.outputs["Position"], sample.inputs["Value"])
    link(read.outputs["Attribute"], sample.inputs["Index"])
    split = node(tree, "ShaderNodeSeparateXYZ", (-330, -50))
    link(sample.outputs["Value"], split.inputs[0])
    write = node(
        tree, "GeometryNodeStoreNamedAttribute", (-70, 240), domain="POINT", data_type="FLOAT"
    )
    write.inputs["Name"].default_value = "cord_m"
    link(source, write.inputs["Geometry"])
    link(split.outputs["X"], write.inputs["Value"])
    degree = node(tree, "GeometryNodeInputMeshVertexNeighbors", (-70, -150))
    loose = node(tree, "ShaderNodeMath", (135, -130), operation="LESS_THAN")
    loose.inputs[1].default_value = 0.5
    link(degree.outputs["Vertex Count"], loose.inputs[0])
    trim = node(tree, "GeometryNodeDeleteGeometry", (365, 240), domain="POINT", mode="ALL")
    link(write.outputs["Geometry"], trim.inputs["Geometry"])
    link(loose.outputs[0], trim.inputs["Selection"])
    link(trim.outputs["Geometry"], output.inputs[0])
    return tree


def shader_coordinate(tree, at=(-1200, 0)):
    attr = node(tree, "ShaderNodeAttribute", at, attribute_name="cord_m")
    attr.label = "Metres of cord from the tie"
    return attr.outputs["Fac"]


def dye(
    tree,
    base,
    meter,
    at,
    *,
    double_mark=None,
    repeat=0.157,
    ink=(0.003, 0.022, 0.042, 1),
    width=0.0031,
):
    """Provide observable material markers without altering a single vertex."""
    x, y = at

    def calc(op, a, b, dx, dy):
        n = node(tree, "ShaderNodeMath", (x + dx, y + dy), operation=op)
        for k, arg in enumerate([a, b]):
            if isinstance(arg, (int, float)):
                n.inputs[k].default_value = arg
            else:
                tree.links.new(arg, n.inputs[k])
        return n.outputs[0]

    def paint(fac, color, rgb, dx, dy):
        m = node(tree, "ShaderNodeMixRGB", (x + dx, y + dy))
        tree.links.new(fac, m.inputs[0])
        if isinstance(color, tuple):
            m.inputs[1].default_value = color
        else:
            tree.links.new(color, m.inputs[1])
        m.inputs[2].default_value = rgb
        return m.outputs[0]

    period = calc("MODULO", meter, repeat, 0, 0)
    narrow = calc("LESS_THAN", period, width, 170, 0)
    navy = (0.003, 0.022, 0.042, 1)
    color = paint(narrow, base, ink, 365, 0)
    if double_mark is not None:
        delta = calc("SUBTRACT", meter, double_mark, 0, -200)
        for j, (center, width, ink) in enumerate(
            [(0, 0.00188, navy), (0.00408, 0.00083, (0.88, 0.039, 0.006, 1))]
        ):
            d = calc("SUBTRACT", delta, center, 190, -220 - j * 230)
            d = calc("ABSOLUTE", d, 0.0, 365, -220 - j * 230)
            mask = calc("LESS_THAN", d, width, 535, -220 - j * 230)
            color = paint(mask, color, ink, 740 + 190 * j, 0)
    return color


def animate(obj, track):
    """Bake world translation and XYZW rotation under one optional scene root."""
    obj.animation_data_clear()
    obj.rotation_mode = "QUATERNION"
    moving = np.ptp(track[:, :3], axis=0).max() > 1e-8
    spinning = np.ptp(track[:, 3:], axis=0).max() > 1e-7
    previous = None
    for frame, pose in enumerate(track if moving or spinning else track[:1], 1):
        q = Quaternion((pose[6], *pose[3:6]))
        if previous is not None:
            q.make_compatible(previous)
        previous = q
        obj.location = pose[:3]
        obj.rotation_quaternion = q
        if moving:
            obj.keyframe_insert("location", frame=frame)
        if spinning:
            obj.keyframe_insert("rotation_quaternion", frame=frame)


def shape_motion(obj, coords, steps):
    for frame, (vertices, s) in enumerate(zip(coords, steps), 1):
        key = obj.shape_key_add(name=f"Native step {s}", from_mix=False)
        keys = obj.data.shape_keys
        if frame == 1:
            keys.use_relative = False
        key.data.foreach_set("co", vertices.ravel())
        key.interpolation = "KEY_LINEAR"
        keys.eval_time = key.frame
        keys.keyframe_insert("eval_time", frame=frame)


def line(name, section, meter, steps, mapping, material, collection, parent):
    frames, rings, sides, _ = section.shape
    size = rings * sides
    u = np.arange(sides)[None, :]
    rows = np.arange(rings - 1)[:, None] * sides
    quads = np.stack(
        [rows + u, rows + (u + 1) % sides, rows + (u + 1) % sides + sides, rows + u + sides],
        axis=-1,
    ).reshape(-1, 4)
    coords = np.zeros((frames, size + rings, 3), "f")
    coords[:, :size] = section.reshape(frames, size, 3)
    coords[:, size:, 0] = meter
    m = bpy.data.meshes.new(name)
    m.from_pydata(coords[0].tolist(), [], quads.tolist())
    m.update()
    m.materials.append(material)
    m.polygons.foreach_set("use_smooth", np.ones(len(quads), bool))
    # U winds round the circumference. Static V supplies a stable tangent
    # orientation for normal maps. The shader must sample cord_m for travel.
    uv = np.empty((rings - 1, sides, 4, 2), "f")
    uv[..., 0] = (np.arange(sides)[:, None] + [0, 1, 1, 0]) / sides
    uv[..., 1] = -(np.arange(rings - 1)[:, None, None] + [0, 0, 1, 1]) / rings
    m.uv_layers.new(name="Lay").data.foreach_set("uv", uv.ravel())
    index = m.attributes.new("meter_index", "INT", "POINT")
    index.data.foreach_set(
        "value", np.r_[np.repeat(size + np.arange(rings), sides), np.zeros(rings)].astype("i")
    )
    o = bpy.data.objects.new(name, m)
    collection.objects.link(o)
    o.parent = parent
    o["source"] = "material/default/" + name
    o["origin"] = "cord_m is measured in metres from the fixed attachment"
    shape_motion(o, coords, steps)
    modifier = o.modifiers.new("HP5r  /  material travel", "NODES")
    modifier.node_group = mapping
    return o


class Take:
    def __init__(self, directory):
        directory = Path(directory)
        self.layout = json.loads((directory / "layout.json").read_text())
        with np.load(directory / "motion.npz", allow_pickle=False) as data:
            self.tracks = dict(data)
        self.frames = len(self.tracks["step"])

    def apply(self, collection, material, hardware=None, parent=None):
        """Map named hardware to the recording. Create empties for absent parts.

        Pass a dictionary keyed by native body name, plus a callback
        material(path_name) returning a material that reads cord_m.
        """
        hardware = hardware or {}
        mapping = coordinate_nodes()
        bodies = {}
        cords = {}
        for body in self.layout["bodies"]:
            name = body["name"]
            o = hardware.get(name)
            if o is None:
                o = bpy.data.objects.new(name, None)
                collection.objects.link(o)
                o.empty_display_size = 0.007
            o.parent = parent
            o.matrix_parent_inverse.identity()
            animate(o, self.tracks[name])
            o["hp5r_body"] = name
            bodies[name] = o
        for name, path in self.layout["paths"].items():
            o = line(
                name,
                self.tracks[name + "_mesh"],
                self.tracks[name + "_coord"],
                self.tracks["step"],
                mapping,
                material(name),
                collection,
                parent,
            )
            o["path_order"] = " > ".join(path["links"])
            o["fixed_end"] = path["links"][-1]
            o["radius_m"] = self.layout["radius"]
            cords[name] = o
        scene = bpy.context.scene
        scene["recording_id"] = self.layout["recording_id"]
        scene["recording_sha256"] = self.layout["sha256"]
        scene["recording_source"] = self.layout["source"]
        return bodies, cords

    def find_scene(self):
        """Recover exactly one rig by recorded identity, regardless of Blender names."""
        scene = bpy.context.scene
        if (scene.get("recording_id"), scene.get("recording_sha256")) != (
            self.layout["recording_id"],
            self.layout["sha256"],
        ):
            raise ValueError("This scene and the bake use different takes")
        bodies = {}
        cords = {}
        prefix = "material/default/"
        for obj in scene.objects:
            if "hp5r_body" in obj:
                key = obj["hp5r_body"]
                if key in bodies:
                    raise ValueError(f"Duplicate body {key}")
                bodies[key] = obj
            source = obj.get("source", "")
            if isinstance(source, str) and source.startswith(prefix):
                key = source[len(prefix) :]
                if key in cords:
                    raise ValueError(f"Duplicate cord {key}")
                cords[key] = obj
        if bodies.keys() != {o["name"] for o in self.layout["bodies"]}:
            raise ValueError("Missing or unexpected body")
        if cords.keys() != self.layout["paths"].keys():
            raise ValueError("Missing or unexpected cord")
        parents = {o.parent for o in [*bodies.values(), *cords.values()]}
        if len(parents) != 1:
            raise ValueError("The rig must share a common registration transform")
        return bodies, cords, parents.pop()

    def check_frame(self, frame, bodies, cords, parent=None):
        """Read evaluated Blender geometry, including the animated shader field."""
        if not 1 <= frame <= self.frames:
            raise ValueError(f"Frame {frame} outside the bake")
        scene = bpy.context.scene
        scene.frame_set(frame)
        graph = bpy.context.evaluated_depsgraph_get()
        inv = parent.matrix_world.inverted() if parent is not None else None
        index = frame - 1
        errors = dict(pos_m=0.0, axis=0.0, vertex_m=0.0, mark_m=0.0)
        for k, o in bodies.items():
            transform = o.evaluated_get(graph).matrix_world
            if inv is not None:
                transform = inv @ transform
            expected = self.tracks[k][index]
            pos, rot, _ = transform.decompose()
            q = np.r_[expected[6], expected[3:6]]
            errors["pos_m"] = max(
                errors["pos_m"], float(np.linalg.norm(np.asarray(pos) - expected[:3]))
            )
            errors["axis"] = max(
                errors["axis"],
                float(
                    min(np.linalg.norm(np.asarray(rot) - q), np.linalg.norm(np.asarray(rot) + q))
                ),
            )
        for k, o in cords.items():
            obj = o.evaluated_get(graph)
            transform = obj.matrix_world
            if inv is not None:
                transform = inv @ transform
            if np.max(abs(np.asarray(transform) - np.eye(4))) > 2.0e-6:
                raise ValueError(f"Detached cord {k} at frame {frame}")
            m = obj.data
            expected = self.tracks[k + "_mesh"][index]
            xyz = np.empty_like(expected)
            coord = np.empty(expected.shape[:2], "f")
            if len(m.vertices) != coord.size:
                raise ValueError(f"Unexpected evaluated mesh on {k}")
            m.vertices.foreach_get("co", xyz.ravel())
            m.attributes["cord_m"].data.foreach_get("value", coord.ravel())
            errors["vertex_m"] = max(
                errors["vertex_m"], float(np.linalg.norm(xyz - expected, axis=2).max())
            )
            errors["mark_m"] = max(
                errors["mark_m"],
                float(abs(coord - self.tracks[k + "_coord"][index, :, None]).max()),
            )
        # Absolute-key interpolation rounds both the key time and its
        # coefficient to float32. Allow up to ten micrometres on the
        # deforming braid, retaining the tighter pose check on rigid parts.
        if max(errors["axis"], errors["pos_m"]) > 4.0e-6 or max(errors.values()) > 1.0e-5:
            raise ValueError(f"Blender and recording disagree at frame {frame}, {errors}")
        return errors
