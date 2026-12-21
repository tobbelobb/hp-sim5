materials = [
    "Brushed stainless",
    "Anodised",
    "Gaskets",
    "Enamel",
    "Ochre powder coat",
    "Vermilion",
    "Glass",
    "Ready",
    "Copper",
    "Hot end",
    "Graphite",
    "Carbon black",
    "Chalk",
    "Ash",
    "Rubber",
    "Safety orange",
    "Marine blue",
    "Bay green",
]
(
    steel,
    dark,
    black,
    white,
    amber,
    red,
    blue,
    led,
    copper,
    brass,
    gun,
    jet,
    linen,
    ash,
    rubber,
    sun,
    teal,
    mint,
) = [d.materials.get(k) or d.materials["Carbon black"] for k in materials]


def deck_position(p):
    return origin + angle @ V(p) * film.get("model_scale", 1.0)


base = group("HP5r • simulator space", origin, angle)
base.scale = (film.get("model_scale", 1.0),) * 3
base["controller"] = "RepRapFirmware K6"
base["native_step_s"] = layout["solver_dt"]
metal = b.data.collections.new("HP5r • hardware")
spans = b.data.collections.new("HP5r • recorded lines and pivots")
for c in [metal, spans]:
    s.collection.children.link(c)
with d.libraries.load(str(library), link=False) as (source, dest):
    old_names = list(source.objects)
    dest.objects = old_names.copy()
gear = dict(zip(old_names, dest.objects))
for o in gear.values():
    metal.objects.link(o)


def braid(name, dye_pair=None):
    original = d.materials["Eight-strand · " + ("oyster" if name == "Lift" else "flax")]
    m = original.copy()
    m.name = name + " • tape-measured braid"
    tree = m.node_tree
    link = tree.links.new
    coord = rig.shader_coordinate(tree, (-1980, 40))
    vec = next(n for n in tree.nodes if n.type == "COMBXYZ")
    v = rig.node(tree, "ShaderNodeMath", (-1660, 80), operation="DIVIDE")
    v.inputs[1].default_value = 0.03168
    link(coord, v.inputs[0])
    link(v.outputs[0], vec.inputs[1])
    bs = next(n for n in tree.nodes if n.type == "BSDF_PRINCIPLED")
    color = bs.inputs["Base Color"].links[0].from_socket
    if name in ("Lake", "Honey"):
        tint = rig.node(tree, "ShaderNodeMixRGB", (-1430, 200), blend_type="MULTIPLY")
        link(color, tint.inputs[1])
        tint.inputs[0].default_value = 0.985
        tint.inputs[2].default_value = (
            (0.011, 0.032, 0.076, 1.0) if name == "Lake" else (1.7, 2.1, 2.45, 1.0)
        )
        color = tint.outputs[0]
        bs.inputs["Sheen Weight"].default_value = 0.04
    kwargs = dict(ink=(0.93, 0.61, 0.233, 1.0), width=0.006) if name == "Lake" else {}
    tint = rig.dye(
        tree,
        color,
        coord,
        (-1400, -200),
        double_mark=dye_pair,
        repeat=0.317 if name == "Lift" else 0.157,
        **kwargs
    )
    link(tint, bs.inputs["Base Color"])
    return m


main = braid("Honey")
navy = braid("Lake")
highlight = braid("Bow", float(track["CablePathBL_material"][0, 2, 0] + 0.018))
lift = braid("Lift")


def cord_material(name):
    if name == "CablePathBL":
        return highlight
    if name[9] in "AC":
        return navy
    return lift if name.startswith("CablePathI") else main


def section(name):
    exec(compile((here / name).read_text(), name, "exec"), globals())


bodies, cords = take.apply(spans, cord_material, gear, base)
s.frame_set(1)
carriage = bodies["Effector"]
nozzle = group("Wet edge", (0, 0, tip_offset), parent=carriage)
frame = gear["Ash frame"]
frame.parent = carriage
frame.location = (0, 0, tool - 0.22 + tip_offset)
for item in layout["bodies"]:
    k = item["name"]
    if not k.startswith("Wheel"):
        continue
    body = bodies[k]
    inner = next(o for o in body.children if o.name.startswith("Inner race"))
    # The inner races are clamped to the stationary ends of the axles.
    inner.parent = carriage if item["parent"] else base
    inner.matrix_basis = inner.parent.matrix_world.inverted() @ body.matrix_world
section("equipment.py")
