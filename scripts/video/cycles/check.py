"""Inspect the actual Cycles meshes and project the physical marks to the film."""

import bpy
import csv
from mathutils import Vector
from mathutils.bvhtree import BVHTree
from bpy_extras.object_utils import world_to_camera_view
from pathlib import Path
import numpy as np


def verify():
    out = Path(__file__).resolve().parents[3] / "output/filament"
    data = dict(np.load(out / "travel.npz"))
    scene = bpy.context.scene
    camera = scene.camera
    scene.frame_set(1)
    deps = bpy.context.evaluated_depsgraph_get()
    root = scene.objects["Effector"]
    cables = [o for o in scene.objects if o.name.startswith(("Travelling cord ", "Loose fibre "))]
    rims = [o for o in scene.objects if o.name.startswith("Turned sheave")]
    supports = [
        o
        for o in root.children
        if o.type == "MESH" and o not in cables and not o.name.startswith("Loose fibre")
    ]
    assert len(cables) == 7 and len(rims) == 6

    def triangles(o):
        mesh = o.evaluated_get(deps)
        transform = root.matrix_world.inverted() @ mesh.matrix_world
        return BVHTree.FromPolygons(
            [transform @ v.co for v in mesh.data.vertices],
            [tuple(p.vertices) for p in mesh.data.polygons],
        )

    fixed = [(o.name, triangles(o)) for o in supports]

    def project(p):
        point = world_to_camera_view(scene, camera, p)
        return [round(1920 * point.x, 3), round(800 * (1 - point.y), 3)]

    def mark(i, offset):
        o = scene.objects["Travelling cord " + str(i)].evaluated_get(deps)
        idx = np.argmin(abs(data[f"s{i}"] - offset))
        pts = [o.data.vertices[20 * idx + j].co for j in range(20)]
        mid = sum(pts, Vector()) / 20
        return project(o.matrix_world @ mid)

    def witness(i):
        wheel = scene.objects[f"Sheave {i}"]
        ob = next(o for o in wheel.children if o.name.startswith("Turned sheave"))
        return project(ob.matrix_world @ Vector((0.0062, 0.00072, 0.00205)))

    records = []
    hits = set()
    for f in range(1, 66):
        scene.frame_set(f)
        deps.update()
        row = [
            f,
            *mark(9, (0.128 - 0.32) * 31.68),
            *project(root.matrix_world @ Vector((-0.25, -0.29, 0.22))),
            *witness(9),
            *witness(60),
        ]
        records.append(row)
        moving = [(o.name, triangles(o)) for o in rims]
        for a, h in moving:
            for b, g in fixed:
                if h.overlap(g):
                    hits.add((a, b))
        for o in cables:
            c = triangles(o)
            for b, g in fixed + moving:
                if o.name.split()[-1] != b.split()[-1] and c.overlap(g):
                    hits.add((o.name, b))
            moving.append((o.name, c))
        print("Frame", f, "intersections", sorted(hits), "mark", row[1:3], flush=True)
    with (out / "projected.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["frame", "dye_x", "dye_y", "eye_x", "eye_y", "rim_x", "rim_y", "lift_x", "lift_y"]
        )
        writer.writerows(records)
    print(
        "Final mesh test",
        len(fixed),
        "supports",
        len(hits),
        "intersections",
        sorted(hits),
        flush=True,
    )
    assert not hits


verify()
