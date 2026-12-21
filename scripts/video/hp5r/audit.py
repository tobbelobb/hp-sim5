"""Reopen a packed Blender rig and audit the frames driven by a single HP5r bake.

blender -b --factory-startup --disable-autoexec SCENE.blend --python-exit-code 1 \
    -P scripts/video/hp5r/audit.py -- EDIT_DIRECTORY [REPORT.json]
"""

import json
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from blender_rig import Take


def reads_meters(material):
    """Check that the cord attribute actually reaches the Cycles surface."""
    if material is None or material.node_tree is None:
        return False
    tree = material.node_tree
    queue = [
        link.from_node
        for n in tree.nodes
        if n.type == "OUTPUT_MATERIAL" and n.is_active_output and n.target in {"ALL", "CYCLES"}
        for link in n.inputs["Surface"].links
    ]
    seen = set()
    while queue:
        node = queue.pop()
        if node in seen:
            continue
        seen.add(node)
        if node.type == "ATTRIBUTE" and not node.mute and node.attribute_name == "cord_m":
            return True
        queue.extend(link.from_node for socket in node.inputs for link in socket.links)
    return False


def line_bvh(mesh, sides):
    """Transverse sections stay in order after the control vertices are removed."""
    xyz = np.empty((len(mesh.vertices), 3), "f")
    mesh.vertices.foreach_get("co", xyz.ravel())
    mesh.calc_loop_triangles()
    faces = np.empty((len(mesh.loop_triangles), 3), "i")
    mesh.loop_triangles.foreach_get("vertices", faces.ravel())
    bvh = BVHTree.FromPolygons(xyz.tolist(), faces.tolist(), all_triangles=True)
    # Adjacent sections meet on a shared edge by construction.
    sections = faces.min(axis=1) // sides
    return bvh, sections


def audit(take):
    """Check the evaluated geometry against the bake. Scene-specific obstacles are additional."""
    bodies, cords, root = take.find_scene()
    scene = bpy.context.scene
    if scene.frame_start != 1 or scene.frame_end < take.frames:
        raise ValueError("Timeline does not contain every recorded frame")
    if "fps" in take.layout and scene.render.fps / scene.render.fps_base != take.layout["fps"]:
        raise ValueError("Film and motor frame rates differ")
    for name, obj in cords.items():
        if not reads_meters(obj.active_material):
            raise ValueError(f"{name} must read cord_m in its surface shader")
    peak = {}
    for frame in range(1, take.frames + 1):
        err = take.check_frame(frame, bodies, cords, root)
        for k, v in err.items():
            peak[k] = max(v, peak.get(k, 0))
        graph = bpy.context.evaluated_depsgraph_get()
        previous = {}
        for name, obj in cords.items():
            cord = obj.evaluated_get(graph)
            if cord.hide_render:
                raise ValueError(f"{name} hidden at frame {frame}")
            sides = take.tracks[name + "_mesh"].shape[2]
            bvh, sections = line_bvh(cord.data, sides)
            if any(abs(sections[i] - sections[j]) > 1 for i, j in bvh.overlap(bvh)):
                raise ValueError(f"{name} crosses itself at frame {frame}")
            for other, tree in previous.items():
                if tree.overlap(bvh):
                    raise ValueError(f"{name} crosses {other} at frame {frame}")
            previous[name] = bvh
        if frame % 50 == 0:
            print("Checked frame", frame, flush=True)
    return dict(
        recording_id=take.layout["recording_id"],
        sha256=take.layout["sha256"],
        frames=take.frames,
        bodies=len(bodies),
        cords=len(cords),
        errors=peak,
        cord_intersections=0,
    )


if __name__ == "__main__":
    args = sys.argv[sys.argv.index("--") + 1 :]
    directory = Path(args[0])
    output = Path(args[1]) if len(args) > 1 else directory / "audit.json"
    result = audit(Take(directory))
    output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(result, flush=True)
