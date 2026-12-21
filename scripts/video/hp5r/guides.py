"""Fairleads and orthogonal return sheaves for an HP5r film scene."""

import math

from pxr import Gf, Sdf

LIP = 0.011
OFFSET = 0.018
PIN_MASS = 0.0002


def overhead(scene, tool, crown):
    """Give each 4:1 lift four parallel free spans in the home position.

    Looking down, the four free spans occupy corners of a 13 mm square.
    Traversal from drum to dead end is A -> B -> C -> D. The two lower
    sheaves turn A-B and C-D, on a common spindle. The upper return turns
    B-C on a perpendicular spindle. The entry sheave sits above the other
    three, so the incoming run clears the return. Guide-to-wheel runs are
    native joints. The carrier and fixed head each get four real endpoints.

       A  B
       D  C

    The nominal 5-axis K6 geometry is unchanged except for the distance
    between the upper and lower guide planes.
    """
    layer = scene.GetStage().GetRootLayer()
    relation = scene.GetChild("Effector").GetRelationship("rigidBody:members")
    radii = []
    for group in range(4):
        axis = f"I{group}"
        p = scene.GetChild("CablePath" + axis)
        head = f"Wheel{axis}_left_top"
        r = scene.GetChild(head).GetAttribute("radius").Get()
        radii.append(r)
        angle = 315 + 90 * group
        cos, sin = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        u, v = Gf.Vec3d(cos, sin, 0), Gf.Vec3d(-sin, cos, 0)
        origin = -v * math.sqrt(0.125)
        z = Gf.Vec3d(0, 0, 1)

        def place(name, point, yaw=None):
            obj = scene.GetChild(name)
            obj.GetAttribute("xformOp:translate").Set(point)
            if yaw is not None:
                obj.GetAttribute("xformOp:rotateXYZ").Set(Gf.Vec3d(0, 90, yaw))

        def eye(label, xy, lower):
            name = f"Pinhole{axis}_{label}_" + ("bottom" if lower else "top")
            path = scene.GetPath().AppendChild(name)
            if not Sdf.CopySpec(layer, scene.GetChild("PinholeAL_top").GetPath(), layer, path):
                raise ValueError(f"Could not author {name}")
            if lower:
                relation.AddTarget(path)
            else:
                scene.GetChild(name).GetAttribute("physics:mass").Set(-1.0)
            place(name, xy + z * (tool + LIP if lower else crown - LIP))
            return name

        lower1 = f"Wheel{axis}_left_bottom"
        lower2 = f"Wheel{axis}_right_bottom"
        upper = f"Wheel{axis}_right_top"
        tie = f"Attach{axis}"
        place(head, origin - u * r + z * (crown + OFFSET), angle)
        place(upper, origin + v * r + z * crown, angle + 90)
        place(lower1, origin - u * r + z * tool, angle)
        place(lower2, origin + u * r + z * tool, angle + 180)
        a, b, c, d = [origin + (u * i + v * j) * r for i, j in [(-1, -1), (-1, 1), (1, 1), (1, -1)]]
        place(tie, d + z * (crown - LIP))
        names = [
            "SpoolI",
            head,
            eye("A", a, False),
            eye("A", a, True),
            lower1,
            eye("B", b, True),
            eye("B", b, False),
            upper,
            eye("C", c, False),
            eye("C", c, True),
            lower2,
            eye("D", d, True),
            tie,
        ]
        kinds = (
            ["hybrid"]
            + ["rolling" if k.startswith("Wheel") else "pinhole" for k in names[1:-1]]
            + ["attachment"]
        )
        joints = []
        for i, (left, right) in enumerate(zip(names, names[1:])):
            path = scene.GetPath().AppendChild(f"Joint{axis}_{i}")
            joint = scene.GetStage().DefinePrim(path, "CableJoint")
            for n, k in enumerate([left, right]):
                joint.CreateRelationship("physics:body" + str(n)).SetTargets(
                    [scene.GetChild(k).GetPath()]
                )
            joints.append(path)
        p.GetRelationship("cablePath:joints").SetTargets(joints)
        winding = p.GetAttribute("cablePath:stored").Get()[0]
        p.GetAttribute("cablePath:stored").Set([winding] + [0.0] * (len(names) - 1))
        p.GetAttribute("cablePath:clockwise").Set([True] + [False] * (len(names) - 1))
        p.GetAttribute("cablePath:linkTypes").Set(kinds)
        p.GetAttribute("cablePath:storedMode").Set(
            ["auto" if k == "rolling" else "manual" for k in kinds]
        )
    if len(set(radii)) != 1:
        raise ValueError("Use common pitch radii")
    spool = scene.GetChild("SpoolI")
    spool.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0, 0, crown + OFFSET + radii[0]))
    return math.sqrt(0.125 + radii[0] ** 2 - spool.GetAttribute("radius").Get() ** 2)
