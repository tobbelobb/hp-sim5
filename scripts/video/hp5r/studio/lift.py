# Upper and lower blocks use the 28 actual pinholes and four ties from USD.
# Every location is relative to the proper rigid parent.
def loc(name):
    v = track[name][0]
    if name.endswith("_bottom"):
        e = track["Effector"][0]
        return Q((e[6], *e[3:6])).inverted() @ V(v[:3] - e[:3])
    return V(v[:3])


def co(a, b, t=0.5):
    return a + (b - a) * t


def shaft(a, p, ax, half):
    a.cyl(p, 0.00146, 2 * half + 0.004, bright, ax, 32)
    for sign in sg:
        a.cyl(p + ax * (sign * half), 0.00309, 0.0005, steel, ax, 32)
        h = p + ax * (sign * (half + 0.00118))
        a.cyl(h, 0.00266, 0.0021, bright, ax, 6 if sign > 0 else 24)
        if sign == -1:
            a.cyl(h - ax * 0.00107, 0.00136, 0.00008, jet, ax, 6)


def band(a, p, axis):
    a.ring(p, 0.00198, 0.00067, white, Z, 40)
    a.ring(p, 0.00273, 0.000221, steel, Z, 40)
    a.beam(p + axis * 0.00278, p + axis * 0.00442, 0.00130, 0.00115, dark)


def label(name):
    return "PinholeI" + str(j) + "_" + name


for j in range(4):
    left = loc(f"WheelI{j}_left_bottom")
    right = loc(f"WheelI{j}_right_bottom")
    axis = (right - left).normalized()
    inward = Z.cross(axis).normalized()
    center = (left + right) * 0.5
    a = Batch()
    shaft(a, center, axis, 0.0125)
    a.cyl(center, 0.00219, 0.0086, steel, axis, 32)
    for side in sg:
        sideplate = center + axis * side * 0.011
        a.beam(sideplate - 0.010 * Z, sideplate + 0.01174 * Z, 0.00258, 0.00258, dark)
        a.cyl(sideplate, 0.00408, 0.0025, dark, axis, 32)
        a.beam(
            sideplate - 0.009 * inward + 0.011 * Z,
            sideplate + 0.009 * inward + 0.011 * Z,
            0.00153,
            0.00154,
            dark,
        )
        a.cyl(sideplate + 0.0011 * axis * side, 0.00344, 0.00062, steel, axis)
    a.beam(
        center - 0.006 * inward - Z * 0.011,
        center + 0.042 * inward - Z * 0.011,
        0.0236,
        0.0036,
        dark,
    )
    for name in "ABCD":
        p = loc(label(name + "_bottom"))
        band(a, p, axis * (-1 if name in "AB" else 1))
    for sign in sg:
        foot = center + 0.036 * inward + axis * sign * 0.007 - Z * 0.009
        a.cyl(foot, 0.003, 0.0015, bright)
        a.cyl(foot + Z * 0.00079, 0.0018, 0.00022, dark, Z, 6)
    a.finish("Lift " + str(j) + " • paired lower cheeks and guide deck", carriage, 0.00012)
    a = Batch()
    left = loc(f"WheelI{j}_left_top")
    right = loc(f"WheelI{j}_right_top")
    tie = loc("AttachI" + str(j))
    # Upper shafts at right angles to one another.
    for center, normal in [(left, axis), (right, inward)]:
        shaft(a, center, normal, 0.00655)
        for side in sg:
            p = center + side * 0.0054 * normal
            a.cyl(p, 0.00375, 0.00186, dark, normal, 32)
            a.beam(p, p + Z * (z + 0.05 - p.z), 0.0019, 0.0038, dark)
            a.cyl(center + side * 0.00316 * normal, 0.0023, 0.0021, steel, normal, 32)
    for name, normal in [("A", -axis), ("B", inward), ("C", inward)]:
        p = loc(label(name + "_top"))
        band(a, p, normal)
        start = p + normal * 0.00441
        upper = start + Z * (0.053 if name == "A" else 0.012)
        a.beam(start, upper, 0.00148, 0.00141, dark)
        if name != "A":
            a.beam(upper, right + inward * 0.0054 + Z * 0.001, 0.00148, 0.00141, dark)
    a.cyl(tie + 0.0015 * Z, 0.00188, 0.003, brass, Z, 16)
    a.cyl(tie + 0.022 * Z, 0.00138, 0.041, steel, Z, 16)
    a.cyl(tie + 0.045 * Z, 0.0026, 0.006, bright, Z, 6)
    top = left + axis * 0.0065
    top.z = z + 0.044
    a.box(top, (0.045, 0.045, 0.009), gun)
    a.box(top + 0.038 * Z, (0.031, 0.031, 0.072), dark)
    a.finish("Lift " + str(j) + " • orthogonal head and dead end", base, 0.00014)
