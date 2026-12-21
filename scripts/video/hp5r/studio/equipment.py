# The lip of the die is the recorded tool point. Axis and nozzle tilt travel
# with the solver carriage. Everything here uses local SI units.
a = Batch()


def turned(z0, z1, r0, r1, mat, n=48):
    a.cylinder((0, 0, z0), (0, 0, z1), r0, mat, n, r1)


turned(0.0002, 0.0048, 0.0085, 0.0094, brass)
turned(0.0048, 0.030, 0.0094, 0.022, brass)
turned(0.030, 0.033, 0.022, 0.022, brass)
turned(0.033, 0.035, 0.021, 0.0225, copper)
turned(0.035, 0.056, 0.0255, 0.0255, brass, 6)
turned(0.056, 0.067, 0.0214, 0.023, steel)
for z in [0.003, 0.028, 0.031, 0.053, 0.058, 0.061, 0.064]:
    a.ring(Z * z, 0.0088 if z < 0.01 else 0.02185, 0.00044, copper if z < 0.05 else dark)
# Heater, insulation, pair of cartridge heaters and band clamps.
turned(0.066, 0.133, 0.035, 0.035, dark)
turned(0.133, 0.398, 0.0268, 0.0268, steel)
for j in range(2):
    start = 0.071 + j * 0.030
    turned(start, start + 0.025, 0.0364, 0.0364, copper if j == 0 else brass)
    for z in [start + 0.003, start + 0.021]:
        turned(z, z + 0.002, 0.037, 0.037, bright)
    for side in sg:
        p = V((side * 0.012, -0.036, start + 0.012))
        a.box(p, (0.019, 0.008, 0.016), steel)
        a.cyl(p - 0.005 * Y, 0.0041, 0.004, dark, Y, 12)
        a.cyl(p - 0.007 * Y, 0.0029, 0.003, bright, Y, 6)
    a.cyl((0.036, 0, start + 0.013), 0.006, 0.010, steel, X)
    a.cyl((0.041, 0, start + 0.013), 0.004, 0.003, red, X, 12)
for side in sg:
    a.cyl((side * 0.029, -0.021, 0.067), 0.004, 0.021, dark, Z, 12)
    a.ring((side * 0.029, -0.021, 0.075), 0.0037, 0.00046, bright)
for j in range(15):
    z = 0.143 + j * 0.0068
    turned(z, z + 0.0021, 0.041 - 0.00048 * j, 0.041 - 0.00048 * j, bright)
    turned(z + 0.0011, z + 0.0017, 0.04118 - 0.00048 * j, 0.04118 - 0.00048 * j, steel)
for z in (0.1335, 0.246, 0.253, 0.352, 0.361):
    turned(z, z + 0.004, 0.0315, 0.0315, jet)
turned(0.251, 0.253, 0.031, 0.031, led)
turned(0.263, 0.347, 0.0292, 0.0292, red)
turned(0.276, 0.341, 0.0295, 0.0295, jet)
for i in range(44):
    a.box(polar(i * tau / 44, 0.02965, 0.308), (0.0015, 0.00165, 0.059), gun, rz(i * tau / 44))
for z in (0.374, 0.399, 0.466):
    turned(z, z + 0.017, 0.044, 0.044, red)
    turned(z + 0.004, z + 0.008, 0.04425, 0.04425, gun)
turned(0.407, 0.472, 0.039, 0.039, jet)
for u in circle(12):
    a.cyl(polar(u, 0.04, 0.439), 0.0025, 0.058, steel)
    a.cyl(polar(u, 0.04, 0.471), 0.0033, 0.003, bright, Z, 6)
turned(0.48, 0.507, 0.035, 0.034, dark)
turned(0.526, 0.556, 0.021, 0.022, brass, 8)
turned(0.556, 0.574, 0.0185, 0.0185, steel)
turned(0.565, 0.571, 0.02, 0.02, amber)
for j, color0 in enumerate((jet, red, black, amber)):
    S = [
        V((0.042, 0.002 + j * 0.004, 0.084 + 0.003 * j)),
        (0.061, -0.008 + j * 0.003, 0.13),
        (0.056, -0.016 + j * 0.004, 0.23),
        (0.041, -0.015 + j * 0.004, 0.296),
        (0.049, -0.015 + j * 0.004, 0.425),
        (0.04, -0.014 + j * 0.002, 0.478),
    ]
    a.tube(smoothpath(S, 8, False), 0.00188, color0, 12)
for j in range(2):
    u = -1.52 + j * 1.95
    a.tube(
        smoothpath(
            [
                polar(u, 0.039, 0.093),
                polar(u, 0.052, 0.113),
                polar(u, 0.053, 0.154),
                polar(u, 0.042, 0.237),
                polar(u, 0.046, 0.404),
                polar(u, 0.05, 0.472),
                polar(u, 0.028, 0.547),
            ],
            9,
            False,
        ),
        0.0033,
        jet,
        12,
    )
    for z, r0 in [
        (0.113, 0.052),
        (0.126, 0.052),
        (0.154, 0.053),
        (0.231, 0.043),
        (0.384, 0.045),
        (0.471, 0.05),
    ]:
        a.cyl(polar(u, r0, z), 0.0045, 0.004, red if z == 0.154 else dark)
head = a.finish("Pellet head • heaters, twin loom and brass die", nozzle, 0.00023)
barrel = tool / 0.54
head.scale = (barrel, barrel, barrel)
# Fixed-height corner stations. The stainless through-eyes coincide with the
# recorded upper pivots. Each dead end is captured at the lower eye.
for ix, axis in enumerate("ABCD"):
    R0 = rz(ix * pi / 2)
    out = R0 @ (-Y)
    lateral = R0 @ X
    h = cfg["rail"]
    r = cfg["reach"] + 0.29

    def at(x, p, z):
        return lateral * x + out * p + Z * z

    a = Batch()
    a.box(at(0, r + 0.16, deck + 0.012), (0.731, 0.576, 0.024), dark, R0)
    for sign in sg:
        x = 0.25 * sign
        a.box(at(x, r + 0.101, (deck + h - 0.153) / 2), (0.054, 0.061, h - deck - 0.187), jet, R0)
        a.box(at(x, r + 0.101, deck + 0.048), (0.088, 0.103, 0.057), gun, R0)
        a.box(at(x, r + 0.101, h - 0.092), (0.054, 0.061, 0.17), jet, R0)
        a.box(at(x, r + 0.101, h - 0.014), (0.058, 0.065, 0.016), red, R0)
        a.beam(at(x, r + 0.355, deck + 0.04), at(x, r + 0.101, h - 0.158), 0.036, 0.036, gun)
        a.beam(at(x, r + 0.101, h - 0.081), at(x, r, h - 0.081), 0.044, 0.048, gun)
        a.box(at(x, r, h - 0.052), (0.034, 0.026, 0.016), steel, R0)
        a.box(at(x + sign * 0.024, r, h - 0.028), (0.011, 0.013, 0.067), dark, R0)
        a.cyl(at(x, r, h - 0.0595), 0.0085, 0.041, brass, lateral, 16)
        a.cyl(at(x, r, h - 0.0595), 0.005, 0.046, bright, lateral, 6)
        for z in [h - 0.108, h - 0.082, deck + 0.108]:
            a.cyl(at(x, r + 0.079, z), 0.009, 0.014, steel, out, 12)
            a.cyl(at(x, r + 0.071, z), 0.0055, 0.006, bright, out, 6)
        for r1 in (r - 0.067, r + 0.394):
            for side in sg:
                a.cyl(at(x + side * 0.065, r1, deck + 0.026), 0.019, 0.004, steel, Z, 16)
                a.cyl(at(x + side * 0.065, r1, deck + 0.035), 0.012, 0.013, bright, Z, 6)
        a.cyl(at(x, r + 0.101, h - 0.002), 0.008, 0.009, steel)
        a.ring(at(x, r, h), 0.0105, 0.0036, white, out, 48)
        a.ring(at(x, r, h), 0.0154, 0.0016, bright, out)
        a.beam(at(x + sign * 0.015, r, h), at(x + sign * 0.024, r, h), 0.004, 0.007, steel)
    a.box(at(0, r + 0.367, (h + deck - 0.022) / 2), (0.096, 0.071, h - deck - 0.046), dark, R0)
    a.box(at(0, r + 0.367, deck + 0.06), (0.135, 0.113, 0.108), gun, R0)
    # Fit the electronics under the unchanged drum axis on shallow skids.
    compact = min(1.0, (h - deck - 0.027) / 0.257)
    a.box(at(0, r + 0.353, h - compact * 0.159), (0.161, 0.141, compact * 0.196), gun, R0)
    a.box(at(0, r + 0.355, h - compact * 0.073), (0.159, 0.141, compact * 0.018), red, R0)
    a.box(at(0, r + 0.364, h - compact * 0.158), (0.163, 0.035, compact * 0.124), jet, R0)
    a.box(at(0, r + 0.280, h - compact * 0.17), (0.112, 0.022, compact * 0.117), jet, R0)
    for z in (0.108, 0.113, 0.212):
        a.box(at(0, r + 0.266, h - compact * z), (0.096, 0.008, compact * 0.002), steel, R0)
    for x in (-0.033, -0.016, 0.002):
        a.cyl(at(x, r + 0.264, h - compact * 0.134), 0.004, 0.006, led if x > 0 else red, out, 16)
    a.cyl(at(0, r + 0.35, h - 0.045), 0.062, 0.026, steel)
    a.cyl(at(0, r + 0.35, h - 0.025), 0.018, 0.036, black)
    a.cyl(at(0, r + 0.35, h - 0.020), 0.015, 0.033, brass)
    for u in circle(6):
        a.cyl(at(0, r + 0.35, h - 0.031) + polar(u, 0.054), 0.004, 0.008, bright, Z, 6)
    a.tube(
        smoothpath(
            [
                at(0.063, r + 0.348, h - compact * 0.184),
                at(0.105, r + 0.34, h - compact * 0.231),
                at(0.073, r + 0.36, max(deck + 0.049, h - 0.338)),
                at(0.062, r + 0.352, deck + 0.073),
                at(0.05, r + 0.41, deck + 0.044),
            ],
            8,
            False,
        ),
        0.006,
        black,
    )
    a.finish("Station " + axis + " • fixed skid", base, 0.00135)
# Twin rear supports carry the upper cassette clear of all lateral paths.
z = cfg["crown"]
side_span, back = film["tower"]
a = Batch()
for side in sg:
    at = V((side_span * side, back, z))
    foot = V((at.x, at.y, deck))
    a.box(foot + Z * 0.018, (0.72, 0.69, 0.036), dark)
    a.beam(foot, at + Z * 0.48, 0.187, 0.178, gun)
    for l in (0.13, 0.21, z - deck - 0.36, z - deck + 0.49):
        a.box(foot + Z * l, (0.205, 0.203, 0.062), red if l > 0.2 else dark)
    for sig in sg:
        a.beam(foot + X * sig * 0.292 + Z * 0.05, foot + Z * 0.841, 0.066, 0.081, dark)
        a.beam(foot + Y * sig * 0.274 + Z * 0.049, foot + Z * 0.99, 0.058, 0.059, steel)
        a.beam(at + Z * 0.029, at - X * side * 0.78 + Z * 0.183, 0.041, 0.046, gun)
        for t in sg:
            a.cyl(foot + X * sig * 0.302 + Y * t * 0.285 + Z * 0.043, 0.023, 0.024, bright, Z, 6)
    a.cylinder(at + Z * 0.44, V((0, 0, z + 0.221)), 0.0092, steel, 12)
    a.beam(at + Z * 0.129, V((0, back, z + 0.129)), 0.149, 0.141, dark)
    a.beam(at - Z * 0.681, V((side * (side_span - 0.92), back, z + 0.132)), 0.094, 0.083, gun)
for x in (-0.085, 0.085):
    a.box((x, (back - 0.13) / 2, z + 0.148), (0.046, back + 0.31, 0.116), dark)
    a.box((x, (back - 0.13) / 2, z + 0.219), (0.052, back + 0.31, 0.028), bright)
for y in np.linspace(0.075, back, 12):
    a.box((0, y, z + 0.189), (0.216, 0.042, 0.07), gun)
a.box((0, 0, z + 0.148), (0.69, 0.66, 0.058), gun)
a.box((0, 0, z + 0.118), (0.628, 0.629, 0.012), red)
a.cyl((0, 0, z + 0.0905), 0.063, 0.043, dark)
a.cyl((0, 0, z + 0.064), 0.047, 0.01, brass)
a.finish("Fixed head • stayed cantilever", base, 0.00145)
section("lift.py")
# A central fairlead below the vertical motor, separate from the lifting lines.
a = Batch()
a.cyl((0, 0, z - 0.010), 0.022, 0.052, jet)
a.cyl((0, 0, z - 0.049), 0.015, 0.018, amber)
a.cyl((0, 0, z - 0.063), 0.013, 0.018, black)
a.finish("Feed outlet", base, 0.00058)


def umbilical():
    t = np.linspace(0, 1, 39)
    start = np.array([0, 0, z - 0.062])
    end = track["tip"].astype(float) + np.array(
        [Q((v[6], *v[3:6])) @ V((0, 0, 0.57 * barrel)) for v in track["Effector"]]
    )
    p = end[:, None] * (1 - t[:, None]) + t[:, None] * start
    p += np.sin(np.pi * t[:, None]) * np.array([0.094, 0.056, -0.032])
    return p


lead = umbilical()
for j, (r1, color1, offset) in enumerate(
    [(0.0118, jet, O), (0.0038, red, X * 0.014), (0.0039, rubber, -X * 0.012)]
):
    path = lead + np.array(offset) * barrel
    o = curve(path[0], r1 * barrel, color1, "Jacketed feed " + str(j), base)
    rig.shape_motion(o, path.astype("f"), track["step"])
