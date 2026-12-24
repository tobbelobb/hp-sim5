"""Line stored on an HP4 spool: simulator layering (engine.rs `theta_stored`) vs RRF's
smooth Q buildup, as a function of spool angle. Prints the line-length mismatch range
over the spool angles the logo print uses."""
import numpy as np
base, half = 0.03, 0.001          # hp4.usda spool radius, cablePath:halfWidth (m)
TAU = 2 * np.pi
def layer(n):
    r = base + half + 2 * half * n
    ramp = min(max(base * (np.pi / 30) / (r + half), 0), TAU)
    phi = TAU - ramp; lc = r * phi
    return r, ramp, phi, lc, lc + ramp * (r + half)
def stored(theta):
    s, n = 0.0, 0
    while theta > TAU: s += layer(n)[4]; theta -= TAU; n += 1
    r, ramp, phi, lc, _ = layer(n)
    return s + (r * min(phi, theta) if theta <= phi else lc + r * (theta - phi) + (half / ramp) * (theta - phi) ** 2)
th = np.linspace(0, 12 * TAU, 200001)
sim = np.array([stored(t) for t in th])
# Smooth spiral with the same thickness per turn (Q = 2*half/pi): dR/dtheta = 2*half/TAU.
R0 = base + half
spiral = R0 * th + (2 * half / TAU) * th ** 2 / 2
d = sim - spiral
# Remove the slow drift: fit a line through the per-turn values, as the firmware's R and Q are matched once.
k = np.polyfit(th, d, 1); res = d - np.polyval(k, th)
w = (th > 7 * TAU) & (th < 9 * TAU)   # about R = 46.6 mm, as in config_hp4_w_line_layers.g
print(f'per-revolution line mismatch at spool, peak-to-peak: {np.ptp(res[w])*1e3:.2f} mm;'
      f' at effector (mechanical advantage 2): {np.ptp(res[w])*1e3/2:.2f} mm')
ph = np.mod(th[w], TAU); i = np.argmax(np.abs(np.diff(res[w])))
print(f'sharpest change at spool phase {np.degrees(ph[i]):.0f} deg of the layer turn (ramp spans {np.degrees(layer(8)[1]):.1f} deg)')
