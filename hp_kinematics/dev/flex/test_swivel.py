"""Swivel pulley geometry against an independent shortest-wrap reference.

The line enters at a fixed point travelling along the swivel axis, wraps the
wheel by some angle and runs straight to the mover. The line leaves where
its free span is tangent to the wheel and points along the travel direction,
so SciPy finds that angle as a root instead of reusing the closed form under test.
"""
from pathlib import Path
import subprocess
import unittest
import numpy as np
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parent
GRID = np.linspace(0, 2*np.pi, 721)
COS = np.cos(GRID)[:, None]
SIN = np.sin(GRID)[:, None]


def swivel(rows):
    text = '\n'.join(' '.join(map(str, np.r_[e, a, r, p])) for e, a, r, p in rows) + '\n'
    out = subprocess.run([str(ROOT/'build/swivel_driver')], input=text, text=True,
                         capture_output=True, check=True).stdout.split('\n')
    return np.array([list(map(float, line.split())) for line in out if line])


def reference(e, a, r, p):
    v = p - e; radial = v - (v@a)*a; n = radial/np.linalg.norm(radial)
    centre = e + r*n
    def point(phi):  # entry sits at angle 0 and the line leaves along +a
        return centre - r*np.cos(phi)*n + r*np.sin(phi)*a
    tangent = lambda phi: np.cos(phi)*a + np.sin(phi)*n
    # Zero where the free span is perpendicular to the radius
    gap = lambda phi: (p - point(phi))@(point(phi) - centre)
    # Bracket both roots together. This independent numerical solve is
    # exercised thousands of times by the Flex and Forward reference cases.
    points = centre - r*COS*n + r*SIN*a
    gaps = np.einsum("ij,ij->i", p - points, points - centre)
    for i in np.flatnonzero(gaps[:-1]*gaps[1:] <= 0):
        lo, hi = GRID[i:i+2]
        if (p - point(lo))@tangent(lo) > 0:
            phi = brentq(gap, lo, hi, xtol=1e-14)
            return r*phi + np.linalg.norm(p - point(phi)), point(phi)
    raise AssertionError('no tangent point')


class SwivelTests(unittest.TestCase):
    def test_wrap_matches_shortest_path_and_gradient(self):
        rng = np.random.default_rng(4614); rows = []
        for _ in range(300):
            a = rng.normal(size=3); a /= np.linalg.norm(a)
            rows.append((rng.uniform(-3000, 3000, 3), a, rng.uniform(5, 80), rng.uniform(-3000, 3000, 3)))
        result = swivel(rows)
        h = 1e-3; shifted = []
        for e, a, r, p in rows:
            for k in range(3):
                for s in (h, -h):
                    q = p.copy(); q[k] += s; shifted.append((e, a, r, q))
        lengths = swivel(shifted)[:, 0].reshape(len(rows), 3, 2)
        for (e, a, r, p), (length, *exit, _, _, _, _), fd in zip(rows, result, lengths):
            want, tangent = reference(e, a, r, p)
            self.assertAlmostEqual(length, want, delta=1e-6)
            np.testing.assert_allclose(exit, tangent, atol=1e-4)
            # The length grows along the free span, so the exit point gives the force direction.
            gradient = (fd[:, 0] - fd[:, 1])/(2*h)
            np.testing.assert_allclose(gradient, (p - exit)/np.linalg.norm(p - exit), atol=1e-6)

    def test_zero_radius_and_axial_lines_are_pinholes(self):
        e = np.array([10., -20, 30]); a = np.array([1., 0, 0])
        rows = [(e, a, 0., np.array([400., 500, -600])), (e, a, 37., e + [900., 0, 0])]
        length, *exit = swivel(rows[:1])[0, :4]
        self.assertAlmostEqual(length, np.linalg.norm(rows[0][3] - e), places=9)
        np.testing.assert_allclose(exit, e)
        # On the axis every fork angle has the same wrap, so the length stays continuous.
        near = [(e, a, 37., e + [-900., 1e-8, 0]), (e, a, 37., e + [-900., 0, 0]), (e, a, 37., e + [900., 0, 0])]
        lengths = swivel(near)[:, 0]
        self.assertAlmostEqual(lengths[0], lengths[1], places=6)
        self.assertAlmostEqual(lengths[0], reference(*near[0])[0], delta=1e-6)
        self.assertAlmostEqual(lengths[2], 900., places=9)

    def test_hessian_follows_the_turning_fork(self):
        rng = np.random.default_rng(5171); h = 1e-2
        for _ in range(40):
            a = rng.normal(size=3); a /= np.linalg.norm(a)
            e, r, p = rng.uniform(-3000, 3000, 3), rng.uniform(5, 80), rng.uniform(-3000, 3000, 3)
            length, *rest = swivel([(e, a, r, p)])[0]
            exit, k, normal = np.array(rest[:3]), rest[3], np.array(rest[4:])
            span = p - exit; u = span/np.linalg.norm(span)
            hessian = (np.eye(3) - np.outer(u, u) - k*np.outer(normal, normal))/np.linalg.norm(span)
            shifts = [(i, j, si, sj) for i in range(3) for j in range(3) for si in (1, -1) for sj in (1, -1)]
            rows = []
            for i, j, si, sj in shifts:
                q = p.copy(); q[i] += si*h; q[j] += sj*h; rows.append((e, a, r, q))
            values = swivel(rows)[:, 0].reshape(3, 3, 4)
            fd = (values[..., 0] - values[..., 1] - values[..., 2] + values[..., 3])/(4*h*h)
            np.testing.assert_allclose(fd, hessian, atol=2e-6)

    def test_copacabana_plane_a_lengths(self):
        # COPacabana.xml anchor A entry, axis and radius (mm), platform at P0 and +Y 600.
        e = np.array([-2427.578, 1959.987, 2757.96]); a = np.array([-1., 0, 0]); r = 37.
        att = np.array([-150., 236.5, 22.5])
        rows = [(e, a, r, att + q) for q in ([0., 0, 600], [0., 600, 600])]
        lengths = swivel(rows)[:, 0]
        for (e, a, r, p), length in zip(rows, lengths):
            self.assertAlmostEqual(length, reference(e, a, r, p)[0], delta=1e-6)
        # A swivel pulley shortens a lateral move by about a millimetre versus its home tangent point.
        home_exit = swivel(rows[:1])[0, 1:4]
        pinhole = np.linalg.norm(rows[1][3] - home_exit) - np.linalg.norm(rows[0][3] - home_exit)
        self.assertGreater(pinhole - (lengths[1] - lengths[0]), .5)


if __name__ == '__main__':
    unittest.main()
