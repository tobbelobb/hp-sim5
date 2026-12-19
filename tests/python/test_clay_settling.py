"""Layer pressure and deposition time in the Cobalt chair visual model."""

import numpy as np

from scripts.video.cycles.settle import HOUR, heterogeneous, increment


def step(age, coverage=1, dt=1):
    a = np.array(age, dtype=float)
    ones = np.ones_like(a)
    return increment(a, ones * coverage, ones, ones, ones * coverage, dt)


def test_new_material_loads_only_the_existing_courses():
    compression, drop = step([0, -1])
    np.testing.assert_allclose(compression, [0.5, 0])
    np.testing.assert_allclose(drop, [0.5, 0])
    compression, drop = step([0, 0])
    np.testing.assert_allclose(compression, [1.5, 0.5])
    np.testing.assert_allclose(drop, [1.5, 2.0])


def test_dry_support_stays_fixed_and_wet_rim_continues_to_move():
    compression, drop = step([[HOUR, 2 * HOUR], [0, HOUR / 2]])
    np.testing.assert_allclose(compression, [[0, 0], [0.5, 0.5 / 8]])
    np.testing.assert_allclose(drop, compression)
    _, bare = step([0, 0], coverage=0)
    np.testing.assert_array_equal(bare, 0)


def test_isolated_bead_matches_integral_of_cubic_mobility():
    t = np.arange(3, HOUR + 600, 6)[None, :]
    _, drop = step(t, dt=6)
    np.testing.assert_allclose(drop.sum(), 0.5 * HOUR / 4, rtol=2e-6)
    assert np.all(np.diff(drop) <= 0)


def test_spatial_variation_repeats_between_camera_cuts():
    a = heterogeneous((6, 40, 40))
    np.testing.assert_array_equal(a, heterogeneous(a.shape))
    assert a.min() > 0 and a.std() > 0
    assert np.diff(a, axis=1).std() < a.std()
