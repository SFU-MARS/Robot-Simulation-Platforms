"""Small deterministic checks for the offline window audit, independent of V0 assets."""
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.warm_start import Solve, band_errors, ordering, probe, stencil
from nav_core.safety.scene import import_corner


@pytest.fixture
def kernel():
    return import_corner()


def window(kernel, center=(0., 0.), value=0.):
    grid = kernel.WindowGrid4D.around(center, 1., .25, 8, n_v=3)
    return kernel.CornerWindow(grid, np.full(grid.shape, value), .25, (0,), 1, kernel.UpdateStats())


def node(win, parent=None, shift=0.):
    faces = SimpleNamespace(rectangles=lambda: [(np.array([shift, 0.]), .3, .3, 0.)])
    spec = SimpleNamespace(grid=win.grid, faces=(0,))
    return Solve(0, faces, spec, win, parent, np.ones((2, 2), bool), win)


def test_stencil(kernel):
    grid = window(kernel).grid
    values = np.random.default_rng(42).normal(size=grid.shape)
    for q in [[.1, -.3, .9, np.pi - .01], [1., -1., 1., 3 * np.pi], [.3, .2, -1., -4.]]:
        idx, pts, weights = stencil(grid, np.array(q))
        assert np.all(weights > 0)
        assert weights.sum() == pytest.approx(1.)
        assert weights @ values[idx] == pytest.approx(grid.interpolate(values, np.array(q))[0])
        np.testing.assert_allclose(grid.interpolate(values, pts), values[idx], atol=1e-12)


def test_moving_fit_breaks_order_even_for_same_cells(kernel):
    old = node(window(kernel))
    same = ordering(kernel, node(window(kernel), old), 20.)
    assert same['ell_increased'] == same['target_lost'] == 0
    moved = ordering(kernel, node(window(kernel), old, .25), 20.)
    assert moved['occupied_lost'] == 0
    assert moved['target_lost'] > 0 and moved['target_gained'] > 0


def test_inherited_cap_and_near_zero_band(kernel):
    old = node(window(kernel, value=-.001))
    new = node(window(kernel, (.12, 0.), value=-.002), old)
    new.cold = window(kernel, (.12, 0.), value=.002)
    r = probe(kernel, new, np.array([.1, .1, .2, 3.]), 1000., 20.)
    assert r['forced_deficit_mm'] == pytest.approx(3.)
    assert r['extra_signed_mm'] == pytest.approx(1.)
    assert r['remesh_mm'] == pytest.approx(0.)
    band = band_errors(new.warm, new.cold, 1000.)
    assert band['nodes'] == band['warm_nonpositive_cold_positive'] == 7 * 7 * 3 * 8
    assert band['abs_p95_mm'] == pytest.approx(4.)


def test_refitted_corner_ignores_old_values_and_uses_old_activity(v0):
    from nav_core.robots import load_profile
    from nav_core.safety import HJFilter, place_faces

    def faces_at(x):
        return place_faces(v0, [(np.array([x, 0.]), np.array([3., 0.]), np.array([0., 1.])),
                                (np.array([x, 0.]), np.array([x, 3.]), np.array([1., 0.]))])

    profile = load_profile('burger')
    active = HJFilter(profile, v0, corners=True, corner_reuse=.02)
    xy = np.array([.5, .5])
    old, = active.corner_windows(faces_at(0.), xy)
    assert old.active.any()
    old.value.fill(-100.)  # Any inherited value would poison the entire overlapping window.
    new, = active.corner_windows(faces_at(.15), xy)
    assert active.corner_warm_solves == 1 and active.corner_prioritized > 0
    cold = HJFilter(profile, v0, corners=True, corner_warm=False)
    ref, = cold.corner_windows(faces_at(.15), xy)
    np.testing.assert_array_equal(new.value, ref.value)
    assert new.stats.point_updates == ref.stats.point_updates
    assert cold.corner_warm == 'cold'
    assert HJFilter(profile, v0, corner_warm=True).corner_warm == 'value'
    with pytest.raises(ValueError, match='corner_warm'):
        HJFilter(profile, v0, corner_warm='invalid')
