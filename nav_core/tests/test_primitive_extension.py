"""A primitive seam is distinct from a corner window entry."""
from copy import copy

import numpy as np
import pytest

from nav_core.robots import load_profile
from nav_core.safety import Scene, make_filter
from nav_core.safety.scene import place_faces


def make_scene(v, segments=None):
    if segments is None:
        segments = [((-1., 0.), (1., 0.), (0., 1.))]
    return Scene(v, place_faces(v, segments), None, 0., 2.)


@pytest.mark.parametrize('asset', ['fake_v0', 'v0', 'v0_4d'])
def test_primitive_trace_on_faces_and_corners(request, asset):
    v = request.getfixturevalue(asset)
    scene = make_scene(v)
    xy = np.array([[1, 0], [0, -1], [1, 1], [-1, 0], [0, 1]], float)*v.reliable
    states = np.zeros((len(xy), v.dims))
    states[:, 2] = np.linspace(-2., 2., len(xy))
    if scene.four:
        states[:, 3] = np.linspace(.1, .9, len(xy))
    states[:, :2] = scene.faces.center[0] + xy*(1.-1e-8)
    outside = states.copy()
    outside[:, :2] += xy*2e-8
    inner = scene.hj_margin(states)
    raw = scene.hj_margin(outside)
    raw_value = scene.value(outside)
    scene.primitive_extension = True
    np.testing.assert_array_equal(scene.hj_margin(states), inner)
    new = scene.hj_margin(outside)
    np.testing.assert_allclose(new, inner, rtol=0., atol=2e-7)
    assert np.all(new >= raw)
    assert np.max(new-raw) > .01
    np.testing.assert_array_equal(scene.value(outside), raw_value)


def test_compose_faces_preserve_negative_and_distant_bounds(fake_v0):
    segments = [((-1., 0.), (1., 0.), (0., 1.)), ((2., -2.), (2., 2.), (-1., 0.))]
    q = np.array([[0., -.1, .1], [2.1, 0., .9], [1., 4.1, .2], [50., 50., -.4]])
    m = make_scene(fake_v0, segments)
    original = m.hj_margin(q)
    assert np.all(original[:2] < 0.)
    m.primitive_extension = True
    values = m.hj_margin(q)
    np.testing.assert_array_equal(values[[0, 1, 3]], original[[0, 1, 3]])
    parts = [make_scene(fake_v0, [s]) for s in segments]
    for part in parts:
        part.primitive_extension = True
    np.testing.assert_allclose(values, np.minimum(*(part.hj_margin(q) for part in parts)))
    empty = make_scene(fake_v0, [])
    empty.primitive_extension = True
    assert np.isposinf(empty.hj_margin(q)).all()


def test_opt_in_is_local_to_cbf_filter(fake_v0):
    profile = load_profile('burger')
    scene = make_scene(fake_v0)
    gate = make_filter(profile, 'hj_cbf', fake_v0, primitive_extension=True, window_extension=True)
    gate.apply_scene(np.array([0., 4., 0.]), np.zeros(1), scene)
    assert gate.model.primitive_extension and gate.model.window_extension
    assert not scene.primitive_extension and not scene.window_extension
    bad = copy(fake_v0)
    bad.encoding = 'quadratic'
    with pytest.raises(ValueError, match='requires linear'):
        make_filter(profile, 'hj_cbf', bad, corners=False, primitive_extension=True)
