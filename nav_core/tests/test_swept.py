from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.repair_regression import first_difference
from benchmarks.turn_intervention import warning, alternative
from nav_core.safety.swept import arc_bounds, command_path, constant_turns
from nav_core.safety.witness import arc_step


class Boxes(SimpleNamespace):
    def __len__(self):
        return len(self.beta)


def box(x, y, half_x, half_y, angle=0.):
    return Boxes(center=np.array([[x, y]]), beta=np.array([angle]),
                 half_len=np.array([half_x]), half_wid=np.array([half_y]))


def test_thin_obstacle_between_free_samples_and_partial_step():
    faces = box(.035, 0., .001, .01)
    z = np.zeros(3)
    for dt, expected in ((.025, False), (.05, True)):
        path = command_path(z, [0.], [dt])
        possible, certain = arc_bounds(faces, path[:, :2], [0.], [dt])
        assert bool(possible[0]) == bool(certain[0]) == expected
    assert arc_bounds([], path[:, :2], [0.], [dt])[0].shape == (1,)


def test_rotated_box_tangent_and_separating_axis():
    points = np.array([[[0., 0.], [.05, 0.]], [[0., .02], [.05, .02]]])
    possible, certain = arc_bounds(box(.025, 0., .002, .01, .73), points, 0., .05)
    np.testing.assert_array_equal(possible, [[True], [False]])
    np.testing.assert_array_equal(certain, possible)
    possible, certain = arc_bounds(box(.025, .005, .001, .005), points[0], 0., .05)
    assert possible[0] and not certain[0]
    # Bounding boxes overlap on both axes but this diagonal misses the corner.
    assert not arc_bounds(box(.01, .04, .005, .005), np.array([[0., 0.], [.05, .05]]), 0., .1)[0].any()


def test_curvature_band_and_constant_turn_batch():
    z = np.zeros(3)
    path = command_path(z, [1.], [.05])
    middle = command_path(z, [1.], [.025])[-1]
    faces = box(*middle[:2], .00004, .00004)
    possible, certain = arc_bounds(faces, path[:, :2], 1., .05)
    assert possible[0] and not certain[0]
    free, contact = constant_turns(faces, z, [-1., 0., 1.], steps=1)
    np.testing.assert_array_equal(free, [True, True, False])
    assert not contact.any()


def test_swept_bounds_against_dense_exact_arcs():
    rng = np.random.default_rng(42)
    z = np.array([.2, -.4, 1.7])
    rates = np.linspace(-1., 1., 9)
    pts = np.repeat(z[None], 9*2001, axis=0)
    arc_step(pts, rates.repeat(2001), np.tile(np.linspace(0., 2., 2001), 9))
    for _ in range(24):
        angle = rng.uniform(-np.pi, np.pi)
        pos = pts[rng.integers(len(pts)), :2] + rng.normal(0., .04, 2)
        faces = box(*pos, .07, .03, angle)
        free, certain = constant_turns(faces, z, rates)
        c, s = np.cos(angle), np.sin(angle)
        local = (pts[:, :2]-pos) @ np.array([[c, -s], [s, c]])
        distance = (np.abs(local)-[.07, .03]).max(axis=1).reshape(9, -1).min(axis=1)
        assert np.all(distance[free] > 0)
        assert np.all(distance[certain] <= .0005 + 1e-12)


def test_warning_and_equal_end_are_separate_from_infeasibility():
    r = dict(now=1, after=0, same_end=1, h=3., fail=False)
    assert warning(r) and not warning(r, fixed_end=True)
    for kw in [dict(now=0), dict(after=1), dict(h=0), dict(h=None), dict(fail=True)]:
        assert not warning(dict(r, **kw))


def test_intervention_can_only_choose_a_strictly_feasible_turn(monkeypatch):
    def trials(faces, state, rates, **kw):
        return (np.array(rates) == 1.) & (state[0] == 0.), None
    monkeypatch.setattr('benchmarks.turn_intervention.constant_turns', trials)
    scene = SimpleNamespace(faces=[], hj_margin=lambda p: np.ones(len(p)))
    gate = SimpleNamespace(model=scene, gamma=.2, margin_model=0.)
    flag, choice = alternative(gate, np.zeros(3), .1, np.zeros(4))
    assert flag
    np.testing.assert_array_equal(choice, np.ones(4))
    scene.hj_margin = lambda p: np.array([1., .79, .9, 1., 1.])
    assert alternative(gate, np.zeros(3), .1, np.zeros(4)) == (True, None)


def test_counterfactual_needs_identical_state_and_nominal():
    a = dict(state=[.1, .2, .3], nominal=[.2], commands=[[.2], [.2]])
    b = dict(a, commands=[[.2], [-1.]])
    assert first_difference([a], [b])['k'] == 1
    with pytest.raises(AssertionError):
        first_difference([a], [dict(b, nominal=[.1])])
