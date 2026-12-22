"""Fixed-scene regressions for the two opt-in HJ-CBF boundary treatments."""
from types import SimpleNamespace

import numpy as np
import pytest

from nav_core.robots import load_profile
from nav_core.safety import Scene, make_filter
from nav_core.safety.cbf_filter import cbf_controls
from nav_core.safety.scene import import_corner


def window(value=.3, four=False, center=(1.025, 0.)):
    c = import_corner()
    cls = c.WindowGrid4D if four else c.WindowGrid
    grid = cls.around(center, 1.5, .25, 8)
    # Margin in the inset is value + y. Its maximizer is the hard left turn.
    field = (value + grid.states()[:, 1]).reshape(grid.shape)
    return c.CornerWindow(grid, field, .5, (), 1, None)


def scene(*windows, four=False, raw=1.):
    model = Scene.__new__(Scene)
    model.four, model.corners, model.faces = four, windows, []
    model.v0 = SimpleNamespace(alpha=1., margin=lambda q, faces: np.full(len(q), raw))
    return model


def project(model, **kw):
    return cbf_controls(model, np.zeros(3), np.array([0.]), 1, .05, .2, **kw)


def test_unchanged_strict_accounting_and_one_step_rescue():
    model = scene(window())
    events = []
    u, modified, failures = project(model)
    assert failures == 1 and modified and u[0, 0] == 1
    u, modified, failures = project(model, window_entry=True, on_entry=lambda *e: events.append(e))
    assert failures == 1 and not modified and u[0, 0] == 0
    assert len(events) == 1 and events[0][0] == 0
    assert events[0][2] > events[0][3] >= .05
    model.window_extension = True
    u, modified, failures = project(model)
    assert not failures and not modified and u[0, 0] == 0


@pytest.mark.parametrize("value", [-.2, .02, .30, .99])
def test_entry_respects_negative_next_travel_floor_existing_constraint_and_strict_success(value):
    model = scene(window(value))
    if value == .30:  # an already active window independently blocks the nominal
        existing = window(1., center=(0., 0.))
        existing.value -= 8 * existing.grid.states()[:, 0].reshape(existing.grid.shape)
        model.corners += (existing,)
    baseline = project(model)
    candidate = project(model, window_entry=True)
    np.testing.assert_array_equal(baseline[0], candidate[0])
    assert baseline[1:] == candidate[1:]


def test_multiple_incoming_windows_each_must_pass_and_margin_is_subtracted():
    model = scene(window(), window(.08))
    # The lower incoming margin is positive but below one substep of travel after the requested buffer.
    assert project(model, window_entry=True, margin=.04)[0][0, 0] == 1
    z = np.zeros(3)
    assert not model.entry_candidates(z, np.array([[.05, 0, 0]]), -.01, np.array([.3]), .2, 0, .05).any()


def test_extension_preserves_inset_and_closes_entry_and_outer_cutoff():
    w = window()
    model = scene(w)
    x = np.array([-.47501, -.475, -.47499, .025-1e-8, .025+1e-8, .3, .9])
    q = np.column_stack((x, np.zeros((len(x), 2))))
    raw = model.hj_margin(q)
    assert raw[3] - raw[4] > .69
    model.window_extension = True
    new = model.hj_margin(q)
    np.testing.assert_allclose(new[:3], 1.)
    np.testing.assert_allclose(new[3:5], .3, atol=2e-8)
    np.testing.assert_allclose(new[4:], raw[4:])
    assert np.all(new <= raw)
    np.testing.assert_array_equal(q[:, 0], x)


def test_extension_preserves_speed_heading_and_overlap_order():
    w = window(four=True)
    states = w.grid.states()
    w.value = (states[:, 2] + .1*np.cos(states[:, 3])).reshape(w.grid.shape)
    q = np.array([[0., 0., np.pi, .4], [0., 0., 0., .5]])
    extra = .025*.5/(.5-.025)
    for corners in [(w, window(.45, four=True)), (window(.45, four=True), w)]:
        m = scene(*corners, four=True)
        m.window_extension = True
        np.testing.assert_allclose(m.hj_margin(q), [.3+extra, .45+extra])


def test_only_strict_corner_filter_can_enable_policy(fake_v0):
    p = load_profile("burger")
    gate = make_filter(p, "hj_cbf", fake_v0, window_extension=True)
    model = scene(window())
    gate.apply_scene(np.zeros(3), np.array([0.]), model)
    assert gate.model.window_extension and not model.window_extension
    for kwargs in (dict(window_entry=True, corners=False), dict(window_extension=True, window_entry=True),
                   dict(window_entry=True, relax_rate=True), dict(window_extension=True, relax_rate=True)):
        with pytest.raises(ValueError):
            make_filter(p, "hj_cbf", fake_v0, **kwargs)
