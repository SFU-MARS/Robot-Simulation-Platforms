"""MPPI feedback acts only on the next plan and only after actual actuation."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.qbot_feedback import Feedback, design, prefix
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.robots import load_profile
from nav_core.sim import run_episode


def plan():
    hi = np.array([.5, 1.])
    return SimpleNamespace(low=-hi, high=hi, u=np.tile([.4, .5], (3, 1)))


def test_separate_fitting_and_feedback_studies():
    settings = design('test', 'M4')
    assert settings['method'] == 'M4' and settings['arms'] == {'D':'last'}
    assert settings['face_tol_cells'] == 1. and 'short_face_support' not in settings
    support = design('test', support_probe=True)
    assert support['short_face_support'] and 'face_tol_cells' not in support
    assert support['arms'] == {'D':'last'}
    with pytest.raises(ValueError):
        design('dev', 'M5')
    with pytest.raises(ValueError):
        design('test', 'M5', support_probe=True)


@pytest.mark.parametrize('mode', ['shifted', 'zero', 'last', 'mean', 'decay'])
def test_unmodified_preserves_shift(mode):
    planner = plan()
    fb = Feedback(mode)
    fb(planner, planner.u[0], planner.u[:2])
    assert fb.count == 0
    np.testing.assert_array_equal(planner.u, plan().u)


@pytest.mark.parametrize('mode,expected', [('zero', [0.,0.]), ('mean', [-.125,0.]), ('last', [-.25,-.5])])
def test_two_actual_substeps(mode, expected):
    fb, planner = Feedback(mode), plan()
    applied = np.array([[0., .5], [-.25, -.5]])
    fb(planner, np.array([.5,.5]), applied)
    applied[:] = 0.
    assert fb.count == 1
    np.testing.assert_allclose(planner.u, np.tile(expected, (3,1)))


def test_decay_uses_last_control_and_clips():
    planner = plan()
    Feedback('decay', .5)(planner, np.array([.5,-.5]), np.array([[0., 0.], [-.5,.5]]))
    np.testing.assert_allclose(planner.u, [[-.5,1.],[-.1,1.],[.15,.75]])
    with pytest.raises(ValueError):
        Feedback('invalid')


def test_sim_feedback_receives_bounded_commands_and_skips_terminal_prefix():
    p = load_profile('qbot')
    case = json.loads((ROOT/'scenarios/qbot_dev.json').read_text())['cases'][0]
    world = worlds(p)[case['world']]['w']
    x0 = np.array(case['start'])
    events = []
    def control(x, goal, grid):
        events.append('plan')
        return np.array([0.,0.])
    def applied(u, us):
        events.append('feedback')
        np.testing.assert_allclose(us, [p.model.u_high, p.model.u_low])
        np.testing.assert_array_equal(u, [0.,0.])
    for goal, expected in [(x0[:2], ['plan']), (np.array([50.,50.]), ['plan','feedback']*2)]:
        events.clear()
        run_episode(p, world, x0, goal, SimpleNamespace(control=control), on_applied=applied,
                    t_max=2*p.ctrl_dt, safety=lambda *_: np.array([[10.,10.],[-10.,-10.]]))
        assert events == expected


def test_comparison_includes_first_modified_period():
    r = dict(state=[0.], nominal=[0.], commands=[[0.]], modified=True)
    prefix([r,r], [r,dict(r,state=[1.])])
    with pytest.raises(AssertionError):
        prefix([r], [dict(r, commands=[[1.]])])
