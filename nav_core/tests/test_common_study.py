"""Regression coverage for comparable feedback and the forward-only 4D pilot."""
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.executed_feedback import Feedback
from benchmarks.forward_qbot import FLOOR, forward_profile
from benchmarks.replication_report import feedback_check, loss
from benchmarks.run import common_study, options
from nav_core.robots import load_profile


@pytest.mark.parametrize('robot,dt,meters', [('burger', .2, .03), ('qbot', .1, .06)])
def test_common_rules(robot, dt, meters):
    cfg = common_study()
    p = load_profile(robot)
    assert cfg['executed_feedback'] == 'mean'
    assert p.ctrl_dt == dt
    for m in ('M4', 'M5'):
        kind, kwargs = options(cfg, robot, m)
        assert kind == 'hj_cbf' and kwargs['primitive_extension']
        assert kwargs['face_tol_cells']*p.map.resolution == pytest.approx(meters)
        assert kwargs['short_face_support'] and kwargs['placement'] == 'inward'
        assert kwargs.get('window_extension', False) == kwargs['corners'] == (m == 'M5')


def test_mean_burger_uses_all_four_equal_substeps():
    planner = SimpleNamespace(high=np.ones(1), u=np.zeros(30))
    feedback = Feedback('mean')
    feedback(planner, np.array([.2]), np.array([[1.], [0.], [0.], [-.5]]))
    np.testing.assert_allclose(planner.u, .125)
    feedback(planner, np.array([.5]), np.full((4, 1), .5))
    assert feedback.count == 1
    np.testing.assert_allclose(planner.u, .125)


def test_forward_only_floor_and_no_reverse_asset():
    base = load_profile('qbot')
    p = forward_profile(base)
    assert base.phys['v_min'] < 0 and p.base_value is None
    end = p.model.step(np.array([0., 0., 0., .2]), [-.5, 0.], 1.)
    np.testing.assert_allclose(end, [.11, 0., 0., FLOOR])
    with pytest.raises(ValueError):
        forward_profile(load_profile('burger'))


def test_feedback_completed_only():
    trace = dict(feedback_count=1, decisions=[{'modified': True}]*2)
    feedback_check({'status':'reached'}, trace, None)
    with pytest.raises(ValueError):
        feedback_check({'status':'timeout'}, trace, None)


def test_loss_excludes_planned_steps_at_and_after_contact(monkeypatch):
    sample = dict(t=1., h_mm=.1, raw_mm=.1, map_delta_mm=0., best_mm=-1., dense_mm=-1.,
                  selected_mm=-1., slack_mm=-1., turn_gap_mm=-.1, clearance_mm=1.)
    monkeypatch.setattr('benchmarks.replication_report.probe',
                        lambda *args: [sample, dict(sample, t=1.05, h_mm=-1.)])
    row = dict(time_s=1.025, id='test', world='hj', cbf_infeasible='1')
    result = loss((None, row))
    assert result['within_step'] is None and result['no_dense_nonnegative'] is None
    assert result['first_negative_start'] is None
