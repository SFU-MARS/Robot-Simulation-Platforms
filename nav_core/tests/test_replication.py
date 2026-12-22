"""Checks for the standalone replication and the two feedback probes."""
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.qbot_feedback import design
from benchmarks.qbot_feedback_isolate import Isolate
from benchmarks.scenario_coverage import audit, check_disjoint, tag
from benchmarks.scenarios import ROOT


@pytest.mark.parametrize('robot', ['burger', 'qbot'])
def test_replication(robot):
    original, new = audit(robot, ROOT/'scenarios'/'seed43', False)
    assert (original['seed'], new['seed']) == (42, 43)
    assert original['worlds'] == new['worlds']
    assert sum(new['counts'].values()) == 120


def test_disjoint_positions_and_seeds():
    case = dict(world='a', start=[0, 0, 0], goal=[1, 1], scenario_seed=1, mppi_seed=2, lidar_seed=3)
    with pytest.raises(ValueError, match='position pair'):
        check_disjoint([case], [dict(case, start=[0, 0, 1])])
    with pytest.raises(ValueError, match='mppi_seed'):
        check_disjoint([case], [dict(case, goal=[1, 0], scenario_seed=4)])


def test_geometry_tags():
    case = dict(start=[0, 0, 2*np.pi], goal=[1, 0])
    clear = SimpleNamespace(distance=lambda xy: np.full(len(xy), .3))
    blocked = SimpleNamespace(distance=lambda xy: np.abs(xy[:, 0]-.5))
    assert tag(case, clear, .1, .02) == 'clear_aligned'
    assert tag(case, blocked, .1, .02) == 'blocked_other'
    case['start'][2] = np.pi
    assert tag(case, clear, .1, .02) == 'other'
    assert tag(case, blocked, .1, .02) == 'blocked_away'


def test_frozen_support_modes():
    for method in ('M4', 'M5'):
        spec = design('test', full_support=method)
        assert spec['method'] == method
        assert spec['short_face_support'] and 'face_tol_cells' not in spec
        assert spec['arms'] == {'D': 'last', 'D_mean': 'mean'}
        with pytest.raises(ValueError):
            design('dev', full_support=method)
        with pytest.raises(ValueError):
            design('test', full_last=method, full_support=method)


@pytest.mark.parametrize('policy,expected', [('first', [1, 1]), ('later', [0, 1]),
                                              ('shifted', [0, 0]), ('last', [1, 2]), ('mean', [1, 2])])
def test_feedback_gate(policy, expected):
    planner = SimpleNamespace(high=np.ones(2), u=np.zeros((30, 2)))
    update = Isolate(policy)
    for count in expected:
        update(planner, np.zeros(2), np.zeros((2, 2)))
        update(planner, np.zeros(2), np.eye(2))
        assert update.update.count == count
    if expected[-1]:
        np.testing.assert_allclose(planner.u[0], [.5, .5] if policy == 'mean' else [0., 1.])


def test_replication_cli_validates_new_manifest_without_launching(monkeypatch, tmp_path):
    import sys
    from benchmarks import run

    seen = []

    def check(data, profile, cfg, split):
        seen.append((data['seed'], cfg['seed'], profile.name, split, len(data['cases'])))
        raise RuntimeError('stop before controller evaluation')

    monkeypatch.setattr(run, 'validate_set', check)
    args = ['run', '--config', str(ROOT/'study.yaml'), '--robot', 'qbot', '--out', str(tmp_path/'new'),
            '--methods', 'M4', 'M5', '--replication']
    monkeypatch.setattr(sys, 'argv', args)
    with pytest.raises(SystemExit):
        run.main()
    monkeypatch.setattr(sys, 'argv', args+['--split', 'test', '--qbot-fit-study', '--short-face-support'])
    with pytest.raises(RuntimeError, match='before controller'):
        run.main()
    assert seen == [(43, 43, 'qbot', 'test', 120)]
    assert not (tmp_path/'new').exists()
