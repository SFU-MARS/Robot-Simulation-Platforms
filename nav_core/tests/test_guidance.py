import json
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from benchmarks.collision import turn_bound
from benchmarks.compare_guidance import compare
from benchmarks.guided import GuidedMPPI
from benchmarks.run import episode, main, write_rows
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import load_profile


def test_turn_bound_checks_heading_and_finite_wall():
    p = load_profile('burger')
    world = worlds(p)['gap0.35']['w']
    # Approaching the same x coordinate through the opening does not imply a wall strike.
    traj = [[-.22, 0., 0.], [-.22, .7, np.pi], [-.22, .7, 0.]]
    bound = turn_bound(p, world, traj, 4, 1, .025)
    assert bound['index'] == 2 and bound['t'] == .05
    assert bound['required_m'] == pytest.approx(.1)
    assert bound['available_m'] == pytest.approx(.071)


def test_penalty_units_and_shared_scene():
    p = load_profile('qbot')
    calls = []

    def query(z):
        calls.append('query')
        assert z.shape == (4, 4)
        np.testing.assert_allclose(z[:, :2], .5)
        np.testing.assert_allclose(z[:, 2], 2*np.pi-.5)
        np.testing.assert_allclose(z[:, 3], .5)
        return np.array([.03, .01, .02, 0.]) / p.units.length

    scene = SimpleNamespace(hj_margin=query)
    gate = SimpleNamespace(four=True, units=p.units, margin=.01,
                           scene=lambda x, grid: calls.append('prepare') or scene,
                           apply_scene=lambda x, u, model: calls.append(model) or u)
    states = np.tile([.8, .8, -.5, .4], (3, 2, 1))
    states[1] = 0
    initial = states.copy()
    planner = SimpleNamespace(H=3, control=lambda x, goal, grid, rollout_cost: rollout_cost(states))
    guided = GuidedMPPI(planner, gate, [1, 3], .01, .5)
    u = guided.control(None, None, None)
    np.testing.assert_allclose(u, [0., 2.5], atol=1e-12)
    np.testing.assert_array_equal(states, initial)
    assert guided.filter(None, u, None) is u
    assert calls == ['prepare', 'query', scene]
    with pytest.raises(RuntimeError, match='missing scene'):
        guided.filter(None, u, None)


@pytest.mark.parametrize('steps', [[0], [4], [1, 1], [], [1.1]])
def test_invalid_steps(steps):
    with pytest.raises(ValueError, match='steps'):
        GuidedMPPI(SimpleNamespace(H=3), None, steps, .01, 1.)


def test_rollout_cost_affects_weights():
    p = load_profile('qbot')
    grid = OccupancyGrid.from_profile(p)
    planner = make_nominal(p, 'mppi', horizon=3, seed=41)
    x = np.zeros(4)
    goal = [1., 0.]
    target = []

    def select(rollout):
        target.append(rollout[0, 1, 3] / planner.dt)
        cost = np.full(planner.N, 1.e5)
        cost[1] = 0.
        return cost

    u = planner.control(x, goal, grid, rollout_cost=select)
    assert u[0] == pytest.approx(target[0])
    with pytest.raises(ValueError, match='finite'):
        planner.control(x, goal, grid, rollout_cost=lambda z: np.full(len(z[0]), np.nan))


def test_zero_weight_and_matched_report(tmp_path, v0_4d):
    profile = load_profile('qbot')
    base = yaml.safe_load((ROOT/'v1.yaml').read_text())
    base.update(t_max=.4, split='dev', nominal='mppi', selected={'M4': 'hj_cbf'})
    case = json.loads((ROOT/'scenarios/qbot_dev.json').read_text())['cases'][0]
    a, c = tmp_path/'a', tmp_path/'c'
    configs = [base, dict(base, guidance=dict(steps=[1, 3], buffer_m=.01, weight=0.))]
    traces = []
    for folder, config in zip((a, c), configs):
        out = folder/'trajectories'
        out.mkdir(parents=True)
        r = episode(profile, worlds(profile)[case['world']], case, config, 'mppi', 'M4', v0_4d, out)
        write_rows(folder/'episodes.csv', [r])
        (folder/'scenarios.json').write_text(json.dumps(dict(cases=[case])))
        (folder/'resolved_config.yaml').write_text(yaml.safe_dump(config))
        (folder/'metadata.json').write_text(json.dumps(dict(config_sha256='a', manifest_sha256='b',
                                                            v0_sha256='c', fast_brt='d', source_sha256={})))
        traces.append(json.loads(next(out.glob('*.json')).read_text()))
    assert traces[0]['trajectory'] == traces[1]['trajectory']
    assert compare([a], [c], 'M4')['hj_cost_ms_p50_p95'] == [0., 0.]
    with pytest.raises(ValueError, match='duplicate'):
        compare([a, a], [c], 'M4')
    (c/'scenarios.json').write_text(json.dumps(dict(cases=[dict(case, mppi_seed=0)])))
    with pytest.raises(ValueError, match='unmatched'):
        compare([a], [c], 'M4')


@pytest.mark.parametrize('args', [['--split', 'test'], ['--nominal', 'pursuit'], ['--methods', 'M0']])
def test_option_c_scope(args, monkeypatch, tmp_path):
    monkeypatch.setattr(sys, 'argv', ['run', '--robot', 'qbot', '--option-c', '--methods', 'M4',
                                      '--out', str(tmp_path/'run'), *args])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert not (tmp_path/'run').exists()
