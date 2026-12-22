"""Experiment A contracts independent of machine timing and navigation outcomes."""
import numpy as np
import pytest

from benchmarks.a_scenarios import generate, load, reference
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import CostMap, make_nominal
from nav_core.robots import load_profile


def test_local_mppi_keeps_obstacle_cost_without_global_guidance(monkeypatch):
    from nav_core.nominal import mppi
    grid = OccupancyGrid((-1, -1), (2, 2), 0.02, model='logodds')
    grid.logodds[:75, 63:66] = 4.
    goal, q = (.6, 0.), np.array([[0., 0.], [.3, 0.], [5., 5.]])
    distance, obstacle = CostMap(grid, goal, .1).lookup(q)
    assert distance[0] > 1.2
    monkeypatch.setattr(mppi, 'dijkstra', lambda *a, **k: pytest.fail('global planner called'))
    local, clearance = CostMap(grid, goal, .1, 'euclidean').lookup(q)
    np.testing.assert_allclose(local, [.6, .3, 1e3])
    np.testing.assert_array_equal(clearance, obstacle)
    with pytest.raises(ValueError):
        CostMap(grid, goal, .1, 'bad')


@pytest.mark.parametrize('name', ['burger', 'qbot_forward'])
def test_local_mppi_seed_and_scenario_strata(name):
    data = load()
    cfg, design = data['study'], data['design']
    p = load_profile(name)
    cases = [c for c in data['cases'] if c['robot'] == name]
    assert len(cases) == 16 and len(design['controllers'])*len(design['methods']) == 9
    assert generate(name, 0, cfg, design) == cases[0]
    assert [c['world'] for c in cases[12:]] == design['controls']
    for i, c in enumerate(cases):
        assert len(c['goal']) == 2 and len(c['start']) == p.model.n_state
        assert reference(p, c, cfg).validate(c) == pytest.approx(c['reference_m'])
        if i < 12:
            lo, hi = design['angle_bins_deg'][i//4]
            assert c['world'] == 'L' and lo <= c['angle_deg'] < hi
            assert c['chord_clearance_m'] < 0
        if p.model.n_state == 4:
            edges, val = design['velocity_edges'], c['start'][3]
        else:
            edges, val = design['burger_distance_edges_m'], np.linalg.norm(c['start'][:2])
        assert edges[i%4] <= val < edges[i%4+1]
    grid = OccupancyGrid((-3., -3.), (6., 6.), .1)
    a, b = [make_nominal(p, 'local_mppi', seed=42) for _ in range(2)]
    assert make_nominal(p).goal_cost == 'geodesic' and a.goal_cost == 'euclidean'
    for _ in range(2):
        u, v = [m.control(cases[0]['start'], cases[0]['goal'], grid) for m in (a, b)]
        np.testing.assert_array_equal(u, v)
        np.testing.assert_array_equal(a.u, b.u)


def test_a1_dense_reference_and_sign_counts():
    pytest.importorskip('numba')
    from benchmarks.a_values import corner, full_grid3, compare
    g = corner.WindowGrid.around(np.zeros(2), .6, .1, 12)
    step = corner.Stepper(g, corner.cfl_dt(g))
    term = np.random.default_rng(42).normal(size=g.shape).astype('f')
    ref = term
    for _ in range(3):
        ref = np.minimum(ref, step.step(ref, term))
    np.testing.assert_allclose(full_grid3(g, term, 2.5*step.dt), ref, atol=1e-6)
    signs = compare(np.array([0., 1., 0.]), np.array([-1., -1., 0.]),
                    np.array([-1., 0., -1.]), np.array([True, True, False]))
    assert signs == dict(n=2, direct_negative=1, primitive_miss=1, repaired_miss=0,
                         primitive_extra=0, repaired_extra=1)


def test_pairs_stop_at_first_command_change():
    pytest.importorskip('numba')
    from benchmarks.a_report import paired
    def tick(t, h, u):
        return dict(t=t, state=[t], nominal=[0.], commands=[u], risk=dict(h_mm=h))
    a = dict(decisions=[tick(0, 1., 0), tick(.1, .1, 0), tick(.2, 1., 0)])
    b = dict(decisions=[tick(0, .9, 0), tick(.1, -.1, 1), tick(.3, 3., 0)])
    assert paired(a, b) == dict(t_lower_h=0., t_action_change=.1)
    with pytest.raises(ValueError, match='raised'):
        paired(b, a)
