from types import SimpleNamespace

import numpy as np

from benchmarks.cbf_audit import CBFAudit, classify
from benchmarks.run import episode
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.robots import load_profile
from nav_core.safety.cbf_filter import cbf_controls


def test_rate_relaxation_preserves_the_successor_floor_and_counts():
    wall = SimpleNamespace(hj_margin=lambda z: z[:, 1])
    args = (np.array([-1.]), 1, .05, .2)
    x = np.array([0., .05, -1.2])
    calls = []
    strict, _, n = cbf_controls(wall, x, *args)
    relaxed, _, m = cbf_controls(wall, x, *args, relax_rate=True, on_failure=lambda *a: calls.append(a))
    assert n == m == len(calls) == 1
    assert strict[0, 0] == 1 and relaxed[0, 0] == -1
    assert classify(*calls[0][-2:]) == 'rate_only'
    for y, kind in ((.002, 'negative_next'), (-.01, 'already_negative')):
        x[1] = y
        us, _, fail = cbf_controls(wall, x, *args, relax_rate=True, on_failure=lambda *a: calls.append(a))
        assert fail == 1 and us[0, 0] == 1
        assert classify(*calls[-1][-2:]) == kind


def test_audit_is_observational_and_catches_scene_jump():
    class Barrier:
        corners = []
        faces = []
        def __init__(self, h):
            self.h = h
            self.v0 = SimpleNamespace(margin=lambda q, faces: np.array([.010]))

        def hj_margin(self, z):
            return np.full(len(z), self.h)

        def _v0_states(self, z):
            return z[None]

    audit = CBFAudit()
    gate = SimpleNamespace(model=Barrier(.003), units=SimpleNamespace(length=1.), to_model=np.array,
                           control_to_model=np.array, margin_model=0., n_sub=1, n_w=9, n_a=5, gamma=.2,
                           sub_dt=.05, four=False, relax_rate=False)
    x, u = np.array([0., 0., 0.]), np.array([.1])
    assert not audit.record(gate, x, u, 0)['crossed']
    gate.model = Barrier(-.002)
    gate.model.corners = [object()]
    event = audit.record(gate, x, u, 1)
    assert event['crossed'] and event['windows_changed']
    assert (event['old_mm'], event['h_mm'], event['primitive_mm']) == (3., -2., 10.)
    assert event['events'][0]['kind'] == 'already_negative'
    assert not event['events'][0]['dense_feasible']
    np.testing.assert_array_equal(x, np.zeros(3))


def test_cbf_audit_does_not_change_commands(v0, tmp_path):
    import json
    import yaml
    p = load_profile('burger')
    cfg = yaml.safe_load((ROOT / 'v1.yaml').read_text())
    cfg['t_max'] = 2.
    case = json.loads((ROOT / 'scenarios/burger_dev.json').read_text())['cases'][0]
    traces = []
    for enabled in (False, True):
        cfg['audit_cbf'] = enabled
        result = episode(p, worlds(p)[case['world']], case, cfg, 'mppi', 'M4', v0, tmp_path)
        traces.append(json.loads((tmp_path / 'burger_dev_000_M4.json').read_text()))
        if enabled:
            for r in traces[-1]['decisions']:
                assert r['risk']['h_mm'] == r['cbf']['h_mm']
                assert (r['risk']['best_slack_mm'] < 0) == bool(r['infeasible'])
            assert sum(len(r['cbf']['events']) for r in traces[-1]['decisions']) == result['cbf_infeasible']
    assert traces[0]['trajectory'] == traces[1]['trajectory']
    assert [r['commands'] for r in traces[0]['decisions']] == [r['commands'] for r in traces[1]['decisions']]
