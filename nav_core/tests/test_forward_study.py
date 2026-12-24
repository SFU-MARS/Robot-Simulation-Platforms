"""Forward-only benchmark contracts, independent of the optional large NPZ."""
import json
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.run import common_study, options
from benchmarks.scenarios import ROOT, forward_config, replication_manifest, validate_set
from nav_core.robots import load_profile
from nav_core.safety.scene import forward_reach


def test_forward_radius_and_short_horizon():
    v = SimpleNamespace(dynamics_params=dict(vMin=.125, vMax=1., aMax=1.25), horizon=1.6)
    assert forward_reach(v, .05) == pytest.approx(.8)
    v.horizon = .2
    assert forward_reach(v, .05) == pytest.approx(.3)
    v.dynamics_params['vMin'] = 0.
    with pytest.raises(ValueError):
        forward_reach(v, .05)


def test_forward_manifest_and_feedback():
    cfg = common_study(feedback='shifted')
    path, selected = replication_manifest('qbot_forward', 'test', cfg)
    assert 'qbot_forward' not in cfg['robots']
    assert selected['robots']['qbot_forward'] == dict(cfg['robots']['qbot'], initial_speed=.1)
    assert selected['seed'] == 43
    data = json.loads(path.read_text())
    assert len(data['cases']) == 120
    validate_set(data, load_profile('qbot_forward'), selected, 'test')
    assert len({(c['world'], tuple(c['start'][:2]), tuple(c['goal'])) for c in data['cases']}) == 120
    for m in ('M4','M5'):
        opt = options(selected,'qbot_forward',m)
        assert opt == options(selected,'qbot',m)
        for mode in ('last','mean'):
            arm = forward_config(common_study(feedback=mode))
            assert options(arm, 'qbot_forward', m) == opt
    assert 'executed_feedback' not in selected


def test_forward_crop_compares_coincident_nodes():
    from benchmarks.forward_windows import compare
    def make(n):
        g = SimpleNamespace(n_xy=n, dx=[.05])
        return SimpleNamespace(grid=g, value=np.ones((n,n,2,3)))
    a, b = make(5), make(9)
    b.value[4,4,1,2] = -1.
    b.value[0,0] = -1.
    assert compare(a,b,.1)['optimistic'] == 1
    assert compare(b,a,.1)['optimistic'] == 0
    with pytest.raises(ValueError):
        compare(a,b,.15)


def test_first_divergence_uses_fifo_clock():
    from benchmarks.forward_report import divergence
    risk = {'h_mm': -1., 'best_slack_mm': -.5}
    a = dict(t=.1, state=[1.], nominal=[.5], commands=[[.5]], risk=risk)
    b = dict(a, commands=[[.1]])
    left = dict(decisions=[a,a])
    right = dict(decisions=[a,b], repairs=[dict(ready_s=.2)])
    delta = divergence(left, right, .1)
    assert delta['first_difference']['tick'] == 2 and delta['could_publish']
    right['repairs'][0]['ready_s'] = .2001
    with pytest.raises(ValueError, match='before first'):
        divergence(left, right, .1)


@pytest.mark.parametrize("speed_boundary", ["legacy", "constrained"])
def test_forward_solve_uses_horizon_seed_and_separate_grid(monkeypatch, speed_boundary):
    from nav_core.robots import ROBOTS_DIR
    from nav_core.safety import make_filter, load_v0
    p = load_profile('qbot_forward')
    path = ROBOTS_DIR.parent/p.base_value
    if not path.is_file():
        pytest.skip('optional forward V0')
    cfg = forward_config(common_study(feedback='shifted'))
    kind, opts = options(cfg, p.name, 'M5')
    gate = make_filter(p, kind, load_v0(path), corner_speed_boundary=speed_boundary, **opts)
    assert gate.corner_reach == pytest.approx(.8)
    assert gate._max_half() == pytest.approx(3.2)
    monkeypatch.setattr(gate._corner, 'solve_window', lambda *args, **kw: kw)
    kw = gate._solve_window(None, None, None)
    assert kw.get('speed_boundary', 'legacy') == speed_boundary
    assert kw['reach'] == pytest.approx(1.6)
    assert kw['max_sweeps'] == 8000 and kw['warm_start'] == 'active_set'
