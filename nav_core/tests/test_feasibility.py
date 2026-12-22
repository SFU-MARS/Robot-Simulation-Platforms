import numpy as np
import pytest

from benchmarks.early_warning import score
from nav_core.safety.feasibility import FeasibilityMonitor


def test_causal_margin_warning_and_reset():
    m = FeasibilityMonitor()
    assert not m.update(0., 10., 0, 1)['warning']
    obs = m.update(.1, 8., 0, 1)
    assert obs['warning'] and obs['stale_warning'] and obs['eta_s'] == pytest.approx(.4)
    assert not m.update(.2, 7., 0, 0)['stale_warning']
    assert not m.update(.3, 3., 1, 1)['warning']
    assert not m.update(.4, 1., 0, 1)['warning']
    assert not m.update(.5, -1., 0, 1)['warning']
    assert not m.update(.6, np.inf, 0, 0)['warning']
    assert not m.update(.7, None, 0, 0)['warning']
    assert not m.update(.8, 8., 0, 0)['warning']
    assert not m.update(1.4, 1., 0, 1)['warning']


def test_warning_scores_only_future_run_onsets_and_separates_scene_jumps():
    def row(t, h, fail=False, jump=False):
        return dict(t=t, corner_stale=1, infeasible=int(fail), risk=dict(forced_drop=False),
                    cbf=dict(h_mm=h, crossed=jump, windows_changed=jump, primitive_mm=2.))

    rows = [row(0., 9.), row(.1, 7.), row(.2, -1., True, True), row(.3, -2., True),
            row(.4, 9.), row(.5, 7.)]
    s = score(rows)
    assert s['onsets'] == [.2] and s['lead_s'] == pytest.approx([.1])
    assert s['crossing_lead_s'] == pytest.approx([.1])
    assert s['warnings'] == 2 and s['hits'] == s['censored'] == 1
    assert score(rows, forced_only=True)['lead_s'] == [None]
    rows[2]['cbf']['primitive_mm'] = -1.
    assert not score(rows)['crossings']


def test_deadline_budget_uses_previous_warning_only_for_covering_windows():
    from nav_core.safety.scheduling import latest_start
    risk = dict(warning=True, eta_s=.5, best_slack_mm=1., h_mm=4.)
    # 1 m at .5 m/s leaves 2 s. Subtract .6 s of estimated service.
    assert latest_start(1., .5, .6, False, risk, .1) == pytest.approx(1.4)
    assert latest_start(1., .5, .6, True, risk, .1) == pytest.approx(-.2)
    risk['best_slack_mm'] = -.2
    assert latest_start(1., .5, .6, True, risk, .1) == pytest.approx(-.6)
    assert latest_start(-1., .5, .6, False, None, .1) == pytest.approx(-.6)


def test_publication_clock_hides_results_until_specified_scan():
    from benchmarks.publication_ablation import PublicationClock
    clock = PublicationClock([2, 5])
    f = clock.submit(lambda: 12)
    clock.advance(1, .1)
    assert not f.done()
    with pytest.raises(RuntimeError):
        clock.submit(lambda: 13)
    clock.advance(2, .2)
    assert f.done() and f.result() == 12
    clock.advance(5, .5)
    assert clock.releases == [2]
    with pytest.raises(ValueError):
        PublicationClock([5, 2])


def test_margin_guard_retains_strict_constraint_and_reports_failure():
    from types import SimpleNamespace
    from nav_core.safety.cbf_filter import cbf_controls
    wall = SimpleNamespace(hj_margin=lambda z: z[:, 1])
    x = np.array([0., .1, 0.])
    u = np.array([-1.])
    a, _, n = cbf_controls(wall, x, u, 1, .05, .2)
    b, _, m = cbf_controls(wall, x, u, 1, .05, .2, maximize_margin=True)
    assert n == m == 0 and a[0, 0] == -1 and b[0, 0] == 1
    x[2] = -1.2
    c, _, n = cbf_controls(wall, x, u, 1, .05, .2)
    d, _, m = cbf_controls(wall, x, u, 1, .05, .2, maximize_margin=True)
    assert n == m == 1
    np.testing.assert_array_equal(c, d)


def test_study_profile_keeps_frozen_inputs_and_isolates_repair():
    import yaml
    from benchmarks.run import options
    from benchmarks.scenarios import ROOT

    v1, study = [yaml.safe_load((ROOT / f'{name}.yaml').read_text()) for name in ('v1', 'study')]
    for key in v1:
        if key in ('repair', 'cbf'):
            assert all(study[key][k] == v for k, v in v1[key].items())
        else:
            assert study[key] == v1[key]
    for robot in ('burger', 'qbot'):
        (a, plain), (b, repaired) = [options(study, robot, m) for m in ('M4', 'M5')]
        assert a == b == 'hj_cbf'
        assert plain.pop('corners') is False and repaired.pop('corners') is True
        assert all(repaired[k] == v for k, v in plain.items())
        assert repaired['corner_warm'] == 'active_set' and repaired['corner_queue'] == 'fifo'
        assert not repaired['corner_local_cfl'] and not plain['guard_on_warning'] and not plain['relax_rate']
