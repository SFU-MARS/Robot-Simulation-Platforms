"""Check the two independent controller probes without running a PDE."""
import numpy as np
import pytest

from benchmarks.qbot_replan import Stall, first
from nav_core.safety.cbf_filter import cbf_controls


@pytest.mark.parametrize("count,margin", [(24, .04), (25, .12)])
def test_stall_uses_completed_periods_and_refills(count, margin):
    monitor = Stall()
    for i in range(131):
        expected = margin if 50 <= i < 80 or i == 130 else .08
        assert monitor.before(i, [0, 0]) == expected
        monitor.after(i, [0, 0], i % 80 < count)
    assert monitor.events == [[50, margin], [130, margin]]


def test_no_trigger_if_any_recent_position_left_ball():
    rows = [dict(state=[0., 0.], modified=True) for _ in range(51)]
    rows[12]['state'][0] = .051
    assert first(rows) is None
    rows[12]['state'][0] = .05
    assert first(rows) == [50, .12]


def choose(successors, *, penalize=True, h=.1, **extra):
    class Field:
        def hj_margin(self, states):
            # Stable order is nominal, left, right.
            return np.array([h] if len(states) == 1 else successors)
    commands, _, failures = cbf_controls(Field(), np.zeros(3), [0.], 1, .05, .2,
                                         n_w=3, penalize_slack=penalize, **extra)
    return commands.item(), failures


def test_penalty_only_changes_strict_failures_and_retains_counts():
    assert choose([.07, .071, .06], penalize=False) == (-1., 1)
    assert choose([.07, .071, .06]) == (0., 1)
    assert choose([.02, .071, .06]) == (-1., 1)
    assert choose([.09, .1, .1]) == (0., 0)
    assert choose([.079, .081, .09]) == (-1., 0)
    assert choose([-.00001, .00001, -.01], h=.001) == (-1., 1)
    assert choose([-.001, -.0009, -.01]) == (-1., 1)
    with pytest.raises(ValueError, match='penalize_slack'):
        choose([.1]*3, relax_rate=True)
