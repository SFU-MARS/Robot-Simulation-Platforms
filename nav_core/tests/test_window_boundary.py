from types import SimpleNamespace

import numpy as np

from benchmarks.window_boundary import inspect_step


class Window:
    def __init__(self, edge, margin):
        self.edge, self.margin = edge, margin

    def covers(self, states):
        return states[:, 0] >= self.edge

    def grid_values(self, states):
        return self.margin + states[:, 1]

    def solve(self):
        return self


class Scene:
    def __init__(self, *windows):
        self.corners = windows

    def _v0_states(self, states):
        return states

    def hj_margin(self, states):
        out = np.ones(len(states))
        for w in self.corners:
            out = np.minimum(out, np.where(w.covers(states), w.grid_values(states), np.inf))
        return out


def gate():
    return SimpleNamespace(four=False, n_w=9, n_a=5, sub_dt=.05, gamma=.2, margin_model=0.,
                           units=SimpleNamespace(length=1.), v0=SimpleNamespace(alpha=1.),
                           plant_model=None, controls_to_phys=lambda u: u)


def test_entry_failure_isolated_from_overlapping_window():
    scene = Scene(Window(-1., .8), Window(.025, .3))
    event = inspect_step(gate(), scene, np.zeros(3), np.zeros(1), [1.])
    assert event['entry'] and not event['exit']
    assert event['actual']['fail'] and event['worst_next_mm'] > 0
    assert event['actual']['h_mm'] == 800
    assert event['nominal_drop_mm'] == 500
    assert not event['without_entry']['fail'] and not event['continued']['fail']
    assert event['continued']['u'] == event['relaxed']['u'] == [0.]
    assert len(scene.corners) == 2


def test_entry_does_not_hide_negative_successors():
    event = inspect_step(gate(), Scene(Window(.025, -.1)), np.zeros(3), np.zeros(1), [1.])
    assert event['best_next_mm'] < 0
    assert event['actual'] == event['relaxed']


def test_no_crossing_and_exit():
    scene = Scene(Window(-.025, .3))
    assert inspect_step(gate(), scene, np.zeros(3), np.zeros(1), [0.]) is None
    event = inspect_step(gate(), scene, np.array([0., 0., np.pi]), np.zeros(1), [0.])
    assert event['exit'] and not event['entry'] and not event['actual']['fail']
    assert event['nominal_drop_mm'] == 0
