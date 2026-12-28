"""Independent tests for one-step composition at a face switch."""
import numpy as np
import pytest

from benchmarks.a12_switching import switch_mask
from fast_brt.theory_reference import MonotoneReference


def operator(nv):
    return MonotoneReference((7, 7, nv, 8), 0.1, 0.1,
        np.arange(8) * np.pi/4, np.linspace(.1, 1., nv), a_max=1. if nv > 1 else 0.)


def test_switch_between_nodes_without_tie():
    op = operator(1)
    left = np.ones(op.shape)
    right = np.ones(op.shape)
    left[:4] = 0.
    right[4:] = 0.
    assert np.all(abs(left-right) == 1.)
    cross = switch_mask(right < left, op)
    assert cross[3, 2, 0, 0] and not cross[3, 2, 0, 4]
    cap = np.full_like(left, 2.)
    s = np.minimum(op.step_numpy(left, cap), op.step_numpy(right, cap))
    u = op.step_numpy(np.minimum(left, right), cap)
    assert s[3, 2, 0, 0] > u[3, 2, 0, 0]


def test_speed_and_periodic_heading():
    op = operator(3)
    win = np.zeros(op.shape, dtype=bool)
    win[3, 3, 0, 0] = True
    mask = switch_mask(win, op)
    assert mask[3, 3, 0, -1] and mask[3, 3, 1, 0]
    assert not mask[3, 3, -1, 0]
    assert not mask[[0, -1]].any() and not mask[:, [0, -1]].any()


@pytest.mark.parametrize('nv', [1, 3])
def test_joint_cap_and_overlapping_stencils(nv):
    op = operator(nv)
    rng = np.random.default_rng(14)
    w = rng.normal(size=(3, *op.shape))
    terminal = rng.normal(size=w.shape)
    union = w.min(axis=0)
    owner = w.argmin(axis=0)
    mask = switch_mask(owner, op)
    joint = op.step_numpy(union, terminal.min(axis=0))
    separate = np.minimum.reduce([op.step_numpy(a, b) for a, b in zip(w, terminal)])
    assert np.all(separate >= joint)
    assert np.array_equal(separate[~mask], joint[~mask])
