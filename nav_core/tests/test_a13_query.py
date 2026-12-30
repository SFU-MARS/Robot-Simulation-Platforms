from itertools import product

import numpy as np
import pytest

from benchmarks.a13_query import bounds, decide, initialize


def test_decision_needs_first_possible_candidate():
    assert decide(np.array([-.1,.3]), np.array([.1,.4])) is None
    assert decide(np.array([-.1,0.]), np.array([-.01,.4])) == 1
    assert decide(np.array([0.,-.2]), np.array([1.,.1])) == 0
    assert decide(np.array([-.3,-.4]), np.array([-.1,-.2])) == -1
    assert decide(np.array([1.]), np.array([0.])) is None


def test_shared_extrema_match_box_corners():
    w = np.array([[.5,.25,.25],[.5,.5,0.],[.25,0.,.75]])
    d = w[1:]-.8*w[0]
    q = dict(w=w, indices=np.arange(3), pos=np.maximum(d,0), neg=np.minimum(d,0))
    lo = np.array([-2.,0.,1.])
    hi = np.array([0.,1.,3.])
    x = np.array(list(product(*zip(lo,hi))))
    slacks = x@d.T
    pairs = bounds(q,lo,hi)
    a,b = pairs['shared']
    np.testing.assert_allclose(a,slacks.min(axis=0))
    np.testing.assert_allclose(b,slacks.max(axis=0))
    assert (a>=pairs['independent'][0]).all() and (b<=pairs['independent'][1]).all()


def test_new_terminal_clamps_and_replaces_boundary():
    old = np.full((4,4),2.)
    new = old.copy()
    new[0,1] = -1.
    new[2,1] = .25
    lo,hi,shift = initialize(new,(old,old-1,old))
    assert shift==3 and hi[2,1]==.25 and lo[2,1]==-1
    for w in (lo,hi):
        np.testing.assert_array_equal(w[[0,-1]],new[[0,-1]])
        np.testing.assert_array_equal(w[:,[0,-1]],new[:,[0,-1]])
    with pytest.raises(ValueError):
        initialize(old,(new,lo,hi))
