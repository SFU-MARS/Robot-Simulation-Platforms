"""Exact small-chain enclosure tests and fixed candidate decision checks."""
from fractions import Fraction
from itertools import product

import numpy as np
import pytest

from benchmarks.a14_shift_audit import bound_actions
from benchmarks.a14_starts import pick


@pytest.mark.parametrize('skip', [0, 1, 4, 7])
def test_shifted_stale_ping_pong(skip):
    ell = list(map(Fraction, [3, 1, -1, 0, -2, 1]))
    K = 8

    def sweep(a, i):
        return (2*a[i]+a[(i+1)%len(a)]+max(a[i-1],a[(i+2)%len(a)]))/4

    delta = max(ell[i]-sweep(ell, i) for i in range(len(ell)))
    full = ell[:]
    upper = [ell[:], ell[:]]
    lower = [ell[:], ell[:]]
    for k in range(1, K+1):
        full = [min(ell[i], sweep(full, i)) for i in range(len(ell))]
        if k <= skip:
            continue
        d, a = k%2, (k-1)%2
        for i in range(min(K-k+1, len(ell))):
            upper[d][i] = min(ell[i], sweep(upper[a], i))
            lower[d][i] = min(ell[i]+k*delta, sweep(lower[a], i)+delta)
        for i, value in enumerate(full):
            assert lower[d][i]-k*delta <= value <= upper[d][i]


def test_shared_weights_and_fallback():
    lo, hi = np.array([.1]), np.array([.9])
    w = np.ones((3, 1))
    assert bound_actions(lo,hi,w,shared=False) is None
    assert bound_actions(lo,hi,w)==0
    eye = np.eye(3)
    assert bound_actions(np.array([1,.1,.3]),np.array([1,.2,.4]),eye)==1
    assert bound_actions(np.array([1,.1,.3]),np.array([1,.4,.4]),eye) is None
    assert bound_actions(np.array([1,-.2,-.3]),np.array([1,-.1,-.1]),eye)==-1
    assert bound_actions(np.array([1,.805,.7]),np.array([1,.805,.7]),eye) is None


def test_decision_certificates_at_all_corners():
    rng = np.random.default_rng(42)
    resolved = 0
    for _ in range(250):
        w = rng.dirichlet(np.ones(4),size=6)
        lo = rng.uniform(-.4,.5,4)
        hi = lo + rng.uniform(0,.15,4)
        choice = bound_actions(lo,hi,w)
        other = bound_actions(lo,hi,w,shared=False)
        assert other is None or choice==other
        if choice is not None:
            resolved += 1
            for p in product(*zip(lo,hi)):
                assert pick(w@p,.025)==choice
    assert 0<resolved<250
