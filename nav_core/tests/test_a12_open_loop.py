import numpy as np
import pytest

from benchmarks.a12_candidate import descent_allowance
from benchmarks.a12_open_loop import events
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.theory_reference import MonotoneReference


def test_open_clock():
    for phase in (0, 30, 49):
        ticks = events(5, phase)
        assert [t for t, is_query, k in ticks if is_query] == list(range(phase,500,50))
        assert [t for t, is_query, k in ticks if not is_query] == [100,200,300,400]
        assert all(k == t//100 for t, _, k in ticks)
        assert ticks == sorted(ticks)
    with pytest.raises(ValueError):
        events(4, 50)


def test_allowance():
    assert descent_allowance(-1, 1, 0)==0.
    assert descent_allowance(-1, 8, 12)==24*12*8*2.**-53
    assert descent_allowance(-8, 1, 12)==24*12*8*2.**-53
    assert descent_allowance(-1, np.nextafter(8., np.inf), 12)==24*12*16*2.**-53
    for upper, n in [(np.inf,1), (np.nan,1), (0.,-1), (1.,30001)]:
        with pytest.raises(ValueError):
            descent_allowance(-1., upper, n)


def test_strict_min_one_sweep_is_not_guaranteed():
    shape = (11, 9, 1, 30)
    op = MonotoneReference(shape, .2, .2, np.linspace(-np.pi, np.pi, 30, endpoint=False),
                           np.array([1.]))
    c = CertificateOperator(op, -2.)
    ell = np.ones(shape)
    ell[6, 4] = -1.
    assert c.check(ell, ell)['certified']
    one, stats = c.solve(ell, ell, budget=1, sparse=False)
    assert stats['certified'] and not stats['converged']
    assert stats['negative_residual'] > 1e-11
    assert one[4,4,0,15]==1.
    two, _ = c.solve(one, ell, budget=1, sparse=False)
    assert two[4,4,0,15]<1.


def test_repair_has_no_new_negative_residual():
    shape = (8, 9, 3, 30)
    op = MonotoneReference(shape, .2, .2, np.linspace(-np.pi, np.pi, 30, endpoint=False),
                           np.linspace(.125,1.,3), a_max=1.25)
    c = CertificateOperator(op, -2.)
    rng = np.random.default_rng(123)
    ell = rng.uniform(-1., 2., shape)
    x = ell.copy()
    x[1:-1,1:-1] -= .5
    before = c.check(x,ell)
    assert not before['certified']
    r, after = c.solve(x, ell, phase='max', sparse=False)
    assert after['certified'] and np.all(r >= x)
    assert after['negative_residual'] <= before['negative_residual']

