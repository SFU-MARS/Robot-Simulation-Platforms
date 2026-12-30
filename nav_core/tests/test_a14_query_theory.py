"""Independent checks of the A1.4 discrete query-window arguments. No GPU or archive."""
from fractions import Fraction

import numpy as np
import pytest

from fast_brt.theory_reference import MonotoneReference


def test_advection_sign_reversal():
    # CFL = 1/2, d=1 unit spacing, K=3. Continuous travel is 1.5 cells.
    ell = [Fraction(23, 16)-j for j in range(5)]
    full, crop = ell[:], ell[:]
    for _ in range(3):
        for w, n in ((full, 4), (crop, 2)):
            w[:n] = [min(ell[j], (w[j]+w[j+1])/2) for j in range(n)]
    assert full[0] == -Fraction(1, 16)
    assert crop[0] == Fraction(1, 16)


def stencil(i, op):
    x, y, v, t = i
    nx, ny, nv, nt = op.shape
    if x in (0, nx-1) or y in (0, ny-1):
        return {i}
    # The vectorized reference loads both spatial neighbors even at zero weight.
    return {i, (x+(1 if op.cx[v, t] >= 0 else -1), y, v, t),
            (x, y+(1 if op.cy[v, t] >= 0 else -1), v, t),
            (x, y, v, (t+1) % nt), (x, y, v, (t-1) % nt),
            (x, y, min(v+1, nv-1), t), (x, y, max(v-1, 0), t)}


@pytest.mark.parametrize('seed', [12, 190, 433])
def test_closed_stencil_and_truncation_bounds(seed):
    rng = np.random.default_rng(seed)
    shape = (13, 15, 4, 10)
    op = MonotoneReference(shape, .08, .06, np.arange(10)*np.pi/5, np.linspace(.1, .8, 4), 1., .5)
    ell = np.broadcast_to(rng.normal(size=(13, 15, 1, 1)), shape).copy()
    K = 8
    query = {(1, 7, 0, 0), (9, 10, 3, 9), (0, 2, 2, 0)}
    cone = [query]
    for _ in range(K):
        cone.append(set().union(*(stencil(i, op) for i in cone[-1])))
    step = lambda z: op.step_numpy(z, ell)
    decrease = np.max(ell-step(ell))
    dense = exact = lo = hi = ell
    # Two buffers. Entries outside a changing subdomain can be stale.
    ping = [ell.copy(), ell.copy()]
    for n in range(1, K+1):
        inside = np.zeros(shape, dtype=bool)
        inside[tuple(zip(*cone[K-n]))] = True
        dense = step(dense)
        exact = np.where(inside, step(exact), np.nan)
        np.testing.assert_array_equal(exact[inside], dense[inside])
        active = (rng.random(shape) < .45)
        active[tuple(zip(*query))] = True
        ping[n % 2][active] = step(ping[1-n % 2])[active]
        assert np.min(ping[n % 2]-dense) >= -1.e-13
        lower = np.maximum(ell.min(), ell-n*decrease)
        lower[[0, -1]] = ell[[0, -1]]
        lower[:, [0, -1]] = ell[:, [0, -1]]
        lo = np.where(active, step(lo), lower)
        hi = np.where(active, step(hi), ell)
        assert np.min(dense-lo) >= -1.e-13 and np.min(hi-dense) >= -1.e-13
