from contextlib import closing
from fractions import Fraction as F
import os
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.a13_bounds import Bounds, choices, pack, shifts


def test_action_priority_and_exact_zero():
    assert choices(np.array([[-1.,0.],[0.,.5]])) == dict(ordered=None, any=1, guard=None)
    assert choices(np.array([[-1.,-.2],[-.5,.1],[0.,.5]])) == dict(ordered=None, any=2, guard=2)
    assert set(choices(np.array([[0.,.1],[.1,.1]])).values()) == {0}
    assert set(choices(np.array([[-.3,-.1]])).values()) == {-1}
    for bad in (np.nan,np.inf,-.2):
        with pytest.raises(ArithmeticError):
            choices(np.array([[0.,bad]]))


def test_inheriting_added_and_removed_cells():
    old = np.array([-.1, 1., .31])
    new = np.array([-.3, 1., 2.])
    lo,hi = shifts(old,new)
    for a,b in zip(old,new):
        assert -F(lo)<=F(b)-F(a)<=F(hi)
    assert shifts(new,new)==(0.,0.)


def test_weights_enclose_exact_difference():
    a,b = np.random.default_rng(3).random((2,32))
    a[:16] = b[16:] = 0.
    q = dict(actions=[0,1], w=np.array([a,b,a]), indices=np.arange(32))
    ids,lo,hi,end = pack([q,q])
    np.testing.assert_array_equal(end,[0,2,4])
    for r in range(4):
        for j,i in enumerate(ids[r]):
            if i>=0:
                assert F(lo[r,j])<=F(q['w'][1+r%2,i])-F(.8)*F(a[i])<=F(hi[r,j])


@pytest.mark.skipif(not os.getenv('A13_BOUNDS_LIB'), reason='requires compiled CUDA library')
def test_gpu_directed_step_and_reuse():
    op = SimpleNamespace(shape=(25,26,3,5), center_weight_min=.2, cx=np.full((3,5),-.12),
                         cy=np.full((3,5),.13),bt=.21,bv=.19)
    plane = np.random.default_rng(4).normal(size=op.shape[:2])
    lib = os.environ['A13_BOUNDS_LIB']
    with closing(Bounds(lib,op)) as b:
        b.seed(plane)
        before = b.read()
        b.call('advance_bounds',1,1,23,24,1,0,2,0)
        after = b.read()
        for idx in [(1,1,0,0),(15,20,1,4),(23,24,2,3)]:
            i,j,v,t = idx
            for arm in (0,1):
                w = before[...,arm]
                h = F(w[idx])
                nbr = [w[i-1,j,v,t],w[i,j+1,v,t],max(w[i,j,v,t-1],w[i,j,v,(t+1)%5]),
                       max(w[i,j,max(v-1,0),t],w[i,j,min(v+1,2),t])]
                s = h+sum(F(a)*(F(z)-h) for a,z in zip([.12,.13,.21,.19],nbr))
                f = min(F(plane[i,j]),s)
                got = F(after[idx][arm])
                assert (h<=got<=max(h,f)) if arm==0 else (min(h,f)<=got<=h)
        b.save()
        fields = []
        for sparse in (False,True):
            b.seed(-plane,frozen=True)
            # An identically zero slack with outward-rounded coefficients stays unresolved.
            q = dict(indices=np.array([np.ravel_multi_index((12,12,0,0),op.shape)]),
                     actions=[0],w=np.array([[1.],[.8]]))
            assert b.solve([q],local=True,two=sparse,budget=96)==[{}]
            fields.append(b.read())
        np.testing.assert_array_equal(fields[0].view('uint64'),fields[1].view('uint64'))
        b.seed(-plane)
        np.testing.assert_array_equal(b.read(),fields[1])
