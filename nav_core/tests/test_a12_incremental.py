"""Run GPU checks with A12_PLACEMENT_LIB and A12_INFLUENCE_LIB after building both."""
import os
import numpy as np
import pytest

from benchmarks.a12_incremental import changed_faces
from fast_brt.a12_placement import Placement, terminal_start
from fast_brt.a12_frontier import FullFrontier
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.corner import WindowGrid, WindowGrid4D
from fast_brt.corner_numba import grid_min_value
from fast_brt.query import PrimitiveV0
from fast_brt.theory_reference import MonotoneReference


def example(four):
    rng = np.random.default_rng(453)
    grid = (WindowGrid4D((0.,0.),4.,9,30,v_min=.125) if four else WindowGrid((0.,0.),4.,9,30))
    shape = (9,9,11 if four else 1,30)
    op = MonotoneReference(shape,1.,1.,grid.axes()[-1],grid.axes()[2] if four else np.ones(1),
                           a_max=1.25 if four else 0.)
    n = (17,17,5,12) if four else (17,17,12)
    hi = [3.,3.,1.,np.pi] if four else [3.,3.,np.pi]
    lo = [-3.,-3.,.1,-np.pi] if four else [-3.,-3.,-np.pi]
    v = PrimitiveV0(rng.uniform(-1.,2.,n).astype('f4'),lo,hi,n,[len(n)-1],4.,'linear',
                    .1,'dubins_4d' if four else 'dubins_3d',{})
    return grid,CertificateOperator(op,-10.),v


def faces(v,ids):
    a = np.array([[-4.,0.],[-2.,1.],[0.,-3.]])[ids]
    b = np.array([[4.,0.],[2.,3.],[0.,2.]])[ids]
    return v.place(a,b,np.array([[0.,1.],[-1.,2.],[-1.,0.]])[ids])


def test_face_delta_multiset():
    _,_,v = example(False)
    old = faces(v,[0,1,1])
    new = faces(v,[1,0,2])
    batch,lost = changed_faces(old,new)
    assert lost==1 and len(batch)==1
    np.testing.assert_array_equal(batch.center,new.center[-1:])
    assert len(changed_faces(new,faces(v,[2,1,0]))[0])==0
    new.center[0,0] = np.nextafter(new.center[0,0],np.inf)
    assert len(changed_faces(old,new)[0])==2


@pytest.mark.parametrize('four',[False,True])
def test_order_vs_iteration(four):
    _,c,_ = example(four)
    a = np.zeros(c.op.shape)
    a[2,2] = 1.
    b = a+.5
    ell = np.ones_like(a)*2
    f = c.op.step_numpy(a,ell)
    assert np.all(f<=c.op.step_numpy(b,ell))
    assert np.any(f>a) and np.any(f<a)


@pytest.mark.skipif('A12_PLACEMENT_LIB' not in os.environ,reason='requires GPU placement')
@pytest.mark.parametrize('four',[False,True])
def test_table_and_previous(four):
    grid,c,v = example(four)
    ell = np.ones(c.op.shape)
    with FullFrontier(os.environ['A12_PLACEMENT_LIB'],c,ell,policy='spatial') as session:
        with Placement(session,grid,v,capacity=3) as table:
            with pytest.raises(ValueError):
                table.place(faces(v,[0]),reuse=True)
            with pytest.raises(ValueError):
                table.place(faces(v,[0,1,1,2]))
            batch = faces(v,[1,2,0])
            raw = grid_min_value(v,grid,batch).reshape(ell.shape)
            table.place(batch)
            np.testing.assert_array_equal(raw.view('u8'),session._read().view('u8'))
            terminal_start(session)
            _,w,_ = session.update(ell[:,:,0,0])
            np.testing.assert_array_equal(w,ell)
            table.place(batch,reuse=True)
            np.testing.assert_array_equal(np.minimum(w,raw).view('u8'),session._read().view('u8'))


@pytest.mark.skipif('A12_INFLUENCE_LIB' not in os.environ,reason='requires directional scheduler')
@pytest.mark.parametrize('four',[False,True])
def test_directional_against_numpy(four):
    _,c,_ = example(four)
    rng = np.random.default_rng(99)
    # Exact ties, periodic heading, changed edges, speed endpoints and partial warps.
    w = rng.integers(-3,4,size=c.op.shape).astype(float)
    with FullFrontier(os.environ['A12_INFLUENCE_LIB'],c,w,policy='spatial',fraction=1.) as session:
        for plane in [rng.uniform(-1.,1.,w.shape[:2]),np.ones(w.shape[:2])]:
            h,result,_ = session.update(plane)
            ell = np.broadcast_to(plane[:,:,None,None],w.shape).copy()
            w = np.minimum(w,ell)
            w[[0,-1]] = ell[[0,-1]]
            w[:,[0,-1]] = ell[:,[0,-1]]
            changes = []
            for _ in range(30000):
                nxt = c.op.step_numpy(w,ell)
                changes.append(np.count_nonzero(nxt!=w))
                delta = abs(nxt-w).max()
                w = nxt
                if delta<=1e-11:
                    break
            np.testing.assert_array_equal(h[:,1],changes)
            np.testing.assert_array_equal(w.view('u8'),result.view('u8'))
