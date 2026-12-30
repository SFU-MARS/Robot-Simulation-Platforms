"""Tests for the switching theorem, frontier propagation and exact two-sweep reuse."""

import numpy as np
import pytest

from benchmarks.a12_switching import switch_mask
from benchmarks.a12_m6 import Direct
from fast_brt.theory_reference import MonotoneReference


def op(nv):
    return MonotoneReference((11,13,nv,8),.1,.1,np.arange(8)*np.pi/4,
                             np.linspace(.1,1.,nv),a_max=float(nv>1))


def test_switch_not_sufficient():
    g=op(1)
    a,b=np.full(g.shape,3.),np.full(g.shape,2.)
    a[5,5]=0.
    b[5,5]=1.
    u=np.minimum(a,b)
    assert switch_mask(b<a,g)[5,5].all()
    assert (g.step_numpy(u,u)[5,5]==0).all()
    assert (np.minimum(g.step_numpy(a,a),g.step_numpy(b,b))[5,5]==0).all()


@pytest.mark.parametrize('nv',[1,3])
def test_interaction_iff_and_ties(nv):
    g=op(nv)
    rng=np.random.default_rng(383)
    w=rng.integers(-10,11,size=(4,*g.shape)).astype(float)
    e=rng.integers(-10,11,size=w.shape).astype(float)
    owner=w.argmin(axis=0)
    u=w.min(axis=0)
    cap=e.min(axis=0)
    separate=np.minimum.reduce([g.step_numpy(a,b) for a,b in zip(w,e)])
    together=g.step_numpy(u,cap)
    prop=g.step_numpy(u,np.full_like(u,np.inf))
    assert np.array_equal(separate>together,prop<separate)
    assert not np.any((separate>together)&~switch_mask(owner,g))


@pytest.mark.parametrize('nv',[1,3])
def test_two_step_skip_and_chronological_reactivation(nv):
    g=op(nv)
    rng=np.random.default_rng(5)
    # A flat background, a local perturbation, then an addition and a deletion.
    e=np.ones(g.shape)
    e[4,4]=rng.uniform(-2.,-.5)
    a=np.ones_like(e)
    before=a.copy()
    mask=np.zeros(g.shape,bool)
    skipped=0
    for target in (e,np.minimum(e,np.where(np.indices(e.shape)[0]==7,-.6,1.)),e):
        seed=np.minimum(a,target)
        seed[[0,-1]]=target[[0,-1]]
        seed[:,[0,-1]]=target[:,[0,-1]]
        region=(a!=seed)|(before!=target)|mask
        # Conservatively grow in both directions along each axis.
        expand=lambda z: np.logical_or.reduce([z]+[np.roll(z,d,k) for d in (-1,1) for k in range(4)])
        initial=np.where(expand(region),g.step_numpy(seed,target),seed)
        np.testing.assert_array_equal(initial,g.step_numpy(seed,target))
        previous=seed
        a=initial
        for k in range(30):
            full=g.step_numpy(a,target)
            active=np.ones_like(mask) if k==0 else expand(mark)
            new=np.where(active,full,previous)
            skipped+=int((~active).sum())
            np.testing.assert_array_equal(new.view('u8'),full.view('u8'))
            mask=new!=a
            mark=(new.view('u8')!=previous.view('u8'))|(abs(new-a)>1e-11)
            previous,a=a,new
        before=target.copy()
    assert skipped>0


def test_one_face_query_axis_order():
    class Stub:
        def local(self,z,faces):
            return z[None],np.ones((1,len(z)),bool)

        def _face_values(self,z,inside,faces):
            return z[:,:,2]+2*z[:,:,3],None

    with pytest.raises(ValueError):
        Direct(Stub(),[1,2])
    assert Direct(Stub(),[1]).hj_margin(np.array([[0.,0.,2.,3.]])).item()==7


def test_parallel_terminal_order():
    from benchmarks.a12_m9_feedback import front, parallel_extend
    rng=np.random.default_rng(985)
    xy=rng.normal(size=(19,26,2))
    centers=rng.normal(size=(29,2))
    a=np.full(xy.shape[:2],np.inf)
    b=a.copy()
    for cells in [centers[:10],centers[10:]]:
        front._extend(a,xy,cells,.02,.285)
        parallel_extend(b,xy,cells,.02,.285)
        np.testing.assert_array_equal(a.view('u8'),b.view('u8'))


@pytest.mark.parametrize('nv,ny',[(1,3),(1,32),(11,35)])
def test_device_masks(nv,ny):
    import os
    from fast_brt.a12_regions import Regions
    from fast_brt.certificate_reuse import CertificateOperator
    libs=[os.getenv('A12_REGIONS_LIB'),os.getenv('A12_TWO_LIB')]
    if not all(libs):
        pytest.skip('compile and supply both experimental libraries')
    op=MonotoneReference((7,ny,nv,30),.22,.19,np.linspace(-np.pi,np.pi,30,endpoint=False),
                         np.linspace(.125,1.,nv),a_max=1.25 if nv>1 else 0.)
    c=CertificateOperator(op,-2.)
    rng=np.random.default_rng(52)
    initial=rng.uniform(-1.5,2.,op.shape)
    p=rng.uniform(-.75,1.,op.shape[:2])
    edge=p.copy()
    edge[0,1]=-1.85
    add=edge.copy()
    add[3,-2]=-1.95
    ref=[]
    x=initial.copy()
    for plane in (p,edge,add,add,p):
        ell=np.broadcast_to(plane[:,:,None,None],op.shape)
        x=np.minimum(x,ell)
        x[[0,-1]]=ell[[0,-1]]
        x[:,[0,-1]]=ell[:,[0,-1]]
        for n in range(1,30001):
            y=op.step_numpy(x,ell)
            delta=abs(y-x).max()
            x=y
            if delta<=1.e-11:
                break
        assert delta<=1.e-11
        ref.append((plane,x,n))
    for library in libs:
        for pack in (0.,.5):
            with Regions(library,c,initial,method=10,pack=pack) as gpu:
                for plane,w,n in ref:
                    hist,v,stats=gpu.update(plane)
                    assert n==len(hist) and stats['final']['residual_F']<=1.e-10
                    np.testing.assert_array_equal(v.view('u8'),w.view('u8'))
