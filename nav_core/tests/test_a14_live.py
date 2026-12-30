import numpy as np
from benchmarks.a14_lazy import lazy_upper
from benchmarks.a14_any_point import lookup, verified_centers
from benchmarks.a14_live import choose
from benchmarks.a14_control_path import ParallelMinimum
from benchmarks.a12_frontend import FixedLevel


def test_lazy_equal_on_random_maps_and_boundaries():
    rng=np.random.default_rng(197)
    cap=np.ones((5,5),dtype='f')
    cap[2,2]=0
    u=-rng.uniform(0,1,(5,5,2,3)).astype('f')
    ids=np.arange(14*18*6,dtype='i')
    for chance in (0,.02,.06,1):
        for _ in range(4):
            plane=rng.uniform(-1.,1.,(14,18)).astype('f')
            plane[rng.random(plane.shape)<chance]=2
            high,checked=lazy_upper(plane,ids,cap,u)
            accepted=verified_centers(plane,cap)
            np.testing.assert_array_equal(high,lookup(plane,ids,u,accepted))
            assert checked<=plane.size


def test_reject_lowest_then_retry():
    cap=np.ones((3,3),dtype='f')
    cap[1,1]=0.
    plane=np.ones((7,7),dtype='f')
    plane[2,2]=plane[3,2]=0.
    plane[1,1]=np.nextafter(np.float32(1),np.float32(2))
    u=np.zeros((3,3,1,1),dtype='f')
    u[2,1,0,0]=-1
    u[1,1,0,0]=-.25
    hi,n=lazy_upper(plane,np.array([23],dtype='i'),cap,u)
    assert n==2 and hi[0]==-.25


def test_action_types():
    w=np.eye(3)
    def calc(a,b):
        return choose(np.array(a),np.array(b),w)
    assert calc([.1,.1,.2],[.2,.2,.21])['idx']==1
    assert calc([.1,.1,.12],[.2,.2,.13])['kind']=='positive'
    assert calc([0.,-.01,-.01],[.1,.1,.1])['kind']=='unresolved'
    assert calc([0.,-.01,-.01],[.1,-.01,-.01])['kind']=='infeasible'


def test_parallel_distances():
    xy=np.stack(np.meshgrid(np.arange(19)*.04,np.arange(33)*.04,indexing='ij'),-1)
    a=np.full(xy.shape[:2],np.inf)
    b=a.copy()
    centers=xy[1:7,2:12,:].reshape(-1,2)
    order=np.argsort(centers[:,1])
    for ix in (order[:3],order[3:]):
        FixedLevel.extend(a,xy,centers[ix],.02,.285)
        ParallelMinimum.extend(b,xy,centers[ix],.02,.285)
        np.testing.assert_array_equal(a,b)
