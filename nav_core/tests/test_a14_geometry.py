from types import SimpleNamespace as Record
import numpy as np
import pytest
from nav_core.mapping.obstacles import Corner, Face
from benchmarks.a14_geometry import bevel, Discovery
from benchmarks.a14_policy import select


def test_positive_guard():
    h=np.array([-.03294,-.02123,-.02029])
    assert select('MF',h,1.6)['index']==0
    for candidates in (h,np.array([0.,1.]),np.array([-.01,.2])):
        z=select('MFS',candidates,1.6)
        assert z['current_bad'] and z['index']==-1 and not z['fallback']
    for v in [np.array([.1,.2]),np.array([.1,.07,.078]),np.array([.01,-.1,0.])]:
        assert select('MF',v,1.)==select('MFS',v,1.)


def test_new_component_only():
    tracker=Discovery()
    f=[Record(obstacle=i) for i in range(1,6)]
    assert tracker.choose(f[:1],[],True)==f[:1]
    events=[Record(kind=k,obstacle=i) for i,k in enumerate(['updated','new','split','merged','removed'],1)]
    assert tracker.choose(f,events,False)==[f[1]]
    assert not tracker.choose(f,events,False)


def test_supported_bevel():
    grid=Record(origin=np.array([-.05,-.05]),res=.1)
    x=np.array([1.05,1.05])
    f=[Face(1,np.array([-1.,1.05]),x,np.array([0.,1.])),
       Face(1,x,np.array([1.05,-1.]),np.array([1.,0.]))]
    obs=Record(faces=f,labels=np.ones((1,1),int),corners=[Corner(1,(0,1),x,True,np.pi/2)])
    out=bevel(obs,grid,1.)
    assert len(out)==3
    np.testing.assert_allclose(out[0].b,out[2].a)
    np.testing.assert_allclose(out[1].a,out[2].b)
    assert out[2].a@out[2].normal==pytest.approx(1+.05*np.sqrt(2))
    np.testing.assert_array_equal(f[0].b,x)
    coarse=Record(origin=np.array([-.5,-.5]),res=1.)
    assert len(bevel(obs,coarse,1.))==2
    obs.corners=[Corner(1,(0,1),x,False,np.pi/2)]
    assert len(bevel(obs,grid,1.))==2
