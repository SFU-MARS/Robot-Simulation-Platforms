import numpy as np
import pytest
from benchmarks.a14_capsule_bank import terminal
from benchmarks.a14_length_interp import segments, encode, score
from nav_core.sim.world import Box


def test_capsule_distance():
    x=np.array([0.,.5,.8,-.8])
    y=np.array([0.,.2,.4,-.4])
    np.testing.assert_allclose(terminal(x,y,1.,.2),[-.2,0.,.3,.3])
    np.testing.assert_allclose(terminal(x,y,0.,.2),np.hypot(x,y)-.2)


def test_four_sides_match_exterior_only():
    box=Box((.5,-.1),(.49,.12),.77)
    points=np.random.default_rng(11).uniform(-1,1,(2000,2))
    distances=[]
    for c,angle,length in segments(box):
        cs,sn=np.cos(angle),np.sin(angle)
        x,y=((points-c)@np.array([[cs,-sn],[sn,cs]])).T
        distances.append(terminal(x,y,length,.2))
    d=box.distance(points)
    union=np.min(distances,axis=0)
    np.testing.assert_allclose(union[d>0],d[d>0]-.2,atol=1e-14)
    assert (union[d<0]>d[d<0]-.2).all()


def test_encoding_and_domain():
    edge=(np.zeros(2),.1,1.)
    a=encode([edge],np.array([-2.,-2.]),.01,2*np.pi/30,.1,10)
    assert a.shape==(1,6) and a[0,5]==10 and 29<a[0,4]<30
    with pytest.raises(ValueError):
        encode([edge],np.zeros(2),.01,2*np.pi/30,.1,9)


def test_blocked_is_counted_separately():
    h=np.array([.1,.01,.15])
    z=score([np.array([.1,-.1,-.2]),np.array([.1,.12,.2])],[(h,1),(h,1)],.04)
    assert z['critical']==2 and z['fails']==1 and z['critical_blocked']==1
