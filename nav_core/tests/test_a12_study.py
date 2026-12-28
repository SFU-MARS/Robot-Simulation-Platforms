import numpy as np
import pytest
from benchmarks.a12_gradient import gradient, summarize
from benchmarks.a12_nav_pilot import propagate
from benchmarks.a12_native import obs
from fast_brt.corner import WindowGrid, WindowGrid4D
from nav_core.sim.world import Box, World


@pytest.mark.parametrize('g',[WindowGrid((0,0),1,5,8),WindowGrid4D((0,0),1,5,8,n_v=5)])
def test_cell_derivative_and_seam(g):
    values=np.random.default_rng(13).normal(size=g.shape)
    z=g.lo+g.dx*(g.n-1.4)
    z[-1]+=g.dx[-1]
    e=np.eye(len(z))*1e-6
    d=(g.interpolate(values,z+e)-g.interpolate(values,z-e))/(2e-6)
    np.testing.assert_allclose(gradient(g,values,z),d,atol=1e-8)
    z[-1]-=2*np.pi
    np.testing.assert_allclose(gradient(g,values,z),d,atol=1e-8)
    upper=g.lo+g.dx*(g.n-1)
    assert np.isfinite(gradient(g,values,upper)).all()
    upper[0]+=.1
    with pytest.raises(ValueError):
        gradient(g,values,upper)


def test_rejected_commands_and_sign_crossings():
    a=dict(command=[.5],step_slack=0.,hn=0.)
    b=dict(command=[0.],step_slack=-.3,hn=-.1)
    r=summarize([dict(h=.1,step=u,gradient=v) for u,v in
                 [(a,None),(None,b),(a,a),(None,None)]])
    assert r['changed']==r['step_failed']==r['gradient_failed']==2
    assert r['fails_step']==r['next_negative']==r['gradient_only']==r['step_only']==1


@pytest.mark.parametrize('gap,reason',[(.01,None),(.00002,'uncertain'),(-.001,'collision')])
def test_swept_gap(gap,reason):
    p=obs.load_profile('burger')
    world=World([Box([.105+p.footprint_radius+gap,0],[.1,.1])])
    x,d,flag=propagate(p,world,np.zeros(3),np.zeros(1),50)
    assert flag==reason and d==pytest.approx(gap) and x[0]==pytest.approx(.005)
