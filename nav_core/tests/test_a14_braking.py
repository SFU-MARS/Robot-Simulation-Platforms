"""Exercise nonuniform stale halo ages, true edges, floors and rejected map slopes."""
from types import SimpleNamespace
import subprocess

import numpy as np
import pytest

from benchmarks.a14_braking import (Cpu, FLAGS, SOURCE, braking, compile_lower, costs,
                                     validate, check_boxes)


@pytest.fixture(scope='module')
def libs(tmp_path_factory):
    out=tmp_path_factory.mktemp('braking')
    lib=out/'original.so'
    subprocess.run(['g++',*FLAGS,str(SOURCE),'-o',str(lib)],check=True)
    return [lib]+[compile_lower(out,v) for v in ('plain','halo','floor','all')]


@pytest.mark.parametrize('seed,offset',[(19,-7.7),(101,7.7),(177,-.15),(225,0.)])
def test_bounds(seed,offset,libs):
    rng=np.random.default_rng(seed)
    nx,ny,nv,nt=shape=(19,25,5,9)
    op=SimpleNamespace(shape=shape,dx=.025,dy=.025,bt=.09,bv=.15,
                       cx=rng.uniform(-.18,.18,(nv,nt)),cy=rng.uniform(-.18,.18,(nv,nt)))
    ref,*low=[Cpu(lib,None,op,{}) for lib in libs]
    table=braking(ref)
    x,y,v,t=np.indices(shape)
    plane=(.025*np.hypot(x[:,:,0,0]-10,y[:,:,0,0]-12)+offset).astype('f')
    if seed==225:
        plane=rng.uniform(-1.e-37,1.e-37,(nx,ny)).astype('f')
    if offset>0:
        plane=2*offset-plane
    validate(ref,plane)
    with pytest.raises(AssertionError):
        validate(ref,plane.copy()+np.eye(nx,ny,dtype='f')*.03)
    b=np.empty((256,8),dtype='i')
    b[:1]=1,nx-1,1,ny-1,0,nt,0,nv
    b[1:14]=1,nx-3,2,ny-2,-3,4,0,nv-1
    b[14:135]=2,nx-4,4,ny-3,nt-2,nt+3,1,nv-1
    b[135:]=4,nx-5,5,ny-5,-1,2,1,nv-2
    for n in (1,2,3,14,15,16,135,136,255,256):
        i,j,k,l,a,z,f,g=b[n-1]
        active=(x>=i)&(x<j)&(y>=k)&(y<l)&((t-a)%nt<z-a)&(v>=f)&(v<g)
        ids=np.flatnonzero(active).astype('i')
        check_boxes(b[:n],shape,ids)
        whole=ref.solve(plane,None,None,ref.boxes(None,ids,n,0,0,full=True),ids,2)[0]
        assert (plane[x[active],y[active]]-table[n,v[active],t[active]]<=whole).all()
        for cpu in low:
            lo=cpu.solve(plane,costs(table,plane),None,b[:n],ids,2)[0]
            assert np.isfinite(lo).all() and (lo<=whole).all()


def test_one_step_joint_conflict():
    # Each action avoids one obstacle, but no action can avoid both.
    payoffs=np.array([[1.,-1.],[-1.,1.]])
    assert payoffs.min(axis=0).max()<payoffs.max(axis=1).min()


def test_batched_body_matches_scalar():
    from benchmarks.a14_batch_body import BatchedBody,Body
    from nav_core.robots import load_profile
    from nav_core.sim.world import World,Box
    p=load_profile('qbot_forward')
    rng=np.random.default_rng(11)
    for j in range(72):
        world=World([Box([.5,0.],[.1,.1])])
        x=np.array([rng.uniform(0,.3),0.,rng.uniform(-3,3),rng.choice([.1,.45,.8])])
        a=Body(p,world,x,rng.uniform(-.5,.5,2))
        b=BatchedBody(p,world,x,a.cmd)
        a.pending=b.pending=(j%51,rng.uniform(-.5,.5,2))
        aa,bb=a.peek(50),b.peek(50)
        np.testing.assert_array_equal(aa[0],bb[0])
        np.testing.assert_array_equal(aa[1],bb[1])
        assert aa[-1]==bb[-1] and abs(aa[-2]-bb[-2])<1.e-14
