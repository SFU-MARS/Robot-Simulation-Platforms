"""A1.4 incremental face selection and the GPU projected initializer."""
from contextlib import ExitStack
from pathlib import Path
import os

import numpy as np
import pytest

from fast_brt.query import Faces
from benchmarks.a14_delta import FaceDelta
from benchmarks.a14_online import Fields, ParallelMotion, controller, obs, scene_inputs


def faces(xs):
    n=len(xs)
    return Faces(np.column_stack((xs,np.zeros(n))),np.zeros(n),*(np.ones(n) for _ in range(5)))


def test_delta():
    changes=FaceDelta()
    assert len(changes.select(faces([]))[0])==0
    assert len(changes.select(faces([1.,2.,2.]))[0])==2
    assert len(changes.select(faces([2.,1.]))[0])==0
    for attr in ('shift','collapse','beta'):
        f=faces([1.,2.])
        getattr(f,attr)[1]+=1e-12
        new,stats=changes.select(f)
        assert new.center.tolist()==[[2.,0.]] and stats['dropped']==1
        changes.select(faces([1.,2.]))
    assert changes.select(faces([]))[1]['dropped']==2
    assert len(changes.select(faces([2.]))[0])==1


@pytest.mark.skipif(not os.getenv('A14_HYBRID_LIB'),reason='requires a14_hybrid.cu')
@pytest.mark.parametrize('name',['burger_A09','qbot_forward_A04'])
def test_hybrid_cap(name):
    case=next(c for c in obs.load()['cases'] if c['id']==name)
    g,op,p,v0,_=scene_inputs(case)
    sensor=ParallelMotion(g,p,case,'a14_online')
    sensor.captures[0]=sensor.start.copy()
    snap=sensor.observe(0,0.)
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        all_faces=gate.scene(np.asarray(snap.state),sensor.occ).faces
        assert len(all_faces)>1 and isinstance(gate.events,list)
        arms=Fields(stack,Path(os.environ['A14_HYBRID_LIB']),g,op,v0)
        a,b=arms.pair
        arms.advance(snap.plane,0,1,all_faces,'H',0,True)
        initial=b.field()
        arms.advance(snap.plane,1,0,all_faces,'U',0,True)
        np.testing.assert_array_equal(initial,a.field())
        plane=snap.plane+.05
        arms.advance(plane,0,1,None,'E',3,True)
        old=b.field()
        for group in [all_faces,faces([])]:
            arms.advance(snap.plane,1,0,group,'U',0,True)
            target=a.field()
            interior=np.s_[1:-1,1:-1]
            target[interior]=np.minimum(target[interior],old[interior])
            arms.advance(snap.plane,1,0,group,'H',0,False)
            np.testing.assert_array_equal(a.field(),target)
            np.testing.assert_array_equal(b.field(),old)
            a.run(8,3)
            expected=a.field()
            arms.advance(snap.plane,1,0,group,'H',8,False)
            np.testing.assert_array_equal(a.field(),expected)
