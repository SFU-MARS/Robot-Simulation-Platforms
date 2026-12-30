"""Selected actions, interpolation derivatives, GPU active tiles and switch initialization."""
from contextlib import ExitStack
from pathlib import Path
import os

import numpy as np
import pytest

from benchmarks.a12_gradient import gradient
from benchmarks.a12_switching import switch_mask
from benchmarks.a14_online import (Fields, Local, ParallelMotion, Resident, controller, obs,
                                   scene_inputs)
from benchmarks.a14_policy import gradient_slacks, prepare, select
from fast_brt.theory_reference import MonotoneReference


def test_separate_margin_and_fallback():
    h=np.array([.1,.081,.079])
    assert select('C',h,1.)['index']==0
    assert select('M',h,1.)['index']==-1
    assert select('MF',h,1.)['fallback']
    assert not select('F',h,1.)['fallback']
    h=np.array([.1,.075,.078])
    assert select('S',h,1.)['index']==0
    assert select('F',h,1.)['index']==1
    assert select('C',h,1.)['index']==-1
    assert select('G',h,1.,np.array([-1.,0.]))['index']==1
    assert select('S',np.array([0.,1.]),1.)['current_bad']
    assert select('MF',np.array([.1,-1.,0.]),1.)['index']==-1


@pytest.mark.parametrize('name',['burger_A09','qbot_forward_A15'])
def test_resident_gradient(name):
    case=next(c for c in obs.load()['cases'] if c['id']==name)
    grid,op,p,_,_=scene_inputs(case)
    w=np.random.default_rng(1234).normal(size=op.shape)
    with controller(p) as gate:
        for v in ([None] if p.name=='burger' else [.1,.33,.8]):
            x=[.11,.12,-.002]+([] if v is None else [v])
            nominal=[.03] if v is None else [.01,.02]
            q=prepare(gate,grid,dict(state=x,nominal=nominal))
            vals=w.ravel()[q['indices']]
            h=q['w'][0]@vals
            rate=gradient_slacks(gate,grid,q,vals,h)
            z=gate.to_model(np.asarray(x))
            grad=gradient(grid,w,z if v is None else z[[0,1,3,2]])
            action=[]
            for u in q['actions']:
                cmd=gate.control_to_model(u)
                speed=1 if v is None else z[3]
                flow=[speed*np.cos(z[2]),speed*np.sin(z[2])]
                if v is not None:
                    a=cmd[0]
                    flow.append(max(a,0) if v==.1 else min(a,0) if v==.8 else a)
                flow.append(cmd[-1])
                action.append(.05/p.units.time*(grad@flow)+.2*h)
            np.testing.assert_allclose(rate,action,atol=1e-12)


cuda=pytest.mark.skipif(not os.getenv('A14_LOCAL_LIB'),reason='requires compiled a14_local.cu')


@cuda
@pytest.mark.parametrize('shape',[(13,17,1,8),(28,31,3,8),(11,287,1,8)])
def test_local_matches_dense(shape):
    lib=Path(os.environ['A14_LOCAL_LIB'])
    nv=shape[2]
    op=MonotoneReference(shape,.2,.2,np.linspace(-np.pi,np.pi,8,endpoint=False),
                         np.linspace(.125,1,nv) if nv>1 else np.ones(1),a_max=1.25 if nv>1 else 0.)
    plane=np.ones(shape[:2])
    plane[3,5]=-.25
    with ExitStack() as stack:
        a,b=[Resident(lib,op,32) for _ in range(2)]
        for d in (a,b):
            stack.callback(d.close)
        local=Local(b)
        stack.callback(local.close)
        for k in (1,2,11,128):
            a.seed(plane)
            b.seed(plane)
            a.run(k,3)
            local.run(b,k,False)
            np.testing.assert_array_equal(a.field(),b.field())


@cuda
def test_switch_first_step():
    lib=Path(os.environ['A14_LOCAL_LIB'])
    case=next(c for c in obs.load()['cases'] if c['id']=='qbot_forward_A04')
    grid,op,p,v0,_=scene_inputs(case)
    sensor=ParallelMotion(grid,p,case,'a14_online')
    sensor.captures[0]=sensor.start.copy()
    snap=sensor.observe(0,0.)
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        faces=gate.scene(np.array(snap.state),sensor.occ).faces
        assert len(faces)>1
        fields=Fields(stack,lib,grid,op,v0)
        a,b=fields.pair
        for d in (a,b):
            d.seed(snap.plane)
            fields.table.place(d,faces)
        start=a.field()
        fields.local.owners(b,fields.table,len(faces))
        owner=fields.local.read(b)
        assert np.all(owner[1:-1,1:-1]<len(faces))
        mask=switch_mask(owner,op)
        assert 0<mask.sum()<mask.size
        fields.local.run(b,1,True)
        a.run(1,3)
        np.testing.assert_array_equal(b.field(),np.where(mask,a.field(),start))
