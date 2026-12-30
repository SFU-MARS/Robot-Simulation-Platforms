"""Use the library built by benchmarks.a14_feedback for GPU parity."""
from contextlib import closing
import os
from pathlib import Path

import numpy as np
import pytest
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import evaluate
from fast_brt.theory_reference import MonotoneReference


def test_same_sign_can_change_selected_action():
    w=np.ones((3,3,3))
    w[1,1]=[1,.8,1]
    ref=w.copy()
    ref[1,1,1]=.79
    r=dict(slack=[-.01,.2],ref=1,changed=True,ms=40)
    result=evaluate(w,ref,[(r,np.array([12,13,14]),np.eye(3))])
    assert result['miss']==result['extra']==0
    assert result['failed_ref']==result['different']==result['changed_interventions']==1
    assert result['changed_ms']==[[40,1,0]]


@pytest.mark.skipif(not os.getenv('A14_LIB'),reason='requires CUDA feedback library')
@pytest.mark.parametrize('nv',[1,3])
@pytest.mark.parametrize('bits',[64,32])
def test_readback_graph_and_boundaries(nv,bits):
    shape=(11,9,nv,8)
    op=MonotoneReference(shape,.2,.2,np.linspace(-np.pi,np.pi,8,endpoint=False),
                         np.linspace(.125,1,nv) if nv>1 else np.ones(1),a_max=1.25 if nv>1 else 0.)
    plane=np.random.default_rng(46).normal(size=shape[:2])
    ell=np.broadcast_to(plane[:,:,None,None],shape).copy()
    w=ell
    for _ in range(35):
        w=op.step_numpy(w,ell)
    with closing(Resident(Path(os.environ['A14_LIB']),op,bits)) as d:
        for mode in [4,1,2,3]:
            d.seed(plane)
            trace=d.run(35,mode)
            field=d.field()
            if mode==4:
                expected=field
                deltas=trace
            np.testing.assert_array_equal(field,expected)
            if mode!=3:
                np.testing.assert_array_equal(trace,deltas)
            ids=np.arange(field.size)[::-3]
            np.testing.assert_array_equal(d.nodes(ids),field.ravel()[ids])
            if bits==64:
                np.testing.assert_array_equal(field,w)
            else:
                np.testing.assert_allclose(field,w,atol=3e-6,rtol=0.)
        d.seed(plane)
        d.run(1)
        with pytest.raises(RuntimeError,match='even step offset'):
            d.run(32,2)
