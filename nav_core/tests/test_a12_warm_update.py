import numpy as np

from benchmarks.a12_warm_update import clamp, full, sparse
from fast_brt.theory_reference import MonotoneReference


def test_warm_addition_and_deletion_recertify_and_sparse_matches_full():
    op=MonotoneReference((9,9,1,8),.3,.3,np.linspace(-np.pi,np.pi,8,endpoint=False),np.array([1.]))
    x,y=np.meshgrid(np.linspace(-1.2,1.2,9),np.linspace(-1.2,1.2,9),indexing='ij')
    ell=np.broadcast_to((np.maximum(abs(x),abs(y))-.3)[:,:,None,None],op.shape).copy()
    _,old,_=full(ell,ell,op)
    extended=ell.copy();extended[3:6,2:5]=np.minimum(extended[3:6,2:5],-.4)
    for target in [extended,ell]:
        U=clamp(old,target)
        B,W,stats=full(U,target,op)
        Bs,Ws,ss=sparse(U,target,op)
        _,cold,_=full(target,target,op)
        assert stats['max']['certified'] and ss['max']['certified']
        np.testing.assert_array_equal(B,Bs)
        np.testing.assert_array_equal(W,Ws)
        np.testing.assert_allclose(W,cold,atol=1e-8,rtol=0)
        old=W
