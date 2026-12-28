"""M0--M4 invariants. Set M04_CUDA to the opt-in a12_full.py shared object for GPU parity."""
import os
import numpy as np
import pytest

from benchmarks.a12_methods import clamp, phase, solve, TOL, REF, CudaJacobi
from benchmarks.a12_methods_audit import residual
from benchmarks.a12_methods_report import group_stats
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.theory_reference import MonotoneReference


def sample(nv):
    shape = (11,9,nv,8)
    op = MonotoneReference(shape,.2,.2,np.linspace(-np.pi,np.pi,8,endpoint=False),
                           np.linspace(.125,1,nv) if nv>1 else np.ones(1),a_max=1.25 if nv>1 else 0.)
    ell = np.ones(shape)
    ell[3,3] = -.25
    raw = np.full(shape,2.)
    raw[6,5] = -.75
    return CertificateOperator(op,-1.),ell,clamp(raw,ell)


def test_min_only_can_stop_with_a_positive_full_residual():
    c,ell,seed = sample(1)
    ref,_ = c.op.solve(ell,ell,mode='full_f',tol=REF)
    down,_ = c.op.solve(seed,ell,mode='full_g',tol=TOL)
    both,_ = c.op.solve(seed,ell,mode='full_f',tol=TOL)
    r = residual(c.op,down,ell,ref)
    assert r['boundary']==r['cap']==r['miss']==0 and r['extra']>0
    assert r['negative_residual']<=TOL and r['positive']>.01
    assert np.all(down<=seed) and np.any(both>seed)
    assert np.max(abs(both-ref))<1e-8


def test_decision_counts_and_rejected_queries():
    def action(u):
        return dict(failed=int(u is None),command=u,h=.2,slack_on_M0=.1,next_on_M0=.26)
    from benchmarks.a12_methods_report import OPTIONS
    rows=[dict(excluded='outside')]
    for base, trial in [(None,[1]),([0],None),([0],[1]),([0],[0]),(None,None)]:
        rows.append(dict(decisions={arm:action(base if arm=='M0' else trial) for arm in OPTIONS}))
    d=group_stats(rows)['M3']
    assert d['changed']==3 and d['n']==5 and d['excluded']==1
    assert d['lost']==d['gained']==d['changed_feasible']==1


@pytest.mark.skipif('M04_CUDA' not in os.environ,reason='optional CUDA library')
@pytest.mark.parametrize('nv',[1,3])
def test_sparse_cuda_all_arms_match_cpu(nv):
    gpu = CudaJacobi(os.environ['M04_CUDA'])
    c,ell,seed = sample(nv)
    for name,start,method,tol in [('M0',ell,'full_f',REF),('E',ell,'full_f',TOL),
                                  ('M3',seed,'full_g',TOL),('M4',seed,'full_f',TOL)]:
        expected,_ = c.op.solve(start,ell,mode=method,tol=tol)
        field,stats = solve(gpu,c,seed,ell,name)
        np.testing.assert_array_equal(field.view('u8'),expected.view('u8'))
        if name=='M4':
            assert stats['sparse']>0
    up = UpwardInitializer(seed,ell,c.op)
    assert up.advance(3000)['certified']
    b,_ = phase(gpu,c,seed,ell,2,0.,.5)
    np.testing.assert_array_equal(b,up.value)
    m2,_ = phase(gpu,c,b,ell,3,TOL,.5)
    expected,_ = c.op.solve(b,ell,mode='full_g',tol=TOL)
    np.testing.assert_array_equal(m2,expected)
