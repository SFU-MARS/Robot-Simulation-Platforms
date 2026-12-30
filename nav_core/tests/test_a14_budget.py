"""Decision and data-integrity tests. A14_BUDGET_LIB enables device checks."""
import json
import os
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.a14_budget import Buffer, inherit
from benchmarks.a14_budget_report import summarize
from benchmarks.a14_decision_probe import stats
from fast_brt.theory_reference import MonotoneReference


def test_positive_successor_can_fail_step_rule():
    q = dict(w=np.eye(4),indices=np.arange(4))
    field = np.array([.01,.006,.007,-.003])
    d = SimpleNamespace(nodes=lambda i:field[i])
    result = stats(q,d,SimpleNamespace(length=1.6))
    assert result['passes']==result['margin_passes']==0
    assert result['positive']==2 and result['fallback']==1
    assert result['max_slack']==pytest.approx(-.001)


def test_report_rejects_stale_or_blocking_records(tmp_path):
    f = tmp_path/'test_ell_T10.json'
    s = dict(clock=False,phase=40,controls=1)
    r = dict(scan=2,ms=140,status='available',age_ms=42,response_ms=2,idx=0,key='new')
    def check():
        f.write_text(json.dumps(dict(summary=s,rows=[r],jobs=[])))
        with pytest.raises(AssertionError):
            summarize(f,'check')
    check()
    s['clock'] = True
    check()
    r.update(scan=1,age_ms=101)
    check()


@pytest.mark.skipif(not os.getenv('A14_BUDGET_LIB'),reason='requires a14_budget.cu')
@pytest.mark.parametrize('nv',[1,3])
def test_previous_is_immutable_and_boundary_is_new(nv):
    shape=(11,9,nv,8)
    op=MonotoneReference(shape,.2,.2,np.linspace(-np.pi,np.pi,8,endpoint=False),
                         np.linspace(.125,1,nv) if nv>1 else np.ones(1),a_max=1.25 if nv>1 else 0.)
    lib=Path(os.environ['A14_BUDGET_LIB'])
    rng=np.random.default_rng(46)
    with ExitStack() as stack:
        a,b=[Buffer(lib,op,32) for _ in range(2)]
        for d in (a,b):
            stack.callback(d.close)
        a.seed(rng.normal(size=shape[:2]))
        for steps in (3,4,1):
            a.run(steps,3)
            old=a.field()
            plane=rng.normal(size=shape[:2]).astype(np.float32)
            b.seed(plane)
            inherit(b,a)
            expected=np.broadcast_to(plane[:,:,None,None],shape).copy()
            expected[1:-1,1:-1]=np.minimum(expected,old)[1:-1,1:-1]
            np.testing.assert_array_equal(expected,b.field())
            np.testing.assert_array_equal(old,a.field())
            a,b=b,a
        with pytest.raises(RuntimeError,match='incompatible'):
            inherit(a,a)
