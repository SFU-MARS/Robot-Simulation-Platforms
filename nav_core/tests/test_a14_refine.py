"""Window allocation invariants and distinctions among decision guarantees."""
from itertools import product

import numpy as np
import pytest

from benchmarks.a14_refine import bound_actions, check_boxes, direct, report, slack


@pytest.mark.parametrize('seed', [0,1,2])
def test_direct_keeps_volume_and_nesting(seed):
    rng=np.random.default_rng(seed)
    shape=(37,48,5,8)
    for _ in range(10):
        i,j=rng.integers([1,1],[shape[0]-1,shape[1]-1])
        t=np.arange(24,-1,-1)
        def boxes(m):
            return np.column_stack([np.maximum(1,i-t-m),np.minimum(36,i+t+m+1),
                                    np.maximum(1,j-t-m),np.minimum(47,j+t+m+1),
                                    t*0,t*0+8,t*0,t*0+5]).astype('i')
        base=boxes(2)
        expanded=boxes(7)
        out=direct(expanded,base,rng.uniform(-np.pi,np.pi),shape)
        check_boxes(out,shape,np.array([np.ravel_multi_index((i,j,0,0),shape)]))
        assert np.array_equal(out[:,1::2]-out[:,::2],expanded[:,1::2]-expanded[:,::2])
        assert (out[:,::2]<=base[:,::2]).all() and (out[:,1::2]>=base[:,1::2]).all()


def test_any_pass_is_weaker_than_first_pass():
    # Nominal uncertain, two later choices definitely pass.
    lo,hi=np.array([1.,.78,.9,1.]),np.array([1.,.84,1.,1.1])
    w=np.eye(4)
    a,b=slack(lo,hi,w)
    assert bound_actions(lo,hi,w) is None
    rec=report(a,b,'margin',1)
    assert rec['any_pass']==1 and rec['blocker']=='earlier'
    for q in product(*zip(lo,hi)):
        z=w@q
        assert z[rec['any_pass']+1]-.025>=.8*(z[0]-.025)


@pytest.mark.parametrize('chosen,earlier,why',[(.1,.1,'earlier'),(-.1,.1,'both'),
                                              (-.1,-.1,'chosen'),(.1,-.1,'resolved')])
def test_blocker(chosen,earlier,why):
    r=report(np.array([-.2,chosen,.1]),np.array([earlier,.2,.2]),'margin',1)
    assert r['blocker']==why
    assert r['any_pass']==(1 if chosen>=0 else 2)
