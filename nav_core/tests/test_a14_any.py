"""Different ranks of assurance for margin and exact choices."""
from itertools import product

import numpy as np

from benchmarks.a14_any import certify
from benchmarks.a14_window import pick


def test_feasible_but_not_first():
    lo,hi=np.array([1.,.74,.9]),np.array([1.,.86,1.])
    w=np.eye(3)
    exact,passing,left,right=certify(lo,hi,w)
    assert exact is None and passing==1
    for h in map(np.array,product(*zip(lo,hi))):
        s=h[1:]-.025-.8*(h[0]-.025)
        assert (left<=s).all() and (s<=right).all() and s[passing]>=0


def test_exact_fallback_is_not_feasible():
    v=np.array([1.,.3,.5])
    exact,passing,*_=certify(v,v,np.eye(3))
    assert exact==pick(v,.025)==1 and passing is None


def test_same_action_certifies_both():
    v=np.array([1.,.3,.9])
    exact,passing,*_=certify(v,v,np.eye(3))
    assert exact==passing==pick(v,.025)==1
