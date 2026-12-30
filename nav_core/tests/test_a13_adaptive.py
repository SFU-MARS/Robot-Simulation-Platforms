from contextlib import closing
from itertools import product
import os

import numpy as np
import pytest

from benchmarks.a13_adaptive import bounded, close_enough, next_radius, region, request
from benchmarks.a13_bounds import Bounds, controller
from benchmarks.a13_locked import inputs


def test_earlier_possible_actions_bound_the_unknown_ordered_command():
    actions = np.array([[0.,0.],[.25,-.5],[-.5,.25],[.5,-.25]])
    scale = np.ones(2)
    for signs in product(((-2.,-.1),(-.1,0.),(0.,.1)),repeat=4):
        limits = np.array(signs)
        for rho in (0.,.25,.5,1.,None):
            choice = bounded(limits,actions,scale,rho)
            if choice is None:
                continue
            for values in product(*signs):
                ordered = next((i for i,x in enumerate(values) if x>=0),-1)
                assert (ordered<0)==(choice<0)
                assert (ordered==0)==(choice==0)
                if choice>=0:
                    assert values[choice]>=0
                    if rho is not None:
                        assert abs(actions[choice]-actions[ordered]).max()<=rho


def test_rounded_distance_tie_is_not_always_exact():
    assert close_enough(np.array([.5]),np.array([[0.]]),np.ones(1),.5)
    assert not close_enough(np.array([.5]),np.array([[-2.**-58]]),np.ones(1),.5)
    with pytest.raises(ValueError):
        close_enough(np.ones(1),np.ones((1,1)),np.zeros(1),.25)


@pytest.mark.parametrize('small', [True,False])
def test_schedule_is_nested_and_reaches_full_grid(small):
    shape = (129,131,1 if small else 11,30)
    points = np.array([[3,90],[6,92]])
    radius = 10
    for k in range(32,672,32):
        x,y,w,h = region(shape,points,radius)
        radius = next_radius(radius,k,.99 if k<64 else .5,1.,small)
        a,b,c,d = region(shape,points,radius)
        assert a<=x and b<=y and a+c>=x+w and b+d>=y+h
    assert radius is None
    assert next_radius(10,32,.4,1.,small)==10


@pytest.mark.skipif(not os.getenv('A13_BOUNDS_LIB'), reason='requires compiled CUDA library')
def test_adaptive_two_matches_dense_at_every_checkpoint():
    g,c,p,case,_ = inputs('burger_A09')
    plane = np.hypot(*np.meshgrid(*g.axes()[:2],indexing='ij'))-1
    probe = dict(state=case['start'],nominal=[0.])
    with controller(p) as gate, closing(Bounds(os.environ['A13_BOUNDS_LIB'],c.op)) as b:
        histories = []
        for two in (False,True):
            t = []
            with pytest.raises(ArithmeticError,match='unresolved'):
                request(b,gate,g,plane,probe,'adaptive',.5,frozen=True,budget=-1,two=two)
            request(b,gate,g,plane,probe,'adaptive',.5,frozen=True,two=two,trace=t)
            histories.append((t,b.read()))
        assert histories[0][0]==histories[1][0] and len(histories[0][0])>1
        np.testing.assert_array_equal(histories[0][1].view('uint64'),histories[1][1].view('uint64'))
