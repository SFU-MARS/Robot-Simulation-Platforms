"""Small, offline controls for the fixed-domain experiments."""
import numpy as np
import pytest

from benchmarks.a12_gap import pair,compare
from benchmarks.a12_local_box import window
from benchmarks.a12_odp_diff import diff
from benchmarks.a12_caps import interpolated_terminal
from fast_brt.query import PrimitiveV0
from fast_brt.corner import WindowGrid,rectangles_plane


def table():
    return PrimitiveV0(np.zeros((81,81,12),'f4'),[-4,-4,-np.pi],[4,4,np.pi],
                       [81,81,12],[2],20.,'linear',.5,'dubins_3d',{})


@pytest.mark.parametrize('a',[0,45,90])
def test_gap_is_rectangle_clearance(a):
    upper,lower=pair(table(),a,.6)
    def corner(face):
        beta=face.beta[0]
        return abs(face.half_len[0]*np.sin(beta))+abs(face.half_wid[0]*np.cos(beta))
    np.testing.assert_allclose(upper.center[0,1]-corner(upper),.3)
    np.testing.assert_allclose(lower.center[0,1]+corner(lower),-.3)


def test_terminal_on_a_kink():
    v=table()
    g=WindowGrid((.05,.05),.15,7,30)
    faces=v.place([-.8,.8/np.sqrt(20)],[.8,.8/np.sqrt(20)],[0,1])
    exact=rectangles_plane(g,faces.rectangles(),v.alpha)
    interp=interpolated_terminal(g,v,faces)
    assert (interp>=exact-1e-12).all() and (interp-exact).max()>.01


def test_sign_convention_and_edges():
    j=np.ones((5,5,1,3))
    w=j.copy()
    j[0]=0
    j[1,1,0,0]=0
    w[2,2,0,1]=0
    a=compare(w,j)
    b=diff(w,j)
    assert a['miss']==b['plus']==1
    assert a['extra']==b['minus']==1
    assert not a['strict'] and not b['separated']


def test_outer_ring_clips_at_true_edge():
    g=WindowGrid((0,0),1.,21,30)
    assert window(g,np.array([-.95,.95]),.25)==(slice(0,5),slice(17,21))
