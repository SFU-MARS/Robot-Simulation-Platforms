"""Regression tests independent of the large offline table."""
import numpy as np
import pytest

pytest.importorskip('numba')
pytest.importorskip('fast_brt')
from benchmarks.forward_leak import corner, envelope, full_grid, witness
from nav_core.robots import load_profile
from nav_core.sim.world import Box


def test_envelope_matches_exact_saturating_plant():
    p = load_profile('qbot_forward')
    x = [.3,-.1,.6,.67]
    e = envelope(x,.1,.5,.5)
    for j,w in enumerate([.5,-.5]):
        for k in (0,13,114,161,314):
            np.testing.assert_allclose(e[j,k],p.model.step(x,[-.5,w],k/100)[:2],atol=1e-12,rtol=0)
    with pytest.raises(ValueError):
        envelope(x,-.2,.5,.5)


def test_joint_escape_single_and_shared_vertex():
    phys = load_profile('qbot_forward').phys
    x = [.11,.11,-3*np.pi/4,.1]
    lower = Box((.5,-.1),(1.,.1))
    side = Box((-.1,.5),(1.,.1),-np.pi/2)
    for b in [lower,side]:
        assert witness(x,[b],0,phys)=='escape'
    assert witness(x,[lower,side],0,phys)=='joint'
    assert witness([.03,.03,*x[2:]],[lower,side],0,phys)=='single'
    def pair(gap):
        return [Box((.5+gap,-.1),(.5,.1)),Box((-.1,.5+gap),(.5,.1),-np.pi/2)]
    assert witness(x,pair(0.),0,phys)=='joined'
    assert witness(x,pair(.04),0,phys)=='escape'
    assert witness(x,pair(.00001),0,phys) not in ('joined','joint')


def test_all_node_monotone_reference_matches_numpy():
    grid=corner.WindowGrid4D.around((0.,0.),.3,.1,10,5,.125,1.)
    a,w = 1.25,1.
    step=corner.Stepper4D(grid,corner.cfl_dt_4d(grid,a,w),a,w)
    term=corner.rectangles_terminal(grid,[(np.array([.1,-.12]),.15,.13,.33)],20.)
    v=term.copy()
    for _ in range(int(np.ceil(.4/float(step.dt)-1e-9))):
        v=np.minimum(v,step.step(v,term))
    u=full_grid(grid,term,{'aMax':a,'wMax':w},.4)
    np.testing.assert_array_equal(u,v)
