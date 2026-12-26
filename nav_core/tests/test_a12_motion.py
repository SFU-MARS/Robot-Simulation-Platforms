import numpy as np
import pytest

from benchmarks.a12_frontend import Rays, Counts, FixedLevel
from benchmarks.a12_motion import Field, prescribed
from benchmarks import a12_native as native
from nav_core.mapping import OccupancyGrid
from nav_core.mapping.reuse import OccupiedLevelCache
from nav_core.sim.world import World, Box


def test_cpu_pipeline_bitwise():
    world = World([Box((.1,.4),(.15,.04),.37), Box((.7,-.2),(.05,.3),0.)])
    rays = Rays(world)
    rng = np.random.default_rng(907)
    kw = dict(origin=(-1.,-1.),size=(2.,2.),resolution=.04)
    old, new = OccupancyGrid(**kw), Counts(**kw)
    angles = np.arange(360)*2*np.pi/360
    for _ in range(18):
        pose = rng.uniform(-.5,.5,3)
        phi = angles+pose[2]
        expected = world.raycast(pose[:2],phi,1.)
        actual = rays.raycast(pose[:2],phi,1.)
        np.testing.assert_array_equal(expected.view('u8'),actual.view('u8'))
        actual[:5] = [np.nan,np.inf,-np.inf,.05,.12]
        for grid in (old,new):
            grid.integrate_scan(pose,angles,actual,1.,.12)
        np.testing.assert_array_equal(old.hits,new.hits)
        np.testing.assert_array_equal(old.passes,new.passes)
        np.testing.assert_array_equal(old.state(),new.state())


def test_cache_add_delete_and_shift():
    grid = Counts((0.,0.),(1.,1.),.05)
    xy = np.stack(np.meshgrid(np.arange(12)/12,np.arange(14)/14),-1)
    old,new = OccupiedLevelCache(),FixedLevel()
    for i in [1,2,3,3,5,7,8]:
        grid.hits[i,4] = 1.
        if i==5:
            grid.hits[2,4] = 0.
        if i==7:
            xy = xy+.01
        a,ma = old.update(grid,xy,.124)
        b,mb = new.update(grid,xy,.124)
        assert ma==mb
        np.testing.assert_array_equal(a.view('u8'),b.view('u8'))
        assert not b.flags.writeable


@pytest.mark.parametrize('name',native.obs.SELECTED)
def test_prescribed_domain(name):
    g,c,p,_ = native.grid(name)
    case = next(r for r in native.obs.load()['cases'] if r['id']==name)
    start = np.array(case['start'])
    u = np.zeros(p.model.n_control)
    if len(u)==2:
        u[0] = p.model.u_low[0]
    states = np.array([prescribed(p,start,u,t/100) for t in range(201)])
    assert np.all(native.obs.scene(case)['w'].distance(states[:,:2])>p.footprint_radius)
    for z in states:
        assert g.contains(z[:2]/p.units.length,g.dx[0])[0]
        if len(u)==2:
            assert p.model.v_min<=z[3]<=p.model.v_max
    field = Field(g,np.ones(c.op.shape))
    point = np.zeros((1,len(start)))
    point[0,0] = g.lo[0]-1.
    with pytest.raises(ValueError):
        field.hj_margin(point)

