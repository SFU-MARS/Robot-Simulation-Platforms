import numpy as np
import pytest
from benchmarks.a12_frontend import OccupancyGrid, Counts, FixedLevel
from benchmarks.a14_control_path import RowMinimum
from benchmarks.a14_query_point import valid, place


def test_row_minimum():
    rng=np.random.default_rng(451)
    grid=Counts([-.1,-.2],[1.2,1.5],.04)
    a,b=FixedLevel(),RowMinimum()
    xy=np.stack(np.meshgrid(np.linspace(-.2,1.7,45),np.arange(-5,47)*.04,indexing='ij'),-1)
    for n in [0,1,5,0,25,-1,500,0]:
        if n<0:
            grid.hits.fill(0)
        else:
            grid.hits.flat[rng.choice(grid.hits.size,n,replace=False)]=1
        for radius in [.122,.122,.15]:
            ref,details=a.update(grid,xy,radius)
            out,info=b.update(grid,xy,radius)
            assert details==info
            np.testing.assert_array_equal(ref,out)
    xy[0,1,0]+=.005
    with pytest.raises(ValueError):
        b.update(grid,xy,.12)


def test_counts_matches():
    a,b=(cls([-1.9,-1.9],[3.8,3.8],.04) for cls in (OccupancyGrid,Counts))
    rng=np.random.default_rng(246)
    angles=np.arange(360)*np.pi/180
    for _ in range(12):
        pose=rng.uniform(-1,1,3)
        ranges=rng.uniform(0,2.2,len(angles))
        ranges[::7]=np.inf
        ranges[::17]=np.nan
        for grid in a,b:
            grid.integrate_scan(pose,angles,ranges,2.,.15)
        np.testing.assert_array_equal(a.hits,b.hits)
        np.testing.assert_array_equal(a.passes,b.passes)


def test_point_rejects_unsafe_and_clipped_tiles():
    P=np.zeros((7,8),dtype='f')
    P[1,1]=np.nextafter(np.float32(0),np.float32(1))
    cap=np.zeros((3,3),dtype='f')
    centers=[(0,3),(2,2),(3,3),(4,5),(6,7)]
    ok=list(valid(P,cap,centers))
    assert ok==[(3,3),(4,5)]
    u=np.zeros((3,3,2,2),dtype='f')
    u[1,1,0,1]=-.01
    ids=np.arange(P.size*4)
    _,ans=place(P,u,ids,ok)
    assert np.count_nonzero(ans<0)==2
    assert ans.reshape(7,8,2,2)[1,1,0,0]==P[1,1]
    for i,j in ok:
        assert ans.reshape(7,8,2,2)[i,j,0,1]==u[1,1,0,1]
    np.testing.assert_array_equal(*place(P,u,ids,[]))


def test_fast_table_and_budget():
    from benchmarks.a14_any_point import verified_centers, lookup
    from benchmarks.a14_any_short import budget_layers
    P=np.zeros((8,10),dtype='f')
    P[2,3]=.1
    cap=np.zeros((3,3),dtype='f')
    centers=verified_centers(P,cap)
    np.testing.assert_array_equal(centers,list(valid(P,cap,np.argwhere(P<=0))))
    u=-np.arange(3*3*2*5,dtype='f').reshape(3,3,2,5)
    ids=np.arange(8*10*2*5,dtype='i')
    np.testing.assert_array_equal(lookup(P,ids,u,centers),place(P,u,ids,centers)[1])
    assert [budget_layers(ms) for ms in (20,28,30,34,41)]==[256,224,192,160,128]
