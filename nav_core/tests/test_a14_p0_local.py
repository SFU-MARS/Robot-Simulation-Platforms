"""Independent CPU comparisons for the P0 finite-step FP32 enclosures."""
from pathlib import Path
import shutil
import subprocess
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.a14_p0_local import FLAGS, SOURCE, build, check_boxes, check_plane
from benchmarks.a14_window import Cpu


@pytest.fixture(scope='module')
def libraries(tmp_path_factory):
    if not shutil.which('g++'):
        pytest.skip('A C++ compiler is needed for the CPU stencil')
    if not SOURCE.exists():
        pytest.skip('Run the CPU audit from nav_core')
    if not Path('/proc/cpuinfo').exists() or 'avx2' not in Path('/proc/cpuinfo').read_text():
        pytest.skip('The CPU kernel uses AVX2')
    out=tmp_path_factory.mktemp('p0')
    ref=out/'ref.so'
    subprocess.run(['g++',*FLAGS,str(SOURCE),'-o',str(ref)],check=True)
    return [ref,*build(out)]


@pytest.mark.parametrize('seed,scale', [(22,.02), (86,1.e-35), (129,.02)])
def test_full_reference_contained(libraries,seed,scale):
    rng=np.random.default_rng(seed)
    shape=(17,23,4,12)
    nx,ny,nv,nt=shape
    op=SimpleNamespace(shape=shape,bt=.23,bv=.24,dx=.05,dy=.05,
                       cx=rng.uniform(-.19,.19,(nv,nt)),cy=rng.uniform(-.18,.18,(nv,nt)))
    ref,low,high=[Cpu(lib,None,op,{}) for lib in libraries]
    plane=rng.uniform(-scale,scale,size=shape[:2]).astype('f')
    check_plane(low,plane)
    # XY endpoints touch the true boundary first, then use stale reads.
    # Both representations of a theta interval crossing index zero are legal.
    b=np.empty((256,8),dtype=np.int32)
    b[:2]=1,nx-1,1,ny-1,0,nt,0,nv
    b[2:7]=1,nx-3,1,ny-2,-4,5,0,nv-1
    b[7:15]=2,nx-4,4,ny-3,nt-3,nt+4,1,nv-1
    b[15:]=4,nx-4,5,ny-5,-2,3,1,nv-1
    for n in [1,2,3,6,7,8,11,16,17,19,256]:
        x,y,v,t=np.indices(shape)
        a,c,d,e,f,g,h,i=b[n-1]
        active=(x>=a)&(x<c)&(y>=d)&(y<e)&((t-f)%nt<g-f)&(v>=h)&(v<i)
        ids=np.flatnonzero(active).astype('i')
        local=b[:n]
        check_boxes(local,shape,ids)
        full=ref.boxes(None,ids,n,0,0,full=True)
        values=[cpu.solve(plane,None,None,boxes,ids,2)[0]
                for cpu,boxes in [(ref,full),(low,local),(high,local)]]
        whole,lo,hi=values
        assert np.isfinite(values).all()
        assert np.all(lo<=whole) and np.all(whole<=hi)
        assert np.all(hi<=plane[x[active],y[active]])
    with pytest.raises(AssertionError):
        check_boxes(b[::-1],shape,ids)
    with pytest.raises(AssertionError):
        check_plane(low,np.indices((nx,ny))[0].astype('f')%2)
