"""Synthetic operator preflight for the theory-first A1 protocol.

This is not an A1 scenario or a BRT accuracy benchmark. It probes continuity of
the production 4D speed-boundary stencil while keeping derivative bounds fixed.
No runtime defaults or historical results are changed.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from numba import set_num_threads

from fast_brt.corner import WindowGrid4D, Stepper4D, cfl_dt_4d, downward_residual


def main():
    set_num_threads(1)
    grid=WindowGrid4D.around((0.,0.),.4,.2,8,n_v=3,v_min=.125,v_max=1.)
    step=Stepper4D(grid,cfl_dt_4d(grid,1.,1.),1.,1.,v_limits=(.125,1.))
    step.fixed_bounds=(-1.,1.)
    ell=np.ones(grid.shape,np.float32)
    rows=[]
    for name,kv in [('v_min',0),('interior',1),('v_max',2)]:
        idx=np.ravel_multi_index((2,2,kv,0),grid.shape)
        for epsilon in [1e-3,1e-5,1e-7,0.,-1e-7]:
            W=-np.ones(grid.shape,np.float32);W[:,:,kv,:]=epsilon
            F=float(np.minimum(ell.ravel()[idx],W.ravel()[idx]+step.change_at(W,np.array([idx]))[0]))
            G=float(min(W.ravel()[idx],F))
            compiled=float(W.ravel()[idx]-downward_residual(W,ell,step,backend='numba').ravel()[idx])
            np.testing.assert_allclose(compiled,G,rtol=0,atol=3e-8)
            rows.append(dict(location=name,epsilon=epsilon,F=F,G=G,compiled_G=compiled))
    zero=next(r for r in rows if r['location']=='v_min' and r['epsilon']==0.)
    limit=-float(step.dt)/(2*grid.dx[2])
    np.testing.assert_allclose(zero['F'],limit,rtol=1e-6,atol=0)
    sources=[Path(__file__),Path('../fast-brt/fast_brt/corner.py'),Path('../fast-brt/fast_brt/corner_numba.py')]
    result=dict(date='2026-12-22',grid=list(grid.shape),dv=float(grid.dx[2]),dt=float(step.dt),
                fixed_bounds=[-1.,1.],rows=rows,F_at_zero_expected=limit,
                conclusion='The sign-dependent speed ghost is not continuous at this synthetic field. The current global continuity hypothesis is not established for the production operator. This does not disprove the conditional theorem or attribute A1 misses.',
                scope='Synthetic fields constant in XY/theta; terminal=1. Not an admissible primitive initializer construction or physical BRT reference.',
                source_sha256={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources})
    dest=Path('benchmarks/results/experiment_a/theory_operator_preflight.json')
    dest.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
