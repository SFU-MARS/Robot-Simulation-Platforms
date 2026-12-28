"""Audit an analytic free-plane Burger field under the actual fixed-grid operator."""
import json
from pathlib import Path
import sys

import numpy as np
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.theory_reference import MonotoneReference
from burger_analytic import primitive

def main(out):
    axis = np.arange(-120,121)*.05
    theta = np.arange(60)*(2*np.pi/60)-np.pi
    shape = (241,241,1,60)
    op = MonotoneReference(shape,.05,.05,theta,np.ones(1))
    term = np.maximum(abs(axis[:,None]),np.sqrt(20)*abs(axis))
    ell = np.broadcast_to(term[:,:,None,None]-.5,shape).copy()
    b = ell.copy()
    for i in range(1,240,8):
        group = slice(i,min(i+8,240))
        z = np.stack(np.meshgrid(axis[group],axis[1:-1],theta,indexing='ij'),axis=-1)
        b[group,1:-1,0] = primitive(z)-.5
    check = UpwardInitializer(b,ell,op).check()
    step = op.step_numpy(b,ell)
    box = np.s_[96:145,96:145,0,:]
    diff = (step-b)[box]
    idx = np.unravel_index(np.argmax(diff),diff.shape)
    j,stats = op.solve(ell,ell,mode='full_f',tol=1.e-12)
    assert stats['converged']
    rows = {}
    for name, at in [('max_residual', idx), ('head_on',(24,42,15))]:
        i,k,t = at
        rows[name] = dict(state=[axis[i+96],axis[k+96],theta[t]],
                          continuous=b[box][at],F=step[box][at],terminal=ell[box][at],
                          J_numerical=j[box][at])
    result = dict(dt=op.dt, strict_full_grid=check, solve=stats, samples=rows,
                  box_nodes=diff.size, box_positive=int((diff>1e-10).sum()),
                  box_max=diff.max(), box_min=diff.min(),
                  box_above=int(((j-b)[box]>1e-8).sum()), box_below=int(((b-j)[box]>1e-8).sum()))
    print(result)
    with out.open('x') as f:
        json.dump(result,f,indent=2)
        f.write('\n')

if __name__ == '__main__':
    main(Path(sys.argv[1]))
