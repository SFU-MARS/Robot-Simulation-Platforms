"""ODP is an independent finite-horizon sensitivity check, never the stationary oracle.
Run 'prepare' in nav_core, then 'solve' in the private ODP 3.8 environment.
"""
from pathlib import Path
import argparse
import contextlib
import hashlib
import json
import os
import time
import numpy as np


def digest(a):
    return hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()


def dump(path,obj):
    with path.open('x') as f:
        json.dump(obj,f,indent=2,allow_nan=False)


def prepare(run,out):
    from benchmarks.a12_native import obs, grid, read
    out.mkdir(exist_ok=False)
    for name in obs.SELECTED:
        g,c,p,_=grid(name)
        _,_,v=obs.worker_inputs(p.name,p.sensor.range)
        tasks=[]
        for f in sorted((run/'replay').glob('A12_'+name+'_*.json')):
            m=read(f)
            with np.load(f.with_suffix('.npz')) as z:
                ell=z['ell']
            assert digest(ell)==m['ell'] and ell.shape==c.op.shape
            np.save(out/(f.stem+'.npy'),ell.reshape(g.shape))
            tasks.append(dict(key=f.stem,ell=m['ell']))
        dump(out/(name+'.json'),dict(tasks=tasks,axes=[x.tolist() for x in g.axes()],
             dyn=v.dynamics_params,time_unit=p.units.time,horizon=v.horizon))


def solve(out,name):
    import sys
    import importlib.util
    from odp.Grid import Grid
    from odp.solver import HJSolver
    conf=json.loads((out/(name+'.json')).read_text())
    axes=[np.asarray(v) for v in conf['axes']]
    d=len(axes)
    dyn=Path(os.environ['HJ_LOCAL_UPDATE_PATH'])/'dynamics'/('dubins_%dd.py'%d)
    spec=importlib.util.spec_from_file_location('project_dyn',dyn)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    dynamics=(mod.dubins_car if d==3 else mod.dubins_car_4d)(**conf['dyn'])
    lo=np.array([a[0] for a in axes])
    hi=np.array([a[-1] for a in axes])
    hi[-1]=lo[-1]+2*np.pi
    n=np.array(list(map(len,axes)))
    for idx,job in enumerate(conf['tasks']):
        key=job['key']
        arr=np.load(out/(key+'.npy'))
        assert digest(arr)==job['ell']
        initial=arr.astype(np.float32)
        for acc,factor in [('low',1),('medium',1)]+([('medium',2)] if idx==0 else []):
            tag=key+'_'+acc+str(factor)
            grid=Grid(lo.copy(),hi.copy(),d,n.copy(),[d-1])
            for x,y in zip(grid.vs,axes):
                np.testing.assert_allclose(x.reshape(-1),y,atol=1e-12,rtol=0.)
            t=conf['horizon']*factor
            start=time.monotonic()
            with (out/(tag+'.log')).open('x') as f,contextlib.redirect_stdout(f):
                a=np.asarray(HJSolver(dynamics,grid,initial.copy(),np.array([0.,t]),
                    {'TargetSetMode':'minVWithV0'},saveAllTimeSteps=False,accuracy=acc))
            assert a.dtype==np.float32 and a.shape==initial.shape and np.isfinite(a).all()
            assert np.all(a<=initial)
            with (out/(tag+'.npy')).open('xb') as f:
                np.save(f,a)
            dump(out/(tag+'.json'),dict(t=t,seconds=t*conf['time_unit'],key=key,acc=acc,
                steps=(out/(tag+'.log')).read_text().count('Computational time to integrate'),
                initial=digest(initial),output=digest(a),python=sys.version,numpy=np.__version__,
                dynamics=hashlib.sha256(dyn.read_bytes()).hexdigest()))
            print(tag,round(time.monotonic()-start,2),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,required=True)
    group=parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--prepare',type=Path)
    group.add_argument('--solve')
    args=parser.parse_args()
    if not __debug__:
        raise RuntimeError('enable assertions')
    if args.prepare:
        prepare(args.prepare,args.out)
    else:
        solve(args.out,args.solve)
