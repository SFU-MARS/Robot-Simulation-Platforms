"""A1. Fixed ideal approach faces, stationary repair and unseeded finite-horizon HJ."""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path

import numpy as np
from numba import njit

from benchmarks.a_scenarios import axis, load, load_profile
from benchmarks.forward_leak import full_grid
from benchmarks.run import options, worker_inputs
from nav_core.safety import Scene, make_filter
from fast_brt import corner
from fast_brt.corner_numba import _new_3d


@njit(cache=True)
def sweep3(src, dst, term, n, dx, dt, c, s):
    for i in range(src.size):
        dst[i] = _new_3d(src,term,i,n[0],n[1],n[2],dx,dt,c,s,np.float32(1.),True)


def full_grid3(g,term,horizon):
    step = corner.Stepper(g,corner.cfl_dt(g))
    src = np.array(term,order='C',dtype=np.float32,copy=True)
    dst = np.empty_like(src)
    flat = src.ravel().copy()
    for _ in range(int(np.ceil(horizon/float(step.dt)-1e-9))):
        sweep3(src.ravel(),dst.ravel(),flat,np.array(g.shape),np.array(step.dxs),step.dt,step.cos,step.sin)
        src,dst = dst,src
    return src


def compare(primitive,repair,direct,mask):
    if np.any(repair>primitive+1e-9):
        raise ValueError('local correction raised the margin')
    def count(q):
        return int(np.sum(mask & q))
    return dict(n=int(mask.sum()),direct_negative=count(direct<0),
                primitive_miss=count((primitive>=0)&(direct<0)),
                repaired_miss=count((repair>=0)&(direct<0)),
                primitive_extra=count((primitive<0)&(direct>=0)),
                repaired_extra=count((repair<0)&(direct>=0)))


def evaluate(task):
    case,cfg,folder = task
    name = case['robot']
    p,_,v = worker_inputs(name,load_profile(name).sensor.range)
    kind,kw = options(cfg,name,'M5')
    gate = make_filter(p,kind,v,**dict(kw,corner_mode='sync',corner_delay='measured'))
    scale = gate.units.length
    center = np.array(case['focus'])/scale
    a,b,n = np.asarray(case['faces']).transpose(1,0,2)
    faces = v.place(a/scale,b/scale,n)
    model = Scene(v,faces,None,gate.clearance,gate.horizon)
    model.window_extension = model.primitive_extension = True
    four = p.model.n_state==4
    # Include the horizon's travel beyond all queried points, with additional padding.
    if four:
        g = corner.WindowGrid4D.around(center,2.45,.05,30,11,.125,1.)
        width = .45
    else:
        g = corner.WindowGrid.around(center,4.2,.1,30)
        width = 1.4
    if g.half < width*np.sqrt(2)+v.reach:
        raise ValueError('short reference domain')
    term = corner.rectangles_terminal(g,faces.rectangles(),v.alpha)
    ref = full_grid(g,term,v.dynamics_params,v.horizon) if four else full_grid3(g,term,v.horizon)
    s = np.linspace(-width,width,61)
    X,Y = np.meshgrid(s,s)
    theta = case['rotation']
    xy = center+X[...,None]*axis(theta)+Y[...,None]*axis(theta+np.pi/2)
    rects = faces.rectangles()
    outside = np.ones(X.shape,dtype=bool)
    for c,hl,hw,yaw in rects:
        outside &= (np.abs((xy-c)@axis(yaw))>hl) | (np.abs((xy-c)@axis(yaw+np.pi/2))>hw)
    angles = theta + np.pi + np.deg2rad(np.array([-15.,0.,15.]))
    z = np.empty((3,*X.shape,p.model.n_state))
    z[...,:2] = xy
    z[...,2] = angles[:,None,None]
    if four:
        z[...,3] = gate.to_model(case['start'])[3]
    z = z.reshape(-1,p.model.n_state)
    q = model._v0_states(z)
    shape = (3,*X.shape)
    primitive = model.hj_margin(z).reshape(shape)
    model.corners = gate.corner_windows(faces)
    repair = model.hj_margin(z).reshape(shape)
    direct = g.interpolate(ref,q).reshape(shape)/np.sqrt(v.alpha)
    mask = np.broadcast_to(outside,shape)
    if not np.isfinite(direct[mask]).all():
        raise ValueError('invalid reference')
    np.savez_compressed(folder/(case['id']+'.npz'),xy_m=s*scale,mask=outside,
                        primitive=primitive,repair=repair,direct=direct)
    return dict(id=case['id'],robot=name,world=case['world'],solves=gate.corner_solves,
                unconverged=gate.corner_unconverged,**compare(primitive,repair,direct,mask))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('--workers',type=int,default=3)
    args=ap.parse_args()
    data=load()
    folder=args.out/'values'
    folder.mkdir(exist_ok=True,parents=True)
    results={}
    with ProcessPoolExecutor(args.workers) as pool:
        jobs=[pool.submit(evaluate,(c,data['study'],folder)) for c in data['cases']]
        for j in as_completed(jobs):
            r=j.result()
            results[r['id']]=r
            print(r['id'],r['solves'],r['primitive_miss'],r['repaired_miss'],r['unconverged'],flush=True)
    (args.out/'a1.json').write_text(json.dumps([results[k] for k in sorted(results)],indent=2,allow_nan=False)+'\n')
