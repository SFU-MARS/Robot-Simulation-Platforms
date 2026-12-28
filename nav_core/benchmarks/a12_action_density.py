"""Resample actions only at blocking failure states. Hold the map and state fixed."""
import argparse
from copy import deepcopy
from pathlib import Path
from time import perf_counter
import numpy as np
from benchmarks import a12_motion as motion, a12_methods as methods
from benchmarks.a12_native import obs, grid, read
from benchmarks.a_theory_validation import write_json, sha, digest_array
from nav_core.safety.witness import arc_step


def dense(gate,g,w,q,nw,na):
    z=gate.to_model(np.asarray(q['state']))
    u=np.atleast_1d(gate.control_to_model(np.asarray(q['nominal'])))
    dt=.05/gate.units.time
    plant=gate.plant_model
    hi=np.ones(1) if plant is None else plant.u_high
    axes=[np.unique(np.r_[np.linspace(-b,b,n),a]) for a,b,n in
          zip(u,hi,[nw] if plant is None else [na,nw])]
    actions=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1).reshape(-1,len(u))
    field=motion.Field(g,w)
    h=float(field.hj_margin(z[None])[0])
    assert q['decision']['h']==h
    states=np.repeat(z[None],len(actions),axis=0)
    if plant is None:
        arc_step(states,actions[:,0],dt)
    else:
        states=plant.step_batch(states,actions,dt)
    step=field.hj_margin(states)-.8*h
    return dict(n=len(actions),feasible=int((step>=0).sum()),best=float(step.max()))


def main(args):
    data=obs.load()
    cfg=deepcopy(data['study'])
    cfg['safety']['unknown']='free'
    gpu=methods.CudaJacobi(args.library)
    rows={}
    for f in sorted(args.nav.glob('*_0.json')):
        run=read(f)
        if run['summary']['outcome']!='infeasible':
            continue
        name=run['summary']['case']
        g,c,p,_=grid(name)
        case=next(k for k in data['cases'] if k['id']==name)
        sensor=motion.Motion(g,p,case,{})
        prev=None
        w=None
        for i,r in enumerate(run['scans']):
            sensor.captures[i]=np.array(r['state'])
            snap=sensor.observe(i,perf_counter())
            if snap.key==prev:
                continue
            prev=snap.key
            ell=np.broadcast_to(snap.plane[:,:,None,None],c.op.shape).copy()
            seed=methods.clamp(w,ell) if w is not None else ell
            w,_=methods.phase(gpu,c,seed,ell,4,methods.TOL,.5)
        assert digest_array(w)==run['checks'][-1]['hash']
        q=run['queries'][-1]
        assert q['source']==snap.tag
        kind,kw=obs.options(cfg,p.name,'M4')
        _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
        gate=obs.make_filter(p,kind,v0,**kw)
        try:
            coarse=dense(gate,g,w,q,9,5)
            assert coarse['best']==q['decision']['step_best']
            fine=dense(gate,g,w,q,4097 if p.name=='burger' else 513,257)
            rows[f.stem]=dict(trace=sha(f),coarse=coarse,fine=fine,h=q['decision']['h'],
                              gradient_best=q['decision']['gradient_best'])
            print(f.stem,coarse,fine)
        finally:
            gate.close()
    write_json(args.out,dict(rows=rows,source=sha(__file__),library=sha(args.library)))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    for flag in ['library','nav','out']:
        ap.add_argument('--'+flag,type=Path,required=True)
    args=ap.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    main(args)
