"""Blocking feedback and small device readbacks for the dense A1.4 ablation."""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal, motion, propagate
from benchmarks.a13_timing import obs, read
from benchmarks.a14_sweep import Dense, NAMES, controller, inputs, prepare, sha, write_json

ARMS = ['32_T0.5','32_T1','32_T2','32_T3','32_T5','32_T10','32_1e-06','32_2e-06','64_T1','64_0.001','64_1e-06']


class Resident(Dense):
    def call(self, method, *args):
        if method=='create':
            method='query_create'
            self.dll.query_create.restype=ct.c_char_p
            self.dll.read_nodes.restype=ct.c_char_p
        return super().call(method,*args)

    def nodes(self, indices):
        assert indices.min()>=0 and indices.max()<np.prod(self.op.shape)
        ix=np.ascontiguousarray(indices,dtype=np.int32)
        out=np.empty(len(ix),self.dtype)
        self.call('read_nodes',self.s,len(ix),ix.ctypes,out.ctypes)
        return out

    def solve(self, plane, rule, dt):
        start=perf_counter()
        self.seed(plane)
        ready=perf_counter()
        if rule.startswith('T'):
            k=int(np.ceil(float(rule[1:])/dt))
            self.run(k,3)
            delta=None
        else:
            for k in range(32,30001,32):
                delta=float(self.run(32,2)[-1])
                if delta<=float(rule):
                    break

        end=perf_counter()
        return dict(steps=k,seed_ms=1000*(ready-start),sweep_ms=1000*(end-ready),
                    update_ms=1000*(end-start),delta=delta,
                    resolved=delta is None or delta<=float(rule))


def drive(name,arm,d,gate,g,p,case,contract,locked):
    cfg=obs.load()['study']
    sensor=motion.Motion(g,p,case,contract)
    world=obs.scene(case)['w']
    planner=make_nominal(p,'pursuit')
    goal=np.array(case['goal'])
    radius=cfg['robots'][p.name]['goal_radius']
    x,cmd=sensor.start.copy(),np.zeros(p.model.n_control)
    end=int(cfg['t_max']*1000)
    gap,last,prev=np.inf,0,None
    rows=[]
    incomplete=None
    outcome='timeout'
    ticks=[(0,0,0)]+motion.ol.events(end//100,40)+[(end,0,end//100)]
    for ms,query,i in ticks:
        if ms:
            x,dist,flag=propagate(p,world,x,cmd,ms-last)
            last,gap=ms,min(gap,dist)
            if flag or np.linalg.norm(x[:2]-goal)<=radius:
                outcome=flag or 'reach'
                break
        if ms==end:
            break
        if not query:
            sensor.captures[i]=x.copy()
            snap=sensor.observe(i,0.)
            continue
        z=dict(state=x.tolist(),nominal=np.atleast_1d(planner.control(x,goal)).tolist())
        try:
            q=prepare(gate,g,z)
        except ValueError as exc:
            if 'outside' not in str(exc):
                raise
            outcome='out_of_grid'
            break
        solve=None
        if prev!=snap.key:
            solve=d.solve(snap.plane,arm.split('_')[1],d.op.dt*p.units.time)
            if not solve['resolved']:
                incomplete=solve
                outcome='unresolved'
                break
            prev=snap.key
        t=perf_counter()
        values=d.nodes(q['indices'])
        fetch=1000*(perf_counter()-t)
        if not rows:
            np.testing.assert_array_equal(values,d.field().reshape(-1)[q['indices']])
        h=q['w']@values
        slack=h[1:]-.8*h[0]
        assert np.isfinite(slack).all()
        good=np.flatnonzero(slack>=0)
        idx=int(good[0]) if len(good) else -1
        rows.append(dict(ms=ms,scan=i,state=x.tolist(),key=snap.key,idx=idx,
                         nodes=len(values),fetch_ms=fetch,solve=solve))
        if idx<0:
            outcome='infeasible'
            break
        cmd=np.atleast_1d(q['actions'][idx])
    first=next((z['ms'] for z,r in zip(rows,locked) if z['idx']!=r['ref']),None)
    summary=dict(outcome=outcome,ms=ms,gap=gap,queries=len(rows),first_diff_ms=first,
                 interventions=sum(r['idx']>0 for r in rows))
    if first is None and incomplete is None:
        assert len(rows)==len(locked)
        assert all(r['state']==z['state'] for r,z in zip(locked,rows))
    print(name,arm,summary,flush=True)
    return dict(summary=summary,rows=rows,final=x.tolist(),incomplete=incomplete)


def main():
    ap=ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--locked',type=Path,required=True)
    ap.add_argument('--names',nargs='+',default=NAMES)
    ap.add_argument('--arms',nargs='+',default=ARMS)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False,parents=True)
    lib=args.out/'feedback.so'
    src=Path(__file__).with_suffix('.cu')
    subprocess.run(['/usr/local/cuda/bin/nvcc','-O3','-arch=sm_86','--fmad=false','--ftz=false',
                    '-Xcompiler=-fPIC','--shared',str(src),'-o',str(lib)],check=True)
    write_json(args.out/'sources.json',{f.name:sha(f) for f in
        (src,Path(__file__),src.with_name('a14_sweep.cu'),src.with_name('a14_sweep.py'))})
    for name in args.names:
        g,c,p,case,contract=inputs(name)
        locked=read(args.locked/(name+'.json'))['rows']
        with ExitStack() as stack:
            gate=stack.enter_context(controller(p))
            devices={}
            for arm in args.arms:
                bits=int(arm[:2])
                if bits not in devices:
                    devices[bits]=Resident(lib,c.op,bits)
                    stack.callback(devices[bits].close)
                record=drive(name,arm,devices[bits],gate,g,p,case,contract,locked)
                write_json(args.out/(name+'_'+arm+'.json'),record)


if __name__=='__main__':
    main()
