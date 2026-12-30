"""Paired dense sweep study on locked A1.3 maps. Run from nav_core."""
import argparse
import ctypes as ct
import json
import subprocess
from contextlib import ExitStack
from pathlib import Path
from time import perf_counter

import numpy as np
from benchmarks.a13_locked import inputs
from benchmarks.a13_bounds import controller, prepare
from benchmarks.a_theory_validation import digest_array, sha, write_json

NAMES = ['burger_A09', 'burger_A15', 'qbot_forward_A15', 'qbot_forward_A04']
HORIZONS = [.5, 1, 2, 3, 5, 10]
TOL = [1e-3, 1e-4, 1e-5, 1e-6, 1e-8, 1e-11, 1e-12]
MODES = {0:'sync', 1:'batch', 2:'graph', 3:'fixed', 4:'sync_paired'}


class Dense:
    def __init__(self, lib, op, bits):
        self.dll = ct.CDLL(str(lib.resolve()))
        self.op = op
        self.dtype = np.float64 if bits == 64 else np.float32
        self.s = ct.c_void_p()
        for name in ['create','run','seed','read_field']:
            getattr(self.dll,name).restype = ct.c_char_p
        self.dll.destroy.restype = None
        self.call('create',ct.byref(self.s),bits,*map(int,op.shape),
                  ct.c_double(op.bt),ct.c_double(op.bv),
                  self.array(op.cx),self.array(op.cy))

    def array(self, x):
        return np.ascontiguousarray(x,dtype=self.dtype).ctypes

    def call(self, method, *args):
        err = getattr(self.dll,method)(*args)
        if err:
            raise RuntimeError(err.decode())

    def close(self):
        self.dll.destroy(self.s)

    def seed(self, plane):
        assert plane.shape == self.op.shape[:2] and np.isfinite(plane).all()
        self.call('seed', self.s, self.array(plane))

    def run(self, steps, mode=1):
        trace = np.empty(steps)
        self.call('run',self.s,int(steps),mode,trace.ctypes)
        return trace

    def field(self):
        x,y,v,t = self.op.shape
        field = np.empty((v,t,x,y),self.dtype)
        self.call('read_field',self.s,field.ctypes)
        return np.ascontiguousarray(field.transpose(2,3,0,1))


def load(folder, name):
    path = folder / (name+'.json')
    log = json.loads(path.read_text())
    assert sha(path.with_suffix('.npz')) == log['sha']
    with np.load(path.with_suffix('.npz')) as f:
        planes = f['planes']
    return planes, log['rows']


def trace_to_stop(gpu, plane):
    gpu.seed(plane)
    trace = []
    while len(trace)<30000:
        d = gpu.run(min(32,30000-len(trace)))
        trace.extend(d.tolist())
        if np.any(d <= 1e-12):
            break
    assert min(trace)<=1e-12
    return {str(v):next(i for i,d in enumerate(trace,1) if d<=v) for v in TOL}


def query_data(gate,g,rows):
    data=[]
    for r in rows:
        q=prepare(gate,g,r)
        data.append((r,q['indices'],q['w']))
    return data


def evaluate(w,ref,requests):
    x=w[1:-1,1:-1]
    y=ref[1:-1,1:-1]
    a=x<0
    b=y<0
    row=dict(miss=int((~a & b).sum()),extra=int((a & ~b).sum()),
             max_error=float(np.abs(x-y).max()),different=0,failed_ref=0,
             rejected_all=0,changed_interventions=0,max_slack_error=0.,changed_ms=[])
    for r,idx,weights in requests:
        h=weights@w.reshape(-1)[idx]
        slack=h[1:]-.8*h[0]
        feasible=np.flatnonzero(slack>=0)
        ans=int(feasible[0]) if len(feasible) else -1
        row['max_slack_error']=max(row['max_slack_error'],float(np.max(abs(slack-r['slack']))))
        if ans!=r['ref']:
            row['different']+=1
            row['changed_ms'].append([r['ms'],int(r['ref']),ans])
            row['failed_ref']+=int(ans>=0 and r['slack'][ans]<0)
            row['rejected_all']+=int(ans==-1)
            row['changed_interventions']+=int(r['changed'] and r['ref']!=0)
    return row


def frames(d,plane,targets):
    d.seed(plane)
    last=0
    for n in sorted(set(targets.values())):
        trace=d.run(n-last)
        last=n
        field=d.field()
        assert np.isfinite(field).all()
        yield n,field,float(trace[-1])


def audit_plane(plane,qs,ds,seconds,check):
    fp64,fp32=ds
    times={f'T{t:g}':int(np.ceil(t/seconds)) for t in HORIZONS}
    stops=trace_to_stop(fp64,plane)
    n=stops['1e-12']
    fp64.seed(plane)
    fp64.run(n)
    ref=fp64.field()
    if check:
        test=np.broadcast_to(plane[:,:,None,None],ref.shape).copy()
        fp64.seed(plane)
        fp64.run(1)
        np.testing.assert_array_equal(fp64.field(),fp64.op.step_numpy(test,test))
        residual=np.max(np.abs(fp64.op.step_numpy(ref,test)-ref))
        assert residual<=1e-10
    result={}
    for bits,d,targets in [(64,fp64,{**times,**stops}),(32,fp32,{**times,'paired':n})]:
        for k,w,delta in frames(d,plane,targets):
            info=evaluate(w,ref,qs)
            info.update(k=k,delta=delta)
            for key,step in targets.items():
                if step==k:
                    result[f'{bits}_{key}']=info
    r=result['64_1e-12']
    assert r['different']==0 and r['max_slack_error']<1e-7,r
    return result


def study(args,name,ds,g,p,planes,rows):
    grouped={}
    for r in rows:
        key=digest_array(planes[r['scan']])
        grouped.setdefault(key,[]).append(r)
    out=[]
    sec=ds[0].op.dt*p.units.time
    print(name,len(grouped),sec,flush=True)
    with controller(p) as gate:
        for key,subset in grouped.items():
            scan=subset[0]['scan']
            plane=planes[scan]
            metrics=audit_plane(plane,query_data(gate,g,subset),ds,sec,not out)
            out.append(dict(scan=scan,hash=key,queries=len(subset),metrics=metrics))
            if len(out)%10==0 or len(out)==1:
                print(name,len(out),metrics['64_1e-12']['k'],flush=True)
    write_json(args.out/(name+'.json'),dict(dt_s=sec,shape=list(ds[0].op.shape),maps=out))


def paired(ds,plane,n,reps):
    # Every arm performs n identical steps. Exclude seed, final field readback,
    # JIT, graph construction and verification. Verify outside each timed region.
    arms=[(i,m) for i in (0,1) for m in (4,1,2,3)]
    rng=np.random.default_rng(46)
    expected={}
    times={f'{[64,32][i]}_{MODES[m]}':[] for i,m in arms}
    for rep in range(reps+1):
        for j in rng.permutation(len(arms)):
            i,m=arms[j]
            key=f'{[64,32][i]}_{MODES[m]}'
            d=ds[i]
            d.seed(plane)
            t=perf_counter()
            trace=d.run(n,m)
            elapsed=(perf_counter()-t)*1000
            digest=digest_array(d.field())
            assert digest==expected.setdefault(i,digest)
            if m!=3:
                assert digest_array(trace)==expected.setdefault(i+2,digest_array(trace))
            if rep:
                times[key].append(elapsed)
    return times


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--locked',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--mode',choices=['audit','timing'],default='audit')
    ap.add_argument('--names',nargs='+',default=NAMES)
    ap.add_argument('--reps',type=int,default=7)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False,parents=True)
    src=Path(__file__).with_suffix('.cu')
    lib=args.out/'dense.so'
    cmd=['/usr/local/cuda/bin/nvcc','-O3','-arch=sm_86','--fmad=false','--ftz=false',
         '-Xcompiler=-fPIC','--shared',str(src),'-o',str(lib)]
    subprocess.run(cmd,check=True)
    write_json(args.out/'protocol.json',dict(cuda=sha(src),python=sha(Path(__file__)),flags=cmd[1:7],
        inputs={n:sha(args.locked/(n+'.json')) for n in args.names},
        gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version','--format=csv'],text=True)))
    for name in args.names:
        g,c,p,_,_=inputs(name)
        planes,rows=load(args.locked,name)
        with ExitStack() as stack:
            ds=[]
            for bits in [64,32]:
                ds.append(Dense(lib,c.op,bits))
                stack.callback(ds[-1].close)
            if args.mode=='audit':
                study(args,name,ds,g,p,planes,rows)
            else:
                scan=next((r['scan'] for r in rows if r['changed'] and r['ref']!=0),1)
                times=paired(ds,planes[scan],128,args.reps)
                print(name,scan,{k:round(float(np.median(v)),3) for k,v in times.items()},flush=True)
                write_json(args.out/(name+'.json'),dict(scan=scan,steps=128,ms=times))


if __name__=='__main__':
    main()
