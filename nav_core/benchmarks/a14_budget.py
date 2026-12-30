"""A1.4 FP32 fixed-clock trials and independent frozen-map timing probes.

The previous arm places the primitive once, then caps the most recent published
field. T labels sweep work for primitive and previous, physical lookahead for ell.
"""
import argparse
from contextlib import ExitStack
import ctypes as ct
import json
import math
import os
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from benchmarks.a14_cases import (ParallelMotion, Primitive, Resident, controller, drive,
                                  obs, scene_inputs, sha, write_json)
from benchmarks.a14_sweep import digest_array

CASES = ['qbot_forward_A04','qbot_forward_A15','burger_A09','burger_A15']
ARMS = ['ell_T10','prim_T10','prev_T10','ell_T12','ell_T14']


def inherit(dst, src):
    dst.dll.reuse_field.restype = ct.c_char_p
    dst.call('reuse_field',dst.s,src.s)


class Buffer(Resident):
    """Share the seed policy across the two alternately published buffers."""
    previous = None

    def seed(self, plane):
        super().seed(plane)
        ctx = self.previous
        if ctx is None:
            return
        if ctx['last'] is None:
            assert digest_array(plane) == ctx['hash']
            if len(ctx['faces']):
                ctx['table'].place(self,ctx['faces'])
        else:
            inherit(self,ctx['last'])
        ctx['last'] = self


def bootstrap(case,g,p,table):
    sensor = ParallelMotion(g,p,case,'a14_cases')
    sensor.captures[0] = sensor.start.copy()
    snap = sensor.observe(0,0.)
    with controller(p) as gate:
        faces = gate.scene(np.array(snap.state),sensor.occ).faces
    return dict(last=None,faces=faces,table=table,hash=digest_array(snap.plane))


def cpu_start(v0,g,faces,op,plane):
    ell = np.broadcast_to(plane[:,:,None,None],op.shape)
    field = np.minimum(obs.grid_min_value(v0,g,faces).reshape(op.shape),ell) if len(faces) else ell.copy()
    field[[0,-1]] = ell[[0,-1]]
    field[:,[0,-1]] = ell[:,[0,-1]]
    return field


def timed_start(d,plane,table,faces):
    d.seed(plane)
    if len(faces):
        table.place(d,faces)


def stationary(d,plane,tol):
    t = perf_counter()
    d.seed(plane)
    for k in range(32,30001,32):
        delta = float(d.run(32,2)[-1])
        if delta<=tol:
            break
    ms = (perf_counter()-t)*1000
    return dict(k=k,delta=delta,ms=ms,resolved=delta<=tol)


def frozen(args,case,g,op,p,v0,table,pair,precise):
    path = args.logs/(case['id']+'_ell_T10M40.json')
    log = json.loads(path.read_text())
    assert log['summary']['clock'] and list(op.shape)==log['summary']['grid']
    changes = [r for r in log['jobs'] if r['changed']]
    select = {changes[k]['scan'] for k in (0,len(changes)//2,-1)}
    keys = {r['scan']:r['key'] for r in changes}
    sensor = ParallelMotion(g,p,case,'a14_cases')
    d,old = pair
    rows = []
    with controller(p) as gate:
        for i in range(max(select)+1):
            sensor.captures[i] = np.array(log['captures'][str(i)])
            snap = sensor.observe(i,0.)
            if i and i not in keys:
                continue
            if i:
                assert snap.key==keys[i]
            faces = gate.scene(np.array(snap.state),sensor.occ).faces
            if i not in select:
                continue
            plane = snap.plane
            timed_start(d,plane,table,faces)
            gpu = d.field()
            ref = cpu_start(v0,g,faces,op,plane)
            assert np.isfinite(gpu).all()
            assert np.max(abs(gpu-ref))<1e-4
            # Check projected reuse on an arbitrary previous field, including odd parity.
            old.seed(plane)
            old.run(3,3)
            expected = old.field()
            other = plane-.01
            d.seed(other)
            inherit(d,old)
            expected = np.minimum(expected,other.astype(np.float32)[:,:,None,None])
            expected[[0,-1]] = other[[0,-1],:,None,None]
            expected[:,[0,-1]] = other[:,[0,-1],None,None]
            np.testing.assert_array_equal(d.field(),expected)
            costs = dict(cpu=[],gpu=[],ell=[])
            rng = np.random.default_rng(46)
            for _ in range(5):
                for mode in rng.permutation(list(costs)):
                    t = perf_counter()
                    if mode=='gpu':
                        timed_start(d,plane,table,faces)
                    elif mode=='ell':
                        d.seed(plane)
                    else:
                        cpu_start(v0,g,faces,op,plane)
                    costs[mode].append(1000*(perf_counter()-t))
            precise.seed(plane)
            precise.run(32,2)
            d.run(32,2)
            row = dict(scan=i,key=snap.key,faces=len(faces),start_ms=costs,
                       error=float(np.max(abs(gpu-ref))),
                       sign=int(np.count_nonzero((gpu<0)!=(ref<0))),
                       fp32=stationary(d,plane,2e-6),fp64=stationary(precise,plane,1e-12))
            w = precise.field()
            ell = np.broadcast_to(plane[:,:,None,None],op.shape)
            row['residual64'] = float(np.max(abs(op.step_numpy(w,ell)-w)))
            if row['fp64']['resolved']:
                assert row['residual64']<=1e-10
            rows.append(row)
            print(case['id'],i,len(faces),*[round(float(np.median(v)),3) for v in costs.values()],
                  row['fp32'],row['fp64'],flush=True)
    return dict(source=sha(path),grid=list(op.shape),rows=rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--logs',type=Path,default=Path('outputs/a14-infeasible/clock'))
    ap.add_argument('--cases',nargs='+',default=CASES)
    ap.add_argument('--arms',nargs='+',choices=ARMS+['prev_T5','prim_T5','ell_T10F','ell_T10M40'],default=ARMS)
    ap.add_argument('--probe',action='store_true')
    args = ap.parse_args()
    assert __debug__
    args.out.mkdir(exist_ok=False,parents=True)
    src = Path(__file__).with_suffix('.cu')
    lib = args.out/'budget.so'
    sources = {p.name:sha(p) for p in src.parent.glob('a14_*')
               if p.stem in ('a14_sweep','a14_feedback','a14_cases','a14_fixed_clock','a14_budget')}
    subprocess.run(['/usr/local/cuda/bin/nvcc','-O3','-arch=sm_86','--ftz=false','--fmad=false',
                    '-Xcompiler=-fPIC','--shared',str(src),'-o',str(lib)],check=True)
    write_json(args.out/'protocol.json',dict(sources=sources,compiled=sha(lib),
               affinity=sorted(os.sched_getaffinity(0)),threads=os.getenv('NUMBA_NUM_THREADS'),
               gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version','--format=csv'],text=True)))
    cases = {c['id']:c for c in obs.load()['cases']}
    for name in args.cases:
        case = cases[name]
        g,op,p,v0,_ = scene_inputs(case)
        with ExitStack() as stack:
            pair = [Buffer(lib,op,32) for _ in range(2)]
            for d in pair:
                stack.callback(d.close)
            table = Primitive(lib,g,v0)
            stack.callback(table.close)
            if args.probe:
                precise = Resident(lib,op,64)
                stack.callback(precise.close)
                result = frozen(args,case,g,op,p,v0,table,pair,precise)
                write_json(args.out/(name+'.json'),result)
                continue
            for arm in args.arms:
                ctx = bootstrap(case,g,p,table) if arm.startswith('prev_') else None
                for d in pair:
                    d.previous = ctx
                run,_ = drive(case,arm,pair,table,g,p,40,True)
                s = run['summary']
                assert s['clock'] and s['phase']==40
                assert all(r['scan']==r['ms']//100 for r in run['rows'])
                assert all(r['age_ms']<=100 and r['response_ms']<=50 for r in run['rows'] if r['status']=='available')
                print(name,arm,s['outcome'],s['ms'],s.get('ready_ms'),flush=True)
                write_json(args.out/(name+'_'+arm+'.json'),run)


if __name__=='__main__':
    main()
