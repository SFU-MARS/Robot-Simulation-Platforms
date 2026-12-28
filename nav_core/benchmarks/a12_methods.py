"""Paired M0--M4 solver experiment. Run from nav_core, never from a live controller.

M1 is the raw union sampled on the world grid, without a terminal cap. M2--4
share its clamped version. M0 is dense from ell. E is an additional matched
timing control for M4. No method consumes a reference solution.
"""
from pathlib import Path
from time import perf_counter
import argparse
import os
import subprocess

import numpy as np

from benchmarks import a12_acceleration as acc, a12_native as native, a12_observation as obs
from benchmarks.a12_warm_update import clamp
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.a12_cuda import CudaJacobi

ROOT = obs.BASE.parent
TOL = obs.SETTINGS['method_tolerance']
REF = obs.SETTINGS['reference_tolerance']
BUDGET = obs.SETTINGS['max_sweeps']
METHODS = ['M0','M2','M3','M4','E']
FRACTION = .5


def phase(gpu, c, start, ell, mode, tol, fraction):
    """Same fast_brt CUDA entry point, including allocations and all transfers."""
    op = c.op
    assert start.shape == ell.shape == op.shape and start.size < 2**30
    count = np.zeros(1, np.int32)
    history = np.empty((BUDGET,3), np.int32)
    changes = np.empty(BUDGET)
    w = np.empty_like(ell)
    tick = perf_counter()
    err = gpu.run(*op.shape, op.bt, op.bv, c.lower, op.cx, op.cy, c.center_upper,
                  start, ell, mode, BUDGET, tol, fraction, w, count, history, changes)
    elapsed = perf_counter()-tick
    if err:
        raise RuntimeError(err.decode())
    n = int(count[0])
    if not (0 < n <= BUDGET and changes[n-1] <= tol):
        raise RuntimeError(f'nonconvergence for mode {mode}, {n} sweeps')
    return w, dict(sweeps=n, evaluations=int(history[:n,0].sum()),
                   sparse=int(history[:n,2].sum()), delta=float(changes[n-1]), seconds=elapsed)


def solve(gpu, c, seed, ell, method):
    if method == 'M0':
        return phase(gpu,c,ell,ell,4,REF,0.)
    if method == 'E':
        return phase(gpu,c,ell,ell,4,TOL,FRACTION)
    if method == 'M4':
        return phase(gpu,c,seed,ell,4,TOL,FRACTION)
    if method == 'M3':
        return phase(gpu,c,seed,ell,3,TOL,FRACTION)
    raise ValueError(method)


def run_case(gpu, out, name, c, raw, ell, meta, repeats):
    assert raw.shape == ell.shape == c.op.shape and np.isfinite(raw).all() and np.isfinite(ell).all()
    assert raw.dtype == ell.dtype == np.float64
    seed = clamp(raw,ell)
    meta.update(shape=list(ell.shape), raw=digest_array(raw), ell=digest_array(ell),
                seed=digest_array(seed), coeff={k:digest_array(v) for k,v in native.coefficients(c).items()})
    fields = dict(M1=raw)
    records = []
    for r in range(repeats):
        offset = (r+meta['index']) % len(METHODS)
        for method in METHODS[offset:]+METHODS[:offset]:
            if method=='M2':
                b, up = phase(gpu,c,seed,ell,2,0.,FRACTION)
                w, down = phase(gpu,c,b,ell,3,TOL,FRACTION)
                if not r:
                    fields['B'] = b
                else:
                    acc.bitwise(b,fields['B'])
                stats = dict(up=up,down=down,**{k:up[k]+down[k] for k in
                             ('seconds','sweeps','evaluations','sparse')})
            else:
                w,stats = solve(gpu,c,seed,ell,method)
            if not r:
                fields[method] = w
            else:
                acc.bitwise(w,fields[method])
            records.append(dict(rep=r,method=method,**stats))
    low = clamp(np.full_like(ell,ell.min()),ell)
    fields['lower'], lower_stats = phase(gpu,c,low,ell,4,REF,0.)
    if name.startswith('A12'):
        archived = meta['archived']
        assert all(digest_array(fields[key])==value for key,value in archived.items())
    fields['ell'] = ell
    assert all(np.isfinite(w).all() for w in fields.values())
    meta.update(records=records, lower_stats=lower_stats,
                hashes={k:digest_array(v) for k,v in fields.items()})
    with (out/(name+'.npz')).open('xb') as f:
        np.savez(f,**fields)
    write_json(out/(name+'.json'),meta)
    print(name, 'ms', {k:round(1000*np.median([v['seconds'] for v in records if v['method']==k]),1)
                       for k in METHODS}, flush=True)


def observations(args):
    for name in obs.SELECTED:
        data,g,c,p = acc.load_case(args.native,name)
        for e in data['events']:
            if e['tag']!=e['source']:
                continue
            tag = e['tag']
            events = [v for v in data['events'] if v['source']==tag]
            ell, w, ref, low, _ = acc.snapshot(args.native/name,e)
            with np.load(args.native/name/(tag+'_input.npz')) as f:
                raw = f['raw']
            assert all(digest_array(raw)==v['raw_sha'] and digest_array(ell)==v['ell_sha'] for v in events)
            yield 'A12_'+name+'_'+tag,c,raw,ell,dict(case=name,stage='A12',events=events,
                archived=dict(M0=digest_array(ref),M2=digest_array(w),lower=digest_array(low)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--library',type=Path,required=True)
    ap.add_argument('--native',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--stage',choices=['A12','frozen'],default='A12')
    ap.add_argument('--repeats',type=int,default=3)
    args = ap.parse_args()
    assert __debug__ and args.repeats>=1
    if args.stage=='frozen':
        from benchmarks.a12_frozen import frozen
        dataset = frozen()
    else:
        dataset = observations(args)
    args.out.mkdir(exist_ok=False,parents=True)
    sources=[Path(__file__),args.library,args.library.with_suffix('.cu'),Path('../fast-brt/benchmarks/a12_full.py'),
             Path('../fast-brt/fast_brt/a12_cuda.cu'),Path(native.__file__),Path(acc.__file__),Path(obs.__file__),
             Path('../fast-brt/fast_brt/theory_reference.py'),args.native/'acceptance.json']
    if args.stage=='frozen':
        sources.append(Path('benchmarks/a12_frozen.py'))
    protocol=dict(inputs={str(f):sha(f) for f in sources},repeats=args.repeats,settings=obs.SETTINGS,
                  fraction=FRACTION,environment=native.environment(),affinity=sorted(os.sched_getaffinity(0)),
                  gpu=subprocess.check_output(['nvidia-smi','--query-gpu=name,driver_version',
                                               '--format=csv,noheader'],text=True).strip())
    write_json(args.out/'protocol.json',protocol)
    gpu = CudaJacobi(args.library)
    for i,(name,c,raw,ell,meta) in enumerate(dataset):
        meta['index']=i
        # Prime each shape for a few sweeps before measuring a new grid.
        if not i:
            seed = clamp(raw,ell)
            for mode in (2,3,4):
                phase(gpu,c,seed,ell,mode,1e100,0.)
        run_case(gpu,args.out,name,c,raw,ell,meta,args.repeats)
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    write_json(args.out/'complete.json',dict(count=i+1,hashes={p.name:sha(p) for p in args.out.glob('*.json')}))


if __name__=='__main__':
    main()
