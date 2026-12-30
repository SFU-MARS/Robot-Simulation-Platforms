"""Offline A1.4 conditional same-K decision enclosure. No change to the production kernel.

The target is the archived ell-start FP32 grid, not the 40 s reference. See §4.9
for the arithmetic assumptions. A None result never authorizes a control.
"""
import argparse
import csv
import json
import subprocess
from collections import defaultdict
from pathlib import Path
from time import perf_counter

import numpy as np
from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a14_query_audit import digest
from benchmarks.a14_window import Cpu, controller, obs, pick, prepare, scene_inputs

DELTA = 1/64
GUARD64 = 1.e-10
K = 256
RESULTS = Path('benchmarks/results/experiment_a/a14_query_audit')
ARCHIVE = Path('outputs/a14-window')


def build(out):
    # Only instrument the last expression in a private copy, to keep the
    # original box reads, ping-pong buffers and stencil evaluation identical.
    text = Path('benchmarks/a14_cpu.cpp').read_text()
    line = 'O[y]=P[y]<=z?P[y]:z;'
    assert text.count(line)==1
    shift = 'O[y]=std::min(P[y]+float(256-n+k+1)*0.015625f, z+0.015625f);'
    src = out/'lower.cpp'
    src.write_text(text.replace(line, shift))
    lib = out/'lower.so'
    subprocess.run(['g++','-O3','-mavx2','-ffp-contract=off','-fno-math-errno',
                    '-fno-trapping-math','-fopenmp','-shared','-fPIC',str(src),'-o',str(lib)],check=True)
    return lib


def guards(cpu, plane):
    # Stored coefficients lifted to float64. Large gap to stated bounds
    # dominates rounding of these validation inequalities.
    assert np.isfinite(plane).all() and abs(plane).max() <= 8
    ax, ay = np.abs(cpu.cx.astype(float)), np.abs(cpu.cy.astype(float))
    assert (ax+ay).max()+cpu.o.bt+cpu.o.bv < .99
    assert min(cpu.o.bt,cpu.o.bv) >= 0
    D = max(np.abs(np.diff(plane.astype(float),axis=i)).max() for i in (0,1))
    assert D*(ax+ay).max() < DELTA - 1.e-7
    # Step allowance 16*u*M per layer incl. shift. M exceeds possible
    # magnitudes of inputs at any step, including accumulated roundoff.
    M = int(np.ceil(abs(plane).max()))+1
    return 2.**-20*M, 2.**-20*(M+4)


def bound_actions(lo,hi,w,e=.025,shared=True):
    """Return an index, -1 for no action or None for unresolved."""
    assert np.isfinite([lo,hi]).all() and np.all(lo<=hi)
    assert w.ndim==2 and len(w)>1 and w.shape[1]==len(lo)
    assert w.shape[1]<=976 and np.abs(w).sum(1).max()<1.01
    def interval(c):
        pos, neg = np.maximum(c,0.), np.minimum(c,0.)
        return pos@lo+neg@hi, pos@hi+neg@lo
    a,b = interval(w)
    if shared:
        l,r = interval(w[1:]-.8*w[0])
    else:
        l,r = a[1:]-.8*b[0], b[1:]-.8*a[0]
    l, r = l-.2*e-GUARD64, r-.2*e+GUARD64
    unknown = np.flatnonzero(r>=0)
    if len(unknown):
        i = int(unknown[0])
        return i if l[i]>=0 else None
    if b[1:].max() < -GUARD64:
        return -1
    best = int(np.argmax((a+b)[1:]))
    if a[1+best]<=GUARD64:
        return None
    competitors = np.delete(w[1:],best,axis=0)
    if shared:
        dif = interval(w[1+best]-competitors)[0]
    else:
        dif = a[1+best]-np.delete(b[1:],best)
    return best if np.all(dif>GUARD64) else None


def evaluate(paths,case,lower_lib,full,steps):
    g,op,p,v0,_=scene_inputs(case,(2,1,1))
    upper=Cpu(ARCHIVE/'cpu.so',g,op,v0.dynamics_params)
    lower=Cpu(lower_lib,g,op,v0.dynamics_params)
    L=p.units.length
    assert L==1.6
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
    dist=np.min([b.distance(xy) for b in obs.scene(case)['w'].boxes],0)
    plane=((dist-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
    gu,gl=guards(upper,plane)
    goal=np.array(case['goal'])
    planner=make_nominal(p,'pursuit')
    with controller(p) as gate:
        for path in paths:
            group=path.parent.name
            for j,row in enumerate(json.loads(path.read_text())['rows']):
                x=np.array(row['x'])
                z=x*np.array([L,L,1.,L/p.units.time])
                u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,goal)).tolist()
                q=prepare(gate,g,dict(state=z.tolist(),nominal=u))
                ids,back=np.unique(q['indices'].ravel(),return_inverse=True)
                ids=ids.astype(np.int32)
                assert q['indices'].ndim==1 and len(ids)==len(back) and len(q['w'])<=61
                w=q['w'][:,np.argsort(back)]
                assert np.allclose(w.sum(1),1,atol=1.e-12,rtol=0)
                assert np.count_nonzero(w,axis=1).max()<=16
                exact=full[(group,path.stem,j)]
                for n in steps:
                    start=perf_counter()
                    boxes=upper.boxes(x,ids,n,2,1)
                    top,t1=upper.solve(plane,None,None,boxes,ids,8)
                    bot,t2=lower.solve(plane,None,None,boxes,ids,8)
                    lo=bot.astype(float)-K*DELTA-(n*gl+K*gu)
                    hi=top.astype(float)+(n+K)*gu
                    assert np.max(np.abs([lo,hi]))<16
                    sel=bound_actions(lo,hi,w)
                    elapsed=(perf_counter()-start)*1e3
                    sep=bound_actions(lo,hi,w,shared=False)
                    if f'ell|2,1|{n}' in row['arms']:
                        assert pick(w@top.astype(float),.025)==int(row['arms'][f'ell|2,1|{n}'][0])
                    assert sep is None or sel==sep
                    assert sel is None or sel==int(exact['full'])
                    assert w[0]@lo-GUARD64<=float(exact['h_full'])/L<=w[0]@hi+GUARD64
                    yield dict(group=group,case=path.stem,row=j,steps=n,full=int(exact['full']),
                               nominal=int(exact['full'])==0,shared=sel,separate=sep,
                               naive=pick(w@top.astype(float),.025),width=L*(w[0]@(hi-lo)),
                               kernel_ms=t1.sum()+t2.sum(),partial_ms=elapsed)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--steps',nargs='+',type=int,default=[128,192,240,248,255,256])
    ap.add_argument('--limit',type=int)
    args=ap.parse_args()
    assert all(1<=n<=K for n in args.steps)
    args.out.mkdir(parents=True,exist_ok=False)
    lib=build(args.out)
    hashes=json.loads((RESULTS/'manifest.json').read_text())['sha256']
    for key,h in hashes.items():
        if key.startswith(('outputs/','benchmarks/')):
            assert digest(Path(key))==h, key
    cases={c['id']:c for c in json.loads(Path('outputs/a14-heldout/scenes.json').read_text())['cases']}
    with (RESULTS/'paired.csv').open() as f:
        full={(r['group'],r['case'],int(r['row'])):r for r in csv.DictReader(f)
              if int(r['K'])==K and r['m']=='2'}
    assert len(full)==859
    groups=defaultdict(list)
    for g in ('sudden','path'):
        for path in sorted((ARCHIVE/g).glob('*.json')):
            groups[path.stem].append(path)
    with (args.out/'decisions.csv').open('x') as f:
        writer=None
        for name in sorted(groups)[:args.limit]:
            rows=list(evaluate(groups[name],cases[name],lib,full,args.steps))
            if not rows: continue
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
                writer.writeheader()
            writer.writerows(rows)
            f.flush()
            print(name,len(rows),sum(r['shared'] is not None for r in rows),flush=True)


if __name__=='__main__':
    main()
