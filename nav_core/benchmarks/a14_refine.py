"""Paired finite-K diagnostics with optional refinement on unresolved decisions.

Each refinement has the same speed and angle range. The directed allocation
moves a portion of the XY margin into the current forward half-space while
preserving the number of updated cells at every step. No reference lookup
influences either the allocation or the decision.
"""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a14_p0_local import (ARCHIVE, RESULTS, SCENES, K, GUARD64, bound_actions,
                                     check_boxes, check_plane, digest, records)
from benchmarks.a14_query_classes import classify
from benchmarks.a14_query_simd import build_simd
from benchmarks.a14_window import Cpu, controller, obs, prepare, scene_inputs, sweeps_cost

OLD=RESULTS.parent/'a14_query_simd'/'decisions.csv'
ARMS=('base','uniform','directed')


def direct(box,base,theta,shape):
    """Shift each rectangle within its domain, then ensure nesting."""
    # For a positive shift the left edge can move to the base left edge,
    # the right edge at most to the fixed physical boundary or the previous
    # right edge. The analogous negative shift uses the reflected interval.
    out=box.copy()
    for j,cosine,size in ((0,np.cos(theta),shape[0]),(2,np.sin(theta),shape[1])):
        shift=int(round(4*cosine))
        if shift==0:
            continue
        prev_lo,prev_hi=1,size-1
        for k,(a,b) in enumerate(box[:,j:j+2]):
            low=max(prev_lo-a,base[k,j+1]-b)
            high=min(prev_hi-b,base[k,j]-a)
            assert low<=high
            step=min(high,max(low,shift))
            prev_lo,prev_hi=a+step,b+step
            out[k,j:j+2]=prev_lo,prev_hi
    return out


def slack(lo,hi,w):
    c=w[1:]-.8*w[0]
    a,b=np.maximum(c,0.),np.minimum(c,0.)
    return a@lo+b@hi-.005-GUARD64,a@hi+b@lo-.005+GUARD64


def report(left,right,branch,action):
    """Reference is used only after computing all bounds and decisions."""
    yes=np.flatnonzero(left>=0)
    first=int(yes[0]) if len(yes) else None
    assert first is None or (branch!='fallback' and first>=action)
    chosen=earlier=why=None
    if branch=='margin':
        chosen=bool(left[action]>=0)
        earlier=bool(np.all(right[:action]<0))
        why={ (True,True):'resolved', (False,True):'chosen',
              (True,False):'earlier', (False,False):'both'}[chosen,earlier]
    return dict(any_pass=first,chosen_proved=chosen,earlier_rejected=earlier,blocker=why,
                chosen_lo=left[action]*1.6,chosen_hi=right[action]*1.6,
                prev_hi=right[:action].max()*1.6 if action else None,
                n_pass=len(yes),max_lower=left.max()*1.6)


def evaluate(paths,case,libs,full,old):
    g,op,p,v0,_=scene_inputs(case,(2,1,1))
    lower,upper=[Cpu(lib,g,op,v0.dynamics_params) for lib in libs]
    L=p.units.length
    assert L==1.6
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
    dist=np.min([b.distance(xy) for b in obs.scene(case)['w'].boxes],0)
    plane=((dist-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
    check_plane(lower,plane)
    planner=make_nominal(p,'pursuit')
    with controller(p) as gate:
        for path in paths:
            group=path.parent.name
            for j,row in enumerate(json.loads(path.read_text())['rows']):
                x=np.array(row['x'])
                z=x*np.array([L,L,1.,L/p.units.time])
                u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(case['goal']))).tolist()
                q=prepare(gate,g,dict(state=z.tolist(),nominal=u))
                ids,back=np.unique(q['indices'].ravel(),return_inverse=True)
                ids=ids.astype(np.int32)
                assert q['indices'].ndim==1 and len(ids)==len(back) and len(q['w'])<=61
                w=q['w'][:,np.argsort(back)]
                assert np.allclose(w.sum(1),1,atol=1.e-12,rtol=0)
                assert np.count_nonzero(w,axis=1).max()<=16
                key=(group,path.stem,j)
                exact=full[key]
                action=int(exact['full'])
                branch=classify(exact)
                base_ms=0.
                for arm in ('base',*(ARMS[1:] if j%2 else ARMS[:0:-1])):
                    start=perf_counter()
                    if arm=='base':
                        base=boxes=upper.boxes(x,ids,K,2,1)
                    else:
                        boxes=upper.boxes(x,ids,K,7,2)
                        # An extra speed layer on both sides for both refinements.
                        boxes[:-1,6]=np.maximum(boxes[:-1,6]-1,0)
                        boxes[:-1,7]=np.minimum(boxes[:-1,7]+1,op.shape[2])
                        if arm=='directed':
                            boxes=direct(boxes,base,x[2],op.shape)
                    check_boxes(boxes,op.shape,ids)
                    bot,t1=lower.solve(plane,None,None,boxes,ids,8)
                    top,t2=upper.solve(plane,None,None,boxes,ids,8)
                    lo,hi=bot.astype(float),top.astype(float)
                    if arm=='base':
                        rawlo,rawhi=lo,hi
                    else:
                        lo,hi=np.maximum(rawlo,lo),np.minimum(rawhi,hi)
                    assert np.max(np.abs([lo,hi]))<16
                    sel=bound_actions(lo,hi,w)
                    left,right=slack(lo,hi,w)
                    first=np.flatnonzero(left>=0)
                    elapsed=(perf_counter()-start)*1e3
                    assert w[0]@lo-GUARD64<=float(exact['h_full'])/L<=w[0]@hi+GUARD64
                    if arm=='base':
                        assert ('' if sel is None else str(sel))==old[key]['shared']
                        assert abs(L*(w[0]@(hi-lo))-float(old[key]['width']))<1e-12
                    diagnosis=report(left,right,branch,action)
                    if branch=='margin':
                        assert (sel is not None)==(diagnosis['blocker']=='resolved')
                    yield dict(group=group,case=path.stem,row=j,arm=arm,branch=branch,
                               full=action,shared=sel,wrong=int(sel is not None and sel!=action),
                               changed=int(exact['changed']),width=L*(w[0]@(hi-lo)),
                               Mnodes=2*sweeps_cost(boxes),kernel_ms=t1.sum()+t2.sum(),
                               partial_ms=elapsed,total_ms=base_ms+elapsed,**diagnosis)
                    if arm=='base':
                        base_ms=elapsed
                        if sel is not None:
                            break


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',required=True,type=Path)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    libs=build_simd(args.out)
    hashes=json.loads((RESULTS/'manifest.json').read_text())['sha256']
    for key,h in hashes.items():
        if key.startswith(('outputs/','benchmarks/')):
            assert digest(Path(key))==h,key
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    full=records(RESULTS/'paired.csv','K')
    old=records(OLD,'steps')
    assert len(full)==859 and full.keys()==old.keys()
    groups=defaultdict(list)
    for g in ('sudden','path'):
        for path in sorted((ARCHIVE/g).glob('*.json')):
            groups[path.stem].append(path)
    with (args.out/'decisions.csv').open('x') as f:
        writer=None
        for name in sorted(groups):
            for r in evaluate(groups[name],cases[name],libs,full,old):
                if writer is None:
                    writer=csv.DictWriter(f,fieldnames=list(r),lineterminator='\n')
                    writer.writeheader()
                writer.writerow(r)
                f.flush()
            print(name,flush=True)


if __name__=='__main__':
    main()
