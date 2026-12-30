"""Matched asymmetric CPU windows for full-grid action and any-margin guarantees."""
import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_any_reference import groups
from benchmarks.a14_p0_local import K, check_plane, check_boxes, bound_actions
from benchmarks.a14_query_simd import build_simd
from benchmarks.a14_refine import slack
from benchmarks.a14_window import Cpu, sweeps_cost, pick

# XY margin, angle margin, extra speed slices on both sides of the usual window.
ARMS={'base':((2,1,0),(2,1,0)),
      'angle_speed':((2,2,1),(0,0,0)),
      'xy_angle_speed':((5,2,1),(0,0,0))}


def boxes(cpu,x,ids,spec):
    m,t,dv=spec
    b=cpu.boxes(x,ids,K,m,t)
    if dv:
        b[:-1,6]=np.maximum(b[:-1,6]-dv,0)
        b[:-1,7]=np.minimum(b[:-1,7]+dv,cpu.op.shape[2])
    check_boxes(b,cpu.op.shape,ids)
    return b


def certify(lo,hi,w):
    assert np.max(np.abs([lo,hi]))<16
    exact=bound_actions(lo,hi,w)
    left,right=slack(lo,hi,w)
    yes=np.flatnonzero(left>=0.)
    return exact,int(yes[0]) if len(yes) else None,left,right


def run(ref,libs,arms):
    for name,g,op,dyn,plane,queries in groups():
        low,high=[Cpu(lib,g,op,dyn) for lib in libs]
        check_plane(low,plane)
        with np.load(ref/(name+'.npz')) as f:
            union,whole,grid_ms=f['ids'],f['whole'],float(f['ms'])
        for j,(k,x,ids,w,a) in enumerate(queries):
            pos=np.searchsorted(union,ids)
            assert np.array_equal(union[pos],ids)
            nodes=whole[pos].astype(float)
            h=w@nodes
            s=h[1:]-.025-.8*(h[0]-.025)
            assert pick(h,.025)==a and s[a]>=0. and a>0
            off=j%len(arms)
            for arm in arms[off:]+arms[:off]:
                ls,us=ARMS[arm]
                start=perf_counter()
                b=boxes(low,x,ids,ls)
                upper=boxes(high,x,ids,us) if ls!=us else b
                bot,t1=low.solve(plane,None,None,b,ids,8)
                top,t2=high.solve(plane,None,None,upper,ids,8)
                lo,hi=bot.astype(float),top.astype(float)
                exact,candidate,left,right=certify(lo,hi,w)
                ms=(perf_counter()-start)*1.e3
                # Everything below this line is offline validation.
                assert np.all((lo<=nodes)&(nodes<=hi))
                assert np.all((left<=s)&(s<=right))
                yield dict(group=k[0],case=name,row=k[2],arm=arm,full=a,exact=exact,
                           any_pass=candidate,wrong_exact=int(exact is not None and exact!=a),
                           wrong_any=int(candidate is not None and s[candidate]<0.),
                           selected_slack=1.6*s[candidate] if candidate is not None else None,
                           bound_slack=1.6*left[candidate] if candidate is not None else None,
                           max_lower=1.6*left.max(),full_slack=1.6*s[a],width=1.6*(w[0]@(hi-lo)),
                           low_Mnodes=sweeps_cost(b),high_Mnodes=sweeps_cost(upper),
                           low_ms=t1.sum(),high_ms=t2.sum(),partial_ms=ms,reference_ms=grid_ms)
        print(name,flush=True)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--ref',required=True,type=Path)
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--arms',choices=ARMS,nargs='+',default=list(ARMS))
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    libs=build_simd(args.out)
    with (args.out/'decisions.csv').open('x') as f:
        writer=None
        for r in run(args.ref,libs,args.arms):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(r),lineterminator='\n')
                writer.writeheader()
            writer.writerow(r)
            f.flush()


if __name__=='__main__':
    main()
