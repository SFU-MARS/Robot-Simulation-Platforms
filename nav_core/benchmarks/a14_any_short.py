"""Truncate only the upper recursion. The lower and the comparison target stay at K."""
import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_any import ARMS, K, groups, boxes, check_plane, certify, build_simd, Cpu
from benchmarks.a14_p0_local import check_boxes
from benchmarks.a14_window import sweeps_cost


def budget_layers(elapsed_ms):
    """Reserve 0.25 ms for the test and round up observed pilot P99 upper costs."""
    for layers,cost in [(256,19.),(224,11.5),(192,7.1),(160,4.3)]:
        if elapsed_ms+cost+.25<=40:
            return layers
    return 128


def run(ref,out,adaptive=False):
    libs=build_simd(out)
    horizons=[192,224,0] if adaptive else [128,160,192,224,K]
    for name,g,op,dyn,plane,queries in groups():
        low,high=[Cpu(lib,g,op,dyn) for lib in libs]
        check_plane(low,plane)
        with np.load(ref/(name+'.npz')) as f:
            union,whole=f['ids'],f['whole']
        for j,(key,x,ids,w,a) in enumerate(queries):
            pos=np.searchsorted(union,ids)
            assert np.array_equal(union[pos],ids)
            truth=whole[pos].astype(float)
            h=w@truth
            s=h[1:]-.025-.8*(h[0]-.025)
            assert s[a]>=0
            tic=perf_counter()
            bot=low.solve(plane,None,None,boxes(low,x,ids,ARMS['angle_speed'][0]),ids,8)[0].astype(float)
            lower_ms=1000*(perf_counter()-tic)
            offset=j%len(horizons)
            for arm in horizons[offset:]+horizons[:offset]:
                tic=perf_counter()
                t=arm or budget_layers(lower_ms)
                b=high.boxes(x,ids,t,0,0)
                check_boxes(b,op.shape,ids)
                top=high.solve(plane,None,None,b,ids,8)[0].astype(float)
                upper_ms=1000*(perf_counter()-tic)
                exact,choice,left,right=certify(bot,top,w)
                total=lower_ms+1000*(perf_counter()-tic)
                assert np.all((bot<=truth)&(truth<=top))
                assert np.all((left<=s)&(s<=right))
                assert exact is None or exact==a
                assert choice is None or s[choice]>=0
                yield dict(group=key[0],case=name,row=key[2],policy=arm or "budget",layers=t,
                           lower_ms=lower_ms,upper_ms=upper_ms,partial_ms=total,
                           full=a,exact=exact,any_pass=choice,width=1.6*(w[0]@(top-bot)),
                           upper_Mnodes=sweeps_cost(b),over=1.6*(w[0]@(top-truth)))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--ref',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--adaptive',action='store_true')
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False)
    with (args.out/'short.csv').open('x') as f:
        writer=None
        for row in run(args.ref,args.out,args.adaptive):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
