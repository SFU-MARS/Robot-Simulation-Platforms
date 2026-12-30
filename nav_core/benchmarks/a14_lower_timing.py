"""End-to-end bound computation from prepared queries, including both recursions."""
import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_braking import (K, Cpu, braking, build_simd, compile_lower, costs, groups,
                                     lower_box, validate, check_boxes)
from benchmarks.a14_live import choose


def run(ref,out):
    base,hi=build_simd(out)
    halo=compile_lower(out,'halo')
    for name,g,op,dyn,plane,queries in groups():
        original,policy,upper=[Cpu(lib,g,op,dyn) for lib in (base,halo,hi)]
        validate(policy,plane)
        data=costs(braking(policy),plane)
        with np.load(ref/(name+'.npz')) as f:
            union,whole=f['ids'],f['whole']
        for j,(key,x,ids,w,a) in enumerate(queries):
            pos=np.searchsorted(union,ids)
            assert np.array_equal(union[pos],ids)
            truth=whole[pos].astype(float)
            h=w@truth
            s=h[1:]-.025-.8*(h[0]-.025)
            assert s[a]>=0
            arms=[('base',original,None,224),('brake',policy,data,224),('live',policy,data,160)]
            for label,cpu,loss,n in arms[j%3:]+arms[:j%3]:
                tic=perf_counter()
                b=lower_box(cpu,x,ids,64,7,4,2)
                lo=cpu.solve(plane,loss,None,b,ids,12)[0].astype(float)
                box=upper.boxes(x,ids,n,0,0)
                check_boxes(box,op.shape,ids)
                top=upper.solve(plane,None,None,box,ids,12)[0].astype(float)
                r=choose(lo,top,w)
                elapsed=1000*(perf_counter()-tic)
                assert np.all((lo<=truth)&(truth<=top))
                assert r['exact'] in (None,a)
                assert r['kind']!='rule' or s[r['idx']]>=0.
                yield dict(group=key[0],case=name,row=key[2],arm=label,upper=n,ms=elapsed,
                           any_pass=int(r['kind']=='rule'),exact=int(r['exact']==a),full=a,idx=r['idx'])


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--ref',type=Path,default=Path('outputs/a14-any-MYxjJmfB/ref'))
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    a.out.mkdir(exist_ok=False)
    with (a.out/'timed.csv').open('x') as fp:
        writer=None
        for row in run(a.ref,a.out):
            if writer is None:
                writer=csv.DictWriter(fp,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
            fp.flush()
