"""Factor unresolved margin tests by replacing one side at a time offline."""
import argparse
import csv
from pathlib import Path

import numpy as np

from benchmarks.a14_any import ARMS, K, Cpu, boxes, check_plane, build_simd, groups, check_boxes
from benchmarks.a14_refine import slack
from benchmarks.a14_query_point import table
from benchmarks.a14_any_point import verified_centers, lookup
from nav_core.robots import load_profile


def replay(ref,out):
    libs=build_simd(out)
    p=load_profile('qbot_forward')
    first=None
    for name,g,op,dyn,plane,queries in groups():
        low,high=[Cpu(lib,g,op,dyn) for lib in libs]
        check_plane(low,plane)
        if first is None:
            first=op
            cap,u=table(op,p,dyn,40,K,libs[1])
        assert all(np.array_equal(getattr(first,k),getattr(op,k)) for k in
                   ('cx','cy','dt','bt','bv','dx','dy','theta','speeds'))
        centers=verified_centers(plane,cap)
        with np.load(ref/(name+'.npz')) as f:
            union,whole=f['ids'],f['whole']
        for key,x,ids,w,a in queries:
            pos=np.searchsorted(union,ids)
            assert np.array_equal(union[pos],ids)
            truth=whole[pos].astype(float)
            h=w@truth
            actual=h[1:]-.025-.8*(h[0]-.025)
            assert actual[a]>=0
            pt=lookup(plane,ids,u,centers)
            for span,n in [(112,160),(256,192),(256,256)]:
                b=boxes(low,x,ids,ARMS['angle_speed'][0])
                b[:K-span]=b[K-span]
                check_boxes(b,op.shape,ids)
                lo=low.solve(plane,None,None,b,ids,12)[0].astype(float)
                box=high.boxes(x,ids,n,0,0)
                check_boxes(box,op.shape,ids)
                top=high.solve(plane,None,None,box,ids,12)[0].astype(float)
                assert np.all((lo<=truth)&(truth<=top)&(truth<=pt))
                def best(l,r):
                    left,right=slack(l,r,w)
                    assert np.all((left<=actual)&(actual<=right))
                    return float(left.max())
                yield dict(group=key[0],case=name,row=key[2],span=span,layers=n,
                           window=best(lo,top),point=best(lo,pt),both=best(lo,np.minimum(top,pt)),
                           lower_exact=best(truth,top),upper_exact=best(lo,truth),actual=actual.max())


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--ref',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False)
    with (args.out/'diagnosis.csv').open('x') as f:
        writer=None
        for row in replay(args.ref,args.out):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
            f.flush()
