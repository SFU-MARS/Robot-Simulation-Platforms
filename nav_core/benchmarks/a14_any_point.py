"""Measure the decision value of a 256-layer point upper bound at all occupied nodes."""
import argparse
import csv
from pathlib import Path
from time import perf_counter

import numpy as np
from numba import njit

from benchmarks.a14_any import ARMS, K, groups, boxes, check_plane, certify, build_simd, Cpu
from benchmarks.a14_query_point import table
from nav_core.robots import load_profile


@njit(cache=True)
def verified_centers(plane,cap):
    m=len(cap)//2
    out=np.empty((plane.size,2),np.int32)
    n=0
    for i in range(m,plane.shape[0]-m):
        for j in range(m,plane.shape[1]-m):
            if plane[i,j]>cap[m,m]:
                continue
            ok=True
            for x in range(len(cap)):
                for y in range(len(cap)):
                    if not plane[i+x-m,j+y-m]<=cap[x,y]:
                        ok=False
                        break
                if not ok:
                    break
            if ok:
                out[n,0],out[n,1]=i,j
                n+=1
    return out[:n].copy()


@njit(cache=True)
def lookup(plane,ids,u,centers):
    m,nt,nv,ny=len(u)//2,u.shape[3],u.shape[2],plane.shape[1]
    hi=np.empty(len(ids),np.float64)
    for k in range(len(ids)):
        i=ids[k]
        t,v,x,y=i%nt,i//nt%nv,i//nt//nv//ny,i//nt//nv%ny
        best=plane[x,y]
        for r in range(len(centers)):
            a,b=x-centers[r,0]+m,y-centers[r,1]+m
            if 0<=a<len(u) and 0<=b<len(u):
                best=min(best,u[a,b,v,t])
        hi[k]=best
    return hi


def run(ref,out):
    libs=build_simd(out)
    p=load_profile('qbot_forward')
    saved=None
    for name,g,op,dyn,plane,queries in groups():
        low,high=[Cpu(lib,g,op,dyn) for lib in libs]
        check_plane(low,plane)
        if saved is None:
            saved=op
            cap,u=table(op,p,dyn,40,K,libs[1])
            check_plane(high,cap)
            lookup(plane,queries[0][2],u,verified_centers(plane,cap))
        assert saved.shape[2:]==op.shape[2:] and all(np.array_equal(getattr(saved,k),getattr(op,k))
                                                      for k in ('cx','cy','bt','bv','dx','dy','dt'))
        tic=perf_counter()
        centers=verified_centers(plane,cap)
        setup=(perf_counter()-tic)*1000
        with np.load(ref/(name+'.npz')) as f:
            union,whole=f['ids'],f['whole']
        for j,(key,x,ids,w,a) in enumerate(queries):
            pos=np.searchsorted(union,ids)
            assert np.array_equal(union[pos],ids)
            truth=whole[pos].astype(float)
            h=w@truth
            slack=h[1:]-.025-.8*(h[0]-.025)
            assert slack[a]>=0
            # Pair the three upper choices with a single, unchanged lower solve.
            tic=perf_counter()
            bot=low.solve(plane,None,None,boxes(low,x,ids,ARMS['angle_speed'][0]),ids,8)[0].astype(float)
            lower_ms=1000*(perf_counter()-tic)
            tic=perf_counter()
            point=lookup(plane,ids,u,centers)
            point_ms=1000*(perf_counter()-tic)
            tic=perf_counter()
            top=high.solve(plane,None,None,boxes(high,x,ids,ARMS['angle_speed'][1]),ids,8)[0].astype(float)
            upper_ms=1000*(perf_counter()-tic)
            for arm,z,cost in [('point',point,point_ms),('window',top,upper_ms),
                               ('both',None,upper_ms+point_ms)]:
                tic=perf_counter()
                if z is None:
                    z=np.minimum(point,top)
                exact,choice,left,right=certify(bot,z,w)
                total=lower_ms+cost+1000*(perf_counter()-tic)
                assert np.all((bot<=truth)&(truth<=z))
                assert np.all((left<=slack)&(slack<=right))
                assert exact is None or exact==a
                assert choice is None or slack[choice]>=0
                yield dict(group=key[0],case=name,row=key[2],arm=arm,anchors=len(centers),
                           setup_ms=setup,lower_ms=lower_ms,upper_ms=cost,partial_ms=total,
                           full=a,exact=exact,any_pass=choice,width=1.6*(w[0]@(z-bot)),
                           over=1.6*(w[0]@(z-truth)))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--ref',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False)
    with (args.out/'joint.csv').open('x') as f:
        writer=None
        for row in run(args.ref,args.out):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
