"""Conditional lower primitive for QBot. Solve only on a private copy of the CPU stencil."""
import argparse
import csv
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from benchmarks.a14_any import K, Cpu, boxes, check_plane, build_simd, groups, check_boxes
from benchmarks.a14_refine import slack
from benchmarks.a14_query_simd import vector_source
from benchmarks.a14_p0_local import FLAGS, SOURCE
from benchmarks.a14_window import sweeps_cost


def braking(cpu):
    """Worst loss in model units. DP minimizes XY path length on the discrete stencil."""
    v,t=cpu.op.shape[2:]
    xy=(abs(cpu.cx.astype(float))+abs(cpu.cy.astype(float))).reshape(v,t)
    a,b=cpu.o.bv,cpu.o.bt
    assert xy.max()+a+b<.99 and min(a,b)>=0
    cost=np.zeros((K+1,v,t),np.float32)
    for k in range(K):
        c=cost[k].astype(float)
        turn=np.minimum(np.roll(c,1,1),np.roll(c,-1,1))
        brake=c[np.maximum(np.arange(v)-1,0)]
        # Account for comparison operator E plus rounding in the cost and cap subtraction.
        nxt=.02501*xy+(1-a-b)*c+b*turn+a*brake+1.e-5
        cost[k+1]=nxt
    assert np.all(cost>=0) and cost.max()<4
    return cost


def validate(cpu,plane):
    check_plane(cpu,plane)
    assert all(np.abs(np.diff(plane.astype(float),axis=i)).max()<=.02501 for i in (0,1))
    assert plane.flags.c_contiguous and plane.dtype==np.float32


def source(variant):
    # old carries a private read-only cost table, never an old field.
    text=vector_source(SOURCE.read_text(),True)
    def sub(a,b):
        nonlocal text
        assert text.count(a)==1,a
        text=text.replace(a,b)
    sub('const Box w=box[0];','''if (!old) return 9;
    const float *loss=old;
    old=nullptr;
    const Box w=box[0];''')
    sub('const float *s=adj[k];','''const float *s=adj[k];
                    const float cost=loss[k*nt*nv+j];''')
    if variant in ('halo','floor','all'):
        sub('const float xx=HX[y]-ex;', '''const float xx=ex>0.f?vmax32(HX[y]-ex,P[y+(cx<0?-g->ny:g->ny)]-cost):HX[y];''')
        sub('const float yy=HY[y]-(y==edge?ey:0.f);','''const float yy=y==edge && ey>0.f?vmax32(HY[y]-ey,P[y+oy]-cost):HY[y];''')
        if variant=='all':
            sub('const float tt=vmax32(L[y]-el,R[y]-er);','''const float tt=vmax32(vmax32(L[y]-el,R[y]-er),
                         P[y]-std::min(loss[k*nt*nv+v*nt+(t?t-1:nt-1)],loss[k*nt*nv+v*nt+(t+1<nt?t+1:0)]));''')
            sub('const float vv=vmax32(D[y]-ed,U[y]-eu);','''const float vv=vmax32(vmax32(D[y]-ed,U[y]-eu),
                         P[y]-std::min(loss[k*nt*nv+(v?j-nt:j)],loss[k*nt*nv+(v+1<nv?j+nt:j)]));''')
    if variant in ('floor','all','plain'):
        sub('O[y]=vmin32(P[y], z - 0x1p-19f*M);','O[y]=vmax32(loss[257*nt*nv],vmin32(P[y], z - 0x1p-19f*M));')
    return text


def compile_lower(out,variant):
    if variant not in ('halo','floor','plain','all'):
        raise ValueError('unsupported variant')
    src=out/(variant+'.cpp')
    src.write_text(source(variant))
    lib=src.with_suffix('.so')
    subprocess.run(['g++',*FLAGS,'-fopt-info-vec-optimized='+str(src.with_suffix('.log')),
                    str(src),'-o',str(lib)],check=True)
    return lib


def costs(table,plane):
    return np.append(table,np.float32(float(plane.min())-.002))


def lower_box(cpu,x,ids,span,pad=2,angle=2,speed=1):
    b=boxes(cpu,x,ids,(pad,angle,speed))
    if span<K:
        b[:K-span]=b[K-span]
        check_boxes(b,cpu.op.shape,ids)
    return b


def run(ref,out,arms,count,only160=False):
    libs=build_simd(out)
    builds={a:compile_lower(out,a) for a in {arm[0] for arm in arms} if a!='base'}
    for name,g,op,dyn,plane,queries in groups():
        low,high=[Cpu(lib,g,op,dyn) for lib in libs]
        validate(low,plane)
        table=braking(low)
        loss=costs(table,plane)
        solvers={'base':low,**{a:Cpu(lib,g,op,dyn) for a,lib in builds.items()}}
        with np.load(ref/(name+'.npz')) as f:
            union,whole=f['ids'],f['whole']
        for j,(key,x,ids,w,a) in enumerate(queries[:count]):
            pos=np.searchsorted(union,ids)
            assert np.array_equal(union[pos],ids)
            truth=whole[pos].astype(float)
            h=w@truth
            actual=h[1:]-.025-.8*(h[0]-.025)
            assert actual[a]>=0.
            extra=[]
            for n in ([] if only160 else [192,224,256]):
                z=high.boxes(x,ids,n,0,0)
                check_boxes(z,op.shape,ids)
                extra.append(high.solve(plane,None,None,z,ids,12)[0].astype(float))
                assert (extra[-1]>=truth).all()
            box=high.boxes(x,ids,160,0,0)
            check_boxes(box,op.shape,ids)
            top=high.solve(plane,None,None,box,ids,12)[0].astype(float)
            ix,iy,iv,it=np.unravel_index(ids,op.shape)
            raw=np.maximum(plane[ix,iy]-table[K,iv,it],loss[-1]).astype(float)
            assert (raw<=truth).all()
            for arm in arms[j%len(arms):]+arms[:j%len(arms)]:
                mode,*opts=arm
                cpu=solvers[mode]
                tic=perf_counter()
                b=lower_box(cpu,x,ids,*opts)
                lo=cpu.solve(plane,None if mode=='base' else loss,None,b,ids,12)[0].astype(float)
                ms=(perf_counter()-tic)*1e3
                left,right=slack(lo,top,w)
                assert np.all((lo<=truth)&(truth<=top)) and np.all((left<=actual)&(actual<=right))
                passed=[int(slack(lo,h,w)[0].max()>=0.) for h in extra]
                more={'upper'+str(n):v for n,v in zip((192,224,256),passed)}
                yield dict(**more,group=key[0],case=name,row=key[2],arm='_'.join(map(str,arm)),
                           any_pass=int(left.max()>=0.),nominal=int(left[0]>=0.),gap=1.6*(w[0]@(truth-lo)),
                           raw_gap=1.6*(w[0]@(truth-raw)),raw_pass=int(slack(raw,top,w)[0].max()>=0.),
                           lower_ms=ms,nodes=sweeps_cost(b),best=left.max(),positive=int((w[1:]@lo).max()>1e-10))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--ref',type=Path,default=Path('outputs/a14-any-MYxjJmfB/ref'))
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--arms',nargs='+',default=['base_112','plain_112','halo_112','floor_112','all_112'])
    ap.add_argument('--count',type=int)
    ap.add_argument('--only160',action='store_true')
    args=ap.parse_args()
    arms=[(s.split('_')[0],*map(int,s.split('_')[1:])) for s in args.arms]
    args.out.mkdir(exist_ok=False)
    with (args.out/'results.csv').open('x') as fp:
        writer=None
        for row in run(args.ref,args.out,arms,args.count,args.only160):
            if writer is None:
                writer=csv.DictWriter(fp,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
            fp.flush()
