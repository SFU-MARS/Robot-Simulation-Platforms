"""A1.4. Reuse one grid-aligned upper table for the same cold layer K.
No continuous interpolation or oracle geometry in the comparison test.
Known new-box geometry proposes anchors for this offline benchmark only.
"""
import argparse
import csv
import json
from time import perf_counter
from pathlib import Path

import numpy as np

from benchmarks.a14_query_simd import build_simd
from benchmarks.a14_p0_local import check_plane
from benchmarks.a14_query_starts import (CPU, SCENES, ARCHIVE, Cpu, obs, prepare,
                                        controller, make_nominal, scene_inputs)


def table(op,p,dyn,m,K,lib):
    d=np.arange(-m,m+1)
    cap=(np.hypot(d[:,None]*op.dx,d[None,:]*op.dy)-p.footprint_radius/p.units.length).astype('f')
    shape=cap.shape+op.shape[2:]
    local=obs.MonotoneReference(shape,op.dx,op.dy,op.theta,op.speeds,dyn['wMax'],dyn['aMax'],op.cfl)
    assert all(np.array_equal(getattr(local,k),getattr(op,k)) for k in ('cx','cy','dt','bt','bv'))
    cpu=Cpu(lib,None,local,dyn)
    check_plane(cpu,cap)
    ids=np.arange(np.prod(shape),dtype='i')
    b=cpu.boxes(None,ids,K,0,0,full=True)
    u=cpu.solve(cap,None,None,b,ids,8)[0].reshape(shape)
    assert np.isfinite(u).all() and (u<=cap[:,:,None,None]).all()
    return cap,u


def valid(P,cap,centers):
    m=len(cap)//2
    for i,j in centers:
        if m<=i<len(P)-m and m<=j<P.shape[1]-m:
            if (P[i-m:i+m+1,j-m:j+m+1]<=cap).all():
                yield i,j


def place(P,u,ids,anchors):
    m=len(u)//2
    x,y,v,t=np.unravel_index(ids,P.shape+u.shape[2:])
    start=P[x,y]
    high=start.copy()
    for i,j in anchors:
        a,b=x-i+m,y-j+m
        ok=(a>=0)&(a<len(u))&(b>=0)&(b<len(u))
        high[ok]=np.minimum(high[ok],u[a[ok],b[ok],v[ok],t[ok]])
    return start,high


def run(src,out,m):
    hi=build_simd(out)[1]
    cases={r['id']:r for r in json.loads(SCENES.read_text())['cases']}
    with (src/'bounds.csv').open() as f:
        wanted={(r['group'],r['case'],int(r['row'])) for r in csv.DictReader(f) if r['arm']=='only'}
    ref=None
    for name in sorted({key[1] for key in wanted}):
        case=cases[name]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        dyn=v0.dynamics_params
        cpu=Cpu(CPU,g,op,dyn)
        L=p.units.length
        if ref is None:
            cap,u=table(op,p,dyn,m,64,hi)
            ref=op,L,p.footprint_radius
        assert (L,p.footprint_radius)==ref[1:] and ref[0].shape[2:]==op.shape[2:]
        assert all(np.array_equal(getattr(ref[0],k),getattr(op,k)) for k in ('cx','cy','bt','bv','dx','dy','dt'))
        boxes=obs.scene(case)['w'].boxes
        xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
        distances=np.array([b.distance(xy) for b in boxes])
        P=((distances.min(0)-p.footprint_radius)/L).reshape(op.shape[:2]).astype('f')
        check_plane(cpu,P)
        planner=make_nominal(p,'pursuit')
        records=[]
        with controller(p) as gate:
            for group in ('path','sudden'):
                path=ARCHIVE/group/(name+'.json')
                if not path.exists():
                    continue
                for j,r in enumerate(json.loads(path.read_text())['rows']):
                    if (group,name,j) not in wanted:
                        continue
                    z=np.array(r['x'])*np.array([L,L,1.,L/p.units.time])
                    a=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(case['goal']))).tolist()
                    q=prepare(gate,g,dict(state=z.tolist(),nominal=a))
                    records.append((group,j,q['indices'].astype('i'),q['w'][0],r['box']))
        union=np.unique(np.concatenate([r[2] for r in records]))
        full=cpu.solve(P,None,None,cpu.boxes(None,union,64,0,0,full=True),union,8)[0]
        checked={}
        for group,j,ids,w,i in records:
            if i not in checked:
                centers=np.argwhere(distances[i].reshape(P.shape)<=0)
                start=perf_counter()
                ok=list(valid(P,cap,centers))
                checked[i]=len(centers),ok,1e3*(perf_counter()-start)
            count,anchors,check_ms=checked[i]
            start=perf_counter()
            cold,high=place(P,u,ids,anchors)
            query_ms=1e3*(perf_counter()-start)
            truth=full[np.searchsorted(union,ids)]
            gap=(high.astype(float)-truth)*L
            before=(cold.astype(float)-truth)*L
            assert np.isfinite(gap).all() and np.all(gap>=0) and np.all(high<=cold)
            yield dict(group=group,case=name,row=j,box=i,m=m,table_bytes=u.nbytes,proposed=count,
                       accepted=len(anchors),nodes=len(ids),tightened=int((high<cold).sum()),
                       min_gap=gap.min(),gap=w@gap,cold=w@before,check_ms=check_ms,place_ms=query_ms)
            wanted.remove((group,name,j))
    assert not wanted


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--radius',type=int,default=40)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False)
    with (args.out/'point.csv').open('x') as f:
        writer=None
        for row in run(args.src,args.out,args.radius):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
