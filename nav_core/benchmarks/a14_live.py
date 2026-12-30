"""A1.4 CPU-only feedback with a fixed full-grid K target. Simulation only."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_any import ARMS, K, Cpu, boxes, certify, check_plane, build_simd
from benchmarks.a14_any_point import verified_centers, lookup
from benchmarks.a14_any_short import budget_layers
from benchmarks.a14_p0_local import GUARD64, check_boxes
from benchmarks.a14_query_point import table
from benchmarks.a14_query_clock import SCENES, drive, controller, prepare, scene_inputs
from benchmarks.a14_refine import slack
from benchmarks.a14_lazy import lazy_upper


def choose(lo,hi,w):
    exact,any_pass,left,right=certify(lo,hi,w)
    lower=w[1:]@lo-GUARD64
    if any_pass is not None:
        a=any_pass
        kind='rule'
    elif lower.max()>0:
        a=int(np.argmax(lower))
        kind='positive'
    else:
        a=-1
        kind='infeasible' if exact==-1 else 'unresolved'
    return dict(idx=a,kind=kind,exact=exact,slack=float(left[a]) if a>=0 else None,
                next_lower=float(lower[a]) if a>=0 else None,
                best_lower=float(left.max()),best_upper=float(right.max()))


class Live:
    def __init__(self,libs,g,op,dyn,point,mode,span=112):
        self.span=span
        self.low,self.high=[Cpu(lib,g,op,dyn) for lib in libs]
        self.mode=mode
        self.point=point
        self.saved=None

    def lower(self,plane,model,ids):
        b=boxes(self.low,model,ids,ARMS['angle_speed'][0])
        if self.span<K:
            b[:K-self.span]=b[K-self.span]
            check_boxes(b,self.low.op.shape,ids)
        return self.low.solve(plane,None,None,b,ids,12)[0].astype(float)

    def __call__(self,gate,plane,x,nominal,units):
        assert units.length==1.6
        start=perf_counter()
        def elapsed():
            return 1000*(perf_counter()-start)
        q=prepare(gate,self.low.g,dict(state=x.tolist(),nominal=np.atleast_1d(nominal).tolist()))
        ids,w=q['indices'].astype('i'),q['w']
        assert np.all(w>=0) and len(w)<=61 and np.count_nonzero(w,axis=1).max()<=16
        model=q['states'][0]
        if self.saved is None or not np.array_equal(plane,self.saved):
            check_plane(self.low,plane)
            self.centers=None
            self.saved=plane.copy()
        lo=self.lower(plane,model,ids)
        low_ms=elapsed()
        hi=plane.ravel()[ids//np.prod(self.low.op.shape[2:])].astype(float)
        early='ell' if slack(lo,hi,w)[0][0]>=0 else ''
        count=0
        if not early and self.mode in ('point','lazy'):
            cap,u=self.point
            if self.mode=='lazy':
                hi,count=lazy_upper(plane,ids,cap,u)
            else:
                if self.centers is None:
                    self.centers=verified_centers(plane,cap)
                count=len(self.centers)
                hi=lookup(plane,ids,u,self.centers)
            if slack(lo,hi,w)[0][0]>=0:
                early='point'
        point_ms=elapsed()-low_ms
        n=0
        if not early:
            n=min(160,budget_layers(elapsed()))
            box=self.high.boxes(model,ids,n,0,0)
            check_boxes(box,self.high.op.shape,ids)
            upper=self.high.solve(plane,None,None,box,ids,12)[0].astype(float)
            hi=np.minimum(hi,upper)
        row=choose(lo,hi,w)
        a=row['idx']
        self.last=(ids,w,lo,hi)
        return dict(**row,cmd=q['actions'][a].tolist() if a>=0 else None,
                    low_ms=low_ms,point_ms=point_ms,early=early,centers=count,layers=n,
                    nominal=np.atleast_1d(nominal).tolist(),local_ms=elapsed())


def scenarios(pilot=False):
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases'] if c['robot']=='qbot_forward'}
    for kind in ('C','S'):
        paths=Path('outputs/a14-popup/events').glob('qbot_forward_'+kind+'*.json')
        events=[json.loads(f.read_text()) for f in paths]
        ev=sorted((r for r in events if r and 'scan' in r),key=lambda r:(r['scan'],r['case']))
        for event in (ev[:1] if pilot else ev[3:5]):
            yield cases[event['case']],event
    for name,c in cases.items():
        if c['world'] in (('wall',) if pilot else ('corridor','convex')):
            yield c,dict(box=0,scan=0,case=name)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--phase',type=int,default=14)
    ap.add_argument('--after',type=int,default=10)
    ap.add_argument('--pilot',action='store_true')
    ap.add_argument('--modes',choices=['ell','point','lazy'],nargs='+',default=['ell','point'])
    ap.add_argument('--span',type=int,default=112)
    ap.add_argument('--maps',type=Path)
    args=ap.parse_args()
    if not 1<=args.span<=K:
        ap.error('invalid lower span')
    args.out.mkdir(exist_ok=False)
    libs=build_simd(args.out)
    ref=None
    suite=scenarios(args.pilot) if args.maps is None else [
        (v['scene'],v['event']) for v in json.loads(args.maps.read_text())]
    for j,(c,event) in enumerate(suite):
        g,op,p,v0,_=scene_inputs(c,(2,1,1))
        dyn=v0.dynamics_params
        if ref is None:
            ref=op
            point=table(op,p,dyn,40,K,libs[1])
            plane=np.zeros(op.shape[:2],dtype='f')
            plane.flags.writeable=False
            lookup(plane,np.zeros(1,dtype='i'),point[1],verified_centers(plane,point[0]))
            lazy_upper(plane,np.zeros(1,dtype='i'),*point)
        assert all(np.array_equal(getattr(ref,k),getattr(op,k)) for k in
                   ('cx','cy','dt','bt','bv','dx','dy','theta','speeds'))
        with controller(p) as gate:
            for mode in np.roll(args.modes,j+j//4):
                live=Live(libs,g,op,dyn,point,mode,args.span)
                result=drive(live.low,gate,p,c,event,K,False,args.phase,args.after,limit=.45,live=live)
                result['span']=args.span
                result['mode']=str(mode)
                f=args.out/(c['id']+'_'+mode+'.json')
                with f.open('x') as fp:
                    json.dump(result,fp,allow_nan=False)
                rows=result['rows']
                print(f.stem,result['outcome'],len(rows),sum(r['early']=='point' for r in rows),
                      rows[-1]['response_ms'] if rows else None,max(v['ready_ms'] or 0 for v in result['jobs']),flush=True)


if __name__=='__main__':
    main()
