"""Offline same-state ablation and selected full CPU audits of A1.4 live records."""
import argparse
import csv
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_live import (choose, table, verified_centers, lookup, K, slack, Cpu, boxes, ARMS,
                                check_boxes, check_plane, build_simd, controller, prepare, scene_inputs)
from benchmarks.a14_query_starts import CPU, pick, obs
from benchmarks.a14_query_clock import Sensor, Body, motion
from benchmarks.a14_control_path import RowMinimum


def replay(run,case,g,p):
    sensor=Sensor(g,p,case,run['event'])
    sensor.cache=RowMinimum()
    b=Body(p,obs.scene(case)['w'],sensor.start.copy(),np.zeros(2))
    rows=iter(run['rows'])
    sensor.captures[0]=b.x.copy()
    snap=sensor.observe(0,0.)
    for ms,tick,i in motion.ol.events(run['stop_ms']//100+1,run['phase']):
        if ms>run['rows'][-1]['ms']:
            break
        b.commit(ms,b.peek(ms))
        if not tick:
            sensor.captures[i]=b.x.copy()
            snap=sensor.observe(i,0.)
            assert run['jobs'][i]['ell_version']==snap.ell_version
            continue
        r=next(rows)
        assert r['ms']==ms
        np.testing.assert_allclose(b.x,r['state'],atol=2.e-12,rtol=0)
        yield r,np.ascontiguousarray(snap.plane,dtype='f')
        if r['idx']>=0:
            b.pending=(ms+r['delay_ms'],np.asarray(r['cmd']))


def audit(src,out):
    libs=build_simd(out)
    cases={v['scene']['id']:v['scene'] for v in json.loads((src/'maps.json').read_text())}
    ref=None
    for path in sorted((src/'held').glob('*.json')):
        run=json.loads(path.read_text())
        if not run['rows']:
            continue
        case=cases[run['case']]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        dyn=v0.dynamics_params
        low,high,full=[Cpu(lib,g,op,dyn) for lib in [*libs,CPU]]
        if ref is None:
            ref=op
            cap,u=table(op,p,dyn,40,K,libs[1])
            lookup(np.zeros(op.shape[:2],dtype='f'),np.zeros(1,dtype='i'),u,
                   verified_centers(np.zeros(op.shape[:2],dtype='f'),cap))
        assert all(np.array_equal(getattr(ref,k),getattr(op,k)) for k in
                   ('cx','cy','dt','bt','bv','dx','dy','theta','speeds'))
        selected={run['rows'][-1]['ms']}
        for predicate in [lambda r:r['early']=='point', lambda r:r['kind']=='positive',
                          lambda r:r['scan']==run['event']['scan'] and r['scan']>0]:
            selected.add(next((r['ms'] for r in run['rows'] if predicate(r)),None))
        prior=None
        with controller(p) as gate:
            for r,plane in replay(run,case,g,p):
                if run['mode']=='ell' and r['ms'] not in selected:
                    continue
                q=prepare(gate,g,r)
                ids,w,x=q['indices'].astype('i'),q['w'],q['states'][0]
                check_plane(low,plane)
                b=boxes(low,x,ids,ARMS['angle_speed'][0])
                b[:K-run['span']]=b[K-run['span']]
                check_boxes(b,op.shape,ids)
                lo=low.solve(plane,None,None,b,ids,12)[0].astype(float)
                ell=plane.ravel()[ids//np.prod(op.shape[2:])].astype(float)
                cheap=slack(lo,ell,w)[0][0]>=0
                base_hi=top=ell
                point_ms=window_ms=0.
                early=False
                if not cheap:
                    tic=perf_counter()
                    if prior is None or not np.array_equal(prior,plane):
                        centers=verified_centers(plane,cap)
                        prior=plane
                    top=lookup(plane,ids,u,centers)
                    early=slack(lo,top,w)[0][0]>=0
                    point_ms=1.e3*(perf_counter()-tic)
                    # If the point table ended the live query, price a 160-step alternative.
                    n=r['layers'] or 160
                    tic=perf_counter()
                    box=high.boxes(x,ids,n,0,0)
                    check_boxes(box,op.shape,ids)
                    base_hi=high.solve(plane,None,None,box,ids,12)[0].astype(float)
                    window_ms=1.e3*(perf_counter()-tic)
                joined=top if early else np.minimum(top,base_hi)
                base=choose(lo,base_hi,w)
                plus=choose(lo,joined,w)
                live=base if run['mode']=='ell' else plus
                assert (r['idx'],r['kind'],r['exact'])==(live['idx'],live['kind'],live['exact'])
                assert abs(live['best_lower']-r['best_lower'])<1.e-10
                result=dict(case=run['case'],mode=run['mode'],ms=r['ms'],kind=r['kind'],
                            base=base['kind'],plus=plus['kind'],ell_exit=int(cheap),point_exit=int(early),
                            base_idx=base['idx'],plus_idx=plus['idx'],point_ms=point_ms,window_ms=window_ms,
                            verified=int(r['ms'] in selected))
                fields=dict(full_idx=None,full_kind=None,best_next=None,max_slack=None,
                            lower_exact=None,upper_exact=None,chosen_pass=None,chosen_first=None)
                if r['ms'] in selected:
                    truth=full.solve(plane,None,None,full.boxes(None,ids,K,0,0,full=True),ids,12)[0].astype(float)
                    h=w@truth
                    a=pick(h,.025)
                    s=h[1:]-.025-.8*(h[0]-.025)
                    for upper,choice in [(base_hi,base),(joined,plus)]:
                        l,t=slack(lo,upper,w)
                        assert np.all((lo<=truth)&(truth<=upper)) and np.all((l<=s)&(s<=t))
                        assert choice['exact'] is None or choice['exact']==a
                        if choice['kind']=='rule':
                            assert s[choice['idx']]>=0
                        if choice['kind']=='positive':
                            assert h[choice['idx']+1]>0
                    current=base_hi if run['mode']=='ell' else joined
                    fields.update(full_idx=a,full_kind='rule' if s.max()>=0 else 'positive' if a>=0 else 'infeasible',
                                  best_next=float(h[1:].max()*1.6),max_slack=float(s.max()*1.6),
                                  lower_exact=int(slack(truth,current,w)[0].max()>=0),
                                  upper_exact=int(slack(lo,truth,w)[0].max()>=0),
                                  chosen_pass=int(r['idx']>=0 and s[r['idx']]>=0),chosen_first=int(a==r['idx']))
                yield dict(result,**fields)
        print(path.stem,flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False)
    with (args.out/'audit.csv').open('x') as f:
        writer=None
        for row in audit(args.src,args.out):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
            f.flush()
