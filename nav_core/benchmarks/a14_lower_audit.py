"""Full-grid reference checks of held clock states. No reference enters live decisions."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from benchmarks.a14_braking import K,Cpu,validate,lower_box,braking,compile_lower,build_simd,check_boxes,costs,slack
from benchmarks.a14_live_audit import CPU,pick,replay,prepare,controller,scene_inputs
from benchmarks.a14_query_point import table
from benchmarks.a14_live import choose,lazy_upper


def verify(src,out):
    suite=json.loads((src/'maps.json').read_text())
    cases={row['scene']['id']:row['scene'] for row in suite}
    _,upper=build_simd(out)
    lower=compile_lower(out,'halo')
    ref=None
    for f in sorted((src/'run').glob('*.json')):
        run=json.loads(f.read_text())
        if run['mode']=='bare' or not run['rows']:
            continue
        case=cases[run['case']]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        dyn=v0.dynamics_params
        low,high,full=[Cpu(lib,g,op,dyn) for lib in [lower,upper,CPU]]
        if ref is None:
            ref=op
            point=table(op,p,dyn,40,K,upper)
        assert all(np.array_equal(getattr(ref,k),getattr(op,k)) for k in
                   ('cx','cy','dt','bt','bv','dx','dy','theta','speeds'))
        with controller(p) as gate:
            for r,plane in replay(run,case,g,p):
                if r['ms']!=run['rows'][-1]['ms']:
                    continue
                validate(low,plane)
                q=prepare(gate,g,r)
                ids,w,x=q['indices'].astype('i'),q['w'],q['states'][0]
                box=lower_box(low,x,ids,64,7,4,2)
                lo=low.solve(plane,costs(braking(low),plane),None,box,ids,12)[0].astype(float)
                hi=plane.ravel()[ids//np.prod(op.shape[2:])].astype(float)
                if r['early']!='ell':
                    hi=lazy_upper(plane,ids,*point)[0]
                n=r['layers']
                if n:
                    b=high.boxes(x,ids,n,0,0)
                    check_boxes(b,op.shape,ids)
                    hi=np.minimum(hi,high.solve(plane,None,None,b,ids,12)[0])
                live=choose(lo,hi,w)
                assert abs(live['best_lower']-r['best_lower'])<1.e-10
                assert r['kind']==live['kind'] and (r['retied'] or r['idx']==live['idx'])
                truth=full.solve(plane,None,None,full.boxes(None,ids,K,0,0,full=True),ids,12)[0].astype(float)
                h=w@truth
                a=pick(h,.025)
                actual=h[1:]-.025-.8*(h[0]-.025)
                lb,ub=slack(lo,hi,w)
                assert np.all((lo<=truth)&(truth<=hi)) and np.all((lb<=actual)&(actual<=ub))
                assert r['exact'] is None or r['exact']==a
                if r['kind']=='rule':
                    assert actual[r['idx']]>=0.
                if r['kind']=='positive':
                    assert h[r['idx']+1]>0
                yield dict(case=case['id'],mode=run['mode'],ms=r['ms'],outcome=run['outcome'],
                           kind=r['kind'],idx=r['idx'],full=a,best_slack=actual.max()*1.6,
                           best_next=h[1:].max()*1.6,selected_slack=actual[r['idx']]*1.6 if r['idx']>=0 else None)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    a.out.mkdir(exist_ok=False)
    with (a.out/'endpoints.csv').open('x') as fp:
        writer=None
        for row in verify(a.src,a.out):
            if writer is None:
                writer=csv.DictWriter(fp,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
            fp.flush()
