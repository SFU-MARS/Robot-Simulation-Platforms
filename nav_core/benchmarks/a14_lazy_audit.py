"""Paired cost and equivalence check on every point-arm request needing an upper bound."""
import argparse
import csv
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_live_audit import (build_simd, controller, lookup, prepare, replay, scene_inputs,
                                       table, verified_centers, K)
from benchmarks.a14_lazy import lazy_upper


def compare(src,out):
    cases={v['scene']['id']:v['scene'] for v in json.loads((src/'maps.json').read_text())}
    lib=build_simd(out)[1]
    ref=None
    for path in sorted((src/'held').glob('*_point.json')):
        run=json.loads(path.read_text())
        if not run['rows']:
            continue
        case=cases[run['case']]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        if ref is None:
            ref=op
            cap,u=table(op,p,v0.dynamics_params,40,K,lib)
            test=np.zeros(op.shape[:2],dtype='f')
            ids=np.array([0],dtype='i')
            lookup(test,ids,u,verified_centers(test,cap))
            lazy_upper(test,ids,cap,u)
        assert all(np.array_equal(getattr(ref,k),getattr(op,k)) for k in
                   ('cx','cy','dt','bt','bv','dx','dy','theta','speeds'))
        prior=None
        with controller(p) as gate:
            for j,(r,plane) in enumerate(replay(run,case,g,p)):
                if r['early']=='ell':
                    continue
                ids=prepare(gate,g,r)['indices'].astype('i')
                new=prior is None or not np.array_equal(prior,plane)
                if new:
                    prior=plane
                for mode in (j%2,1-j%2):
                    start=perf_counter()
                    if mode:
                        b,n=lazy_upper(plane,ids,cap,u)
                        lazy_ms=(perf_counter()-start)*1000
                    else:
                        if new:
                            centers=verified_centers(plane,cap)
                        a=lookup(plane,ids,u,centers)
                        eager_ms=(perf_counter()-start)*1000
                np.testing.assert_array_equal(a,b)
                yield dict(case=run['case'],ms=r['ms'],nodes=len(ids),new=int(new),
                           eligible=len(centers),checked=n,eager_ms=eager_ms,lazy_ms=lazy_ms,
                           early=int(r['early']=='point'))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False)
    with (args.out/'lazy.csv').open('x') as f:
        writer=None
        for row in compare(args.src,args.out):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
