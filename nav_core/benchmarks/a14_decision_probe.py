"""Re-evaluate a recorded fixed-clock decision on one immutable map. No simulator."""
from argparse import ArgumentParser
from contextlib import ExitStack
import json
from math import ceil
from pathlib import Path

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a14_budget import (ParallelMotion, Resident, controller, obs, scene_inputs, sha,
                                   stationary, write_json)
from benchmarks.a14_sweep import prepare


def stats(q,d,units):
    h = q['w']@d.nodes(q['indices']).astype(float)
    slack = h[1:]-.8*h[0]
    assert np.isfinite(h).all()
    best = float(h[1:].max())
    return dict(current=float(h[0]),best=best,max_slack=float(slack.max()),n=len(slack),
                passes=int((slack>=0).sum()),positive=int((h[1:]>0).sum()),
                margin_passes=int((slack>=.2*.04/units.length).sum()),
                fallback=int(h[1:].argmax()) if best>0 else None)


def probe(path,lib):
    run = json.loads(path.read_text())
    s = run['summary']
    assert s['clock'] and s['arm']=='ell_T10' and s['outcome']=='infeasible'
    case = next(c for c in obs.load()['cases'] if c['id']==s['case'])
    g,op,p,_,_ = scene_inputs(case)
    sensor = ParallelMotion(g,p,case,'a14_cases')
    planner = make_nominal(p,'pursuit')
    row = run['rows'][-1]
    assert row['status']=='infeasible'
    for i in range(row['scan']+1):
        sensor.captures[i] = np.array(run['captures'][str(i)])
        snap = sensor.observe(i,0.)
    assert snap.key==row['key']
    x = np.array(row['state'])
    nominal = np.atleast_1d(planner.control(x,np.array(case['goal'])))
    world = obs.scene(case)['w']
    true_plane = (world.distance(sensor.xy.reshape(-1,2)).reshape(op.shape[:2])-p.footprint_radius)/p.units.length
    result = dict(source=sha(path),case=s['case'],tick=row,tests={})
    with ExitStack() as stack:
        gate = stack.enter_context(controller(p))
        q = prepare(gate,g,dict(state=row['state'],nominal=nominal.tolist()))
        for bits in (32,64):
            d = Resident(lib,op,bits)
            stack.callback(d.close)
            for source,plane in [('observed',snap.plane),('oracle',true_plane)]:
                d.seed(plane)
                k = 0
                for T in (5,10,12,14,20):
                    n = ceil(T/(op.dt*p.units.time))
                    d.run(n-k,3)
                    k = n
                    m = stats(q,d,p.units)
                    if bits==32 and source=='observed' and T==10:
                        assert abs(m['current']-row['h'])<1e-12 and not m['passes']
                    result['tests'][f'{source}_{bits}_{T}'] = m
                if bits==64 and source=='observed':
                    stop = stationary(d,plane,1e-12)
                    result['stationary'] = stop
                    if stop['resolved']:
                        result['tests']['observed_64_reference'] = stats(q,d,p.units)
    return result


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('path','lib','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    args = ap.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    write_json(args.out,probe(args.path,args.lib))
