"""Interrogate only the three failed MF decisions on immutable archived inputs."""
import argparse
from contextlib import ExitStack
import json
from math import ceil
from pathlib import Path

import numpy as np

from benchmarks.a14_budget import (ParallelMotion, Resident, controller, obs, scene_inputs, sha,
                                   write_json)
from benchmarks.a14_decision_probe import make_nominal, prepare, stats


def inspect(path,case,lib):
    run=json.loads(path.read_text())
    s=run['summary']
    assert s['case']==case['id'] and s['clock'] and s['arm']=='ell_T10M40'
    g,op,p,_,_=scene_inputs(case)
    assert list(op.shape)==s['grid']
    sensor=ParallelMotion(g,p,case,'a14_cases')
    row=run['rows'][-1]
    assert row['status']=='infeasible'
    for i in range(row['scan']+1):
        sensor.captures[i]=np.array(run['captures'][str(i)])
        snap=sensor.observe(i,0.)
    assert row['key']==snap.key
    x=np.array(row['state'])
    nominal=make_nominal(p,'pursuit').control(x,np.array(case['goal']))
    world=obs.scene(case)['w']
    exact=(world.distance(sensor.xy.reshape(-1,2)).reshape(op.shape[:2])-p.footprint_radius)/p.units.length
    result=dict(source=sha(path),tick=row,tests={})
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        q=prepare(gate,g,dict(state=x,nominal=np.atleast_1d(nominal)))
        for bits in (32,64):
            d=Resident(lib,op,bits)
            stack.callback(d.close)
            for source,plane in [('observed',snap.plane),('oracle',exact)]:
                d.seed(plane)
                k=0
                for t in ((5,10,14) if bits==32 else (10,)):
                    n=ceil(t/(op.dt*p.units.time))
                    d.run(n-k,3)
                    k=n
                    m=stats(q,d,p.units)
                    if bits==32 and source=='observed' and t==10:
                        assert abs(m['current']-row['h'])<1e-12
                        assert m['margin_passes']==m['positive']==0
                    result['tests'][f'{source}_{bits}_{t}']=m
    return result


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--archive',type=Path,default=Path('outputs/a14-heldout'))
    args=ap.parse_args()
    dest=args.src/'probe.json'
    if dest.exists():
        raise FileExistsError(dest)
    scenes=json.loads((args.archive/'scenes.json').read_text())['cases']
    records={}
    for case in scenes:
        name=case['id']
        path=args.archive/'clock'/(name+'_ell_T10M40.json')
        if json.loads(path.read_text())['summary']['outcome']=='infeasible':
            records[name]=inspect(path,case,args.src/'local.so')
            print(name,{k:m['positive'] for k,m in records[name]['tests'].items()})
    assert len(records)==3
    write_json(dest,records)
