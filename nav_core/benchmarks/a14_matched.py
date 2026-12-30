"""Frozen inputs from completed fixed-clock E/MF trials. No state integration or feedback."""
import argparse
from contextlib import ExitStack
from pathlib import Path
import json
import math

import numpy as np

from benchmarks.a14_online import (Fields, ParallelMotion, cases, controller, make_nominal,
                                   scene_inputs, sha, write_json)
from benchmarks.a14_policy import decide


def evaluate(log,case,lib):
    trial=json.loads(log.read_text())
    s=trial['summary']
    assert s['rule']=='MF' and s['start']=='E'
    g,op,p,v0,_=scene_inputs(case)
    assert s['k']==math.ceil(10/(op.dt*p.units.time))
    planner=make_nominal(p,'pursuit')
    goal=np.array(case['goal'])
    sensor=ParallelMotion(g,p,case,'a14_online')
    groups={}
    for r in trial['rows']:
        groups.setdefault(r['scan'],[]).append(r)
    picks=[0]+[j['scan'] for j in trial['jobs'] if j['changed'] and j['scan'] in groups]
    samples={picks[0],picks[len(picks)//2],picks[-1]}
    arms=['E10','E128','U128','US128','P128','PL128']
    values={a:dict(different=0,failed_C=0,lost=0,miss=0,extra=0,max_error=0.,max_delta=0.) for a in arms}
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        shared=Fields(stack,lib,g,op,v0)
        prev=Fields(stack,lib,g,op,v0)
        sparse=Fields(stack,lib,g,op,v0)
        j=0
        field_checks=0
        last=None
        for i in range(max(groups)+1):
            sensor.captures[i]=np.array(trial['captures'][str(i)])
            snap=sensor.observe(i,0.)
            requests=groups.get(i,[])
            if not requests:
                continue
            assert all(snap.key==r['key'] for r in requests)
            xs=[np.asarray(r['state']) for r in requests]
            nom=[np.atleast_1d(planner.control(x,goal)) for x in xs]
            changed=snap.key!=last
            if changed:
                faces=gate.scene(np.array(snap.state),sensor.occ).faces
                prev.advance(snap.plane,j,1-j,faces if last is None else None,'P',128,last is None)
                sparse.advance(snap.plane,j,1-j,faces if last is None else None,'PL',128,last is None)
                j=1-j
                # Compare every published field, including the fixed XY edges.
                np.testing.assert_array_equal(prev.pair[j].field(),sparse.pair[j].field())
                field_checks+=1
                last=snap.key
            ref=None
            for a in arms:
                if a in ('P128','PL128'):
                    d=(prev if a=='P128' else sparse).pair[j]
                else:
                    init='E' if a.startswith('E') else a[:-3]
                    k=s['k'] if a=='E10' else 128
                    shared.advance(snap.plane,1,0,None if init=='E' else faces,init,k,True)
                    d=shared.pair[0]
                out=values[a]
                for r,x,n in zip(requests,xs,nom):
                    _,z=decide('MF',gate,g,d,x,n)
                    out['different']+=int(z['index']!=r['index'])
                    out['failed_C']+=int(z['slack'] is not None and z['slack']<0)
                    out['lost']+=int(z['index']<0<=r['index'])
                    if a=='E10':
                        assert z['index']==r['index'] and abs(z['h']-r['h'])<1e-12
                if i in samples:
                    field=d.field()
                    if a=='E10':
                        ref=field
                    out['miss']+=int(((ref<0)&(field>=0)).sum())
                    out['extra']+=int(((ref>=0)&(field<0)).sum())
                    out['max_error']=max(out['max_error'],float(abs(ref-field).max()))
                    ell=np.broadcast_to(snap.plane[:,:,None,None],field.shape)
                    # Diagnostic in FP64, outside all timed runs. Never change the resident field.
                    delta=float(abs(op.step_numpy(field.astype(float),ell)-field).max())
                    out['max_delta']=max(out['max_delta'],delta)
    assert values['P128']==values['PL128']
    return dict(case=s['case'],source=sha(log),queries=len(trial['rows']),checked_fields=field_checks,
                sign_sample_scans=sorted(samples),arms=values)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    args=ap.parse_args()
    folder=args.src/'matched'
    folder.mkdir(exist_ok=False)
    scene=cases(args.src/'novel.json')
    # Use complete trajectories from the filter experiment, even if a timing repeat missed a deadline.
    for name in ('qbot_forward_A04','qbot_forward_S2029_01'):
        log=args.src/'rules'/(name+'_MF_E_370_40_0.json')
        data=evaluate(log,scene[name],args.src/'local.so')
        write_json(folder/(name+'.json'),data)
        print(name,data['queries'],data['checked_fields'],{k:r['different'] for k,r in data['arms'].items()})
