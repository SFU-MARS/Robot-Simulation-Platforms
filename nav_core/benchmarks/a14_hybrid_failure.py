"""Intervene at the last changed map before an infeasible fixed-clock action."""
import argparse
from contextlib import ExitStack
from dataclasses import fields
import json
from pathlib import Path

import numpy as np

from benchmarks.a14_delta import FaceDelta
from benchmarks.a14_online import (Fields, ParallelMotion, cases, controller, make_nominal,
                                   scene_inputs, sha, write_json)
from benchmarks.a14_policy import prepare, select


def diagnose(path,case,lib):
    data=json.loads(path.read_text())
    s=data['summary']
    row=data['rows'][-1]
    assert row['status']=='infeasible'
    g,op,p,v0,_=scene_inputs(case)
    sensor=ParallelMotion(g,p,case,'a14_online')
    planner=make_nominal(p,'pursuit')
    delta=FaceDelta()
    final=max(j['scan'] for j in [data['bootstrap'],*data['jobs']] if j['changed'])
    result=dict(source=sha(path),case=s['case'],tick=row['ms'],scan=final,tests={})
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        shared=Fields(stack,lib,g,op,v0)
        j=0
        for i in range(final+1):
            sensor.captures[i]=np.asarray(data['captures'][str(i)])
            snap=sensor.observe(i,0.)
            job=data['jobs'][i-1] if i else data['bootstrap']
            assert job['key']==snap.key
            if not job['changed']:
                continue
            faces=gate.scene(np.asarray(snap.state),sensor.occ).faces
            new,info=delta.select(faces)
            if s['start']=='H':
                assert job['added']==info['added']
            if i==final:
                break
            shared.advance(snap.plane,j,1-j,new if s['start']=='H' or not i else None,
                           s['start'],s['k'],not i)
            j=1-j
        assert row['key']==snap.key
        result.update(info)
        x=np.asarray(row['state'])
        nominal=np.atleast_1d(planner.control(x,np.asarray(case['goal'])))
        q=prepare(gate,g,dict(state=x,nominal=nominal))
        for a in ('H','P','E'):
            chosen=new if a=='H' or (a=='P' and not final) else None
            for k in sorted({0,32,64,128,s['k'],int(np.ceil(10/(op.dt*p.units.time)))}):
                shared.advance(snap.plane,j,1-j,chosen,a,k,not final)
                d=shared.pair[1-j]
                h=q['w']@d.nodes(q['indices']).astype(float)
                z=select('MF',h,p.units.length)
                if a==s['start'] and k==s['k']:
                    assert abs(z['h']-row['h'])<1e-12 and z['index']==-1
                result['tests'][a+str(k)]=dict(best=float(h[1:].max()),**z)
        # Isolate each insertion and repeat leaving it out. The incoming H history is fixed.
        result['faces']=[]
        for f in range(len(new)):
            item=dict(id=f,center=new.center[f].tolist(),length=float(new.length[f]),beta=float(new.beta[f]))
            for label,mask in [('alone',np.arange(len(new))==f),('without',np.arange(len(new))!=f)]:
                subset=type(new)(**{attr.name:getattr(new,attr.name)[mask] for attr in fields(new)})
                shared.advance(snap.plane,j,1-j,subset,'H',s['k'],not final)
                h=q['w']@shared.pair[1-j].nodes(q['indices']).astype(float)
                item[label]=dict(best=float(h[1:].max()),**select('MF',h,p.units.length))
            result['faces'].append(item)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('src','archive'):
        parser.add_argument('--'+key,type=Path,required=True)
    args=parser.parse_args()
    scenes=cases(args.archive/'novel.json')
    out=args.src/'failure.json'
    if out.exists():
        raise FileExistsError(out)
    results={}
    for path in sorted((args.src/'online').glob('*_MF_*.json')):
        s=json.loads(path.read_text())['summary']
        if s['outcome']=='infeasible':
            r=diagnose(path,scenes[s['case']],args.src/'hybrid.so')
            results[path.stem]=r
            print(path.stem,{a:(round(v['best'],5),v['index']) for a,v in r['tests'].items()})
    write_json(out,results)
