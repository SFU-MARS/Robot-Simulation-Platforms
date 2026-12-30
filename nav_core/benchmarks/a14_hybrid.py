"""Matched decisions on fixed-clock logs. No dynamics integration or command feedback."""
import argparse
from collections import defaultdict
from contextlib import ExitStack
import json
from pathlib import Path

import numpy as np

from benchmarks.a14_delta import FaceDelta
from benchmarks.a14_online import (Fields, ParallelMotion, cases, controller, make_nominal,
                                   scene_inputs, sha, write_json)
from benchmarks.a14_policy import prepare, select

BUDGETS=(0,8,16,32,64,128,256,370)
ARMS=('E','U','P','H','HA')


def evaluate(case,log,lib):
    data=json.loads(log.read_text())
    s=data['summary']
    assert (s['start'],s['rule'],s['outcome'])==('E','MF','reach')
    assert case['id']==s['case']
    g,op,p,v0,_=scene_inputs(case)
    planner=make_nominal(p,'pursuit')
    goal=np.asarray(case['goal'])
    sensor=ParallelMotion(g,p,case,'a14_online')
    queries=defaultdict(list)
    for row in data['rows']:
        queries[row['scan']].append(row)
    records=[]
    updates=[]
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        ref=Fields(stack,lib,g,op,v0)
        # A sweep budget defines a distinct field history for every previous-based start.
        fields={(a,k):Fields(stack,lib,g,op,v0,table=ref.table) for a in ARMS for k in BUDGETS}
        delta=FaceDelta()
        last=None
        j=0
        for i in range(max(queries)+1):
            sensor.captures[i]=np.asarray(data['captures'][str(i)])
            snap=sensor.observe(i,0.)
            assert queries[i] and all(r['key']==snap.key for r in queries[i])
            if snap.key!=last:
                all_faces=gate.scene(np.array(snap.state),sensor.occ).faces
                new,info=delta.select(all_faces)
                events=[ev.kind for ev in gate.events]
                updates.append(dict(scan=i,events=events,key=snap.key,**info))
                ref.advance(snap.plane,j,1-j,None,'E',s['k'],last is None)
                for (a,k),field in fields.items():
                    faces={'E':None,'U':all_faces,'H':new,'HA':all_faces,
                           'P':all_faces if last is None else None}[a]
                    field.advance(snap.plane,j,1-j,faces,a,k,last is None)
                j=1-j
                last=snap.key
            for row in queries[i]:
                x=np.asarray(row['state'])
                q=prepare(gate,g,dict(state=x,nominal=np.atleast_1d(planner.control(x,goal))))
                def values(field):
                    return q['w']@field.pair[j].nodes(q['indices']).astype(float)
                h=values(ref)
                assert abs(h[0]-row['h'])<1e-12
                idx=select('MF',h,p.units.length)['index']
                assert idx==row['index']>=0
                picks={}
                for (a,k),field in fields.items():
                    trial=values(field)
                    u=select('MF',trial,p.units.length)['index']
                    if a=='E' and k==s['k']:
                        np.testing.assert_array_equal(trial,h)
                    picks[a+str(k)]=u
                records.append(dict(scan=i,ms=row['ms'],ref=idx,picks=picks,
                                    nonpositive=np.flatnonzero(h[1:]<=0).tolist(),
                                    fails_c=np.flatnonzero(h[1:]<.8*h[0]).tolist()))
    return dict(case=case['id'],reference_k=s['k'],source=sha(log),updates=updates,rows=records)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--archive',type=Path,required=True)
    args=ap.parse_args()
    scenes=cases(args.archive/'novel.json')
    dest=args.src/'matched'
    dest.mkdir(exist_ok=False)
    for name in ('qbot_forward_S2029_01','qbot_forward_A04','burger_S2029_01','qbot_forward_A15'):
        log,=(args.archive/'rules').glob(name+'_MF_E_*_40_0.json')
        data=evaluate(scenes[name],log,args.src/'hybrid.so')
        write_json(dest/(name+'.json'),data)
        print(name,len(data['updates']),len(data['rows']),
              {a:[sum(r['picks'][a+str(k)]!=r['ref'] for r in data['rows']) for k in BUDGETS]
               for a in ARMS},flush=True)
