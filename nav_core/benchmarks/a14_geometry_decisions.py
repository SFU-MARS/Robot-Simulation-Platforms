"""Compare field histories on identical observed states, separately from timed feedback."""
import argparse
from contextlib import ExitStack
from pathlib import Path

import numpy as np

from benchmarks.a14_delta import FaceDelta
from benchmarks.a14_geometry import Discovery, bevel, place
from benchmarks.a14_online import Fields, ParallelMotion, cases, controller, make_nominal, scene_inputs
from benchmarks.a14_online_report import read, sha, write_json
from benchmarks.a14_policy import prepare, select


def compare(case,log,lib,prior=None):
    data=read(log)
    g,op,p,v0,_=scene_inputs(case)
    sensor=ParallelMotion(g,p,case,'a14_online')
    planner=make_nominal(p,'pursuit')
    rule=controller(p)
    goal=np.asarray(case['goal'])
    rows={}
    for r in data['rows']:
        rows.setdefault(r['scan'],[]).append(r)
    archive=read(prior) if prior else None
    if archive:
        assert archive['source']==sha(log)
    delta,cut,tracker=FaceDelta(),FaceDelta(),Discovery()
    answers=[]
    counterfactual={}
    with ExitStack() as stack:
        gate=stack.enter_context(rule)
        base=Fields(stack,lib,g,op,v0)
        arms={a:Fields(stack,lib,g,op,v0,table=base.table) for a in ('H','HB','HN','P')}
        j=0
        for i in range(max(rows)+1):
            sensor.captures[i]=np.asarray(data['captures'][str(i)])
            snap=sensor.observe(i,0.)
            job=data['jobs'][i-1] if i else data['bootstrap']
            assert job['key']==snap.key
            if job['changed']:
                faces=gate.scene(np.asarray(snap.state),sensor.occ).faces
                raw,_=delta.select(faces)
                limited,_=cut.select(place(gate,bevel(gate.obstacles,sensor.occ,p.footprint_radius)))
                fresh=tracker.choose(gate.obstacles.faces,gate.events,i==0)
                starts={'P':faces if not i else None,'H':raw,'HB':limited,
                        'HN':place(gate,fresh) if fresh else None}
                for a,field in arms.items():
                    field.advance(snap.plane,j,1-j,starts[a],a,32,i==0)
                j=1-j
            for r in rows[i]:
                x=np.asarray(r['state'])
                q=prepare(gate,g,dict(state=x,nominal=np.atleast_1d(planner.control(x,goal))))
                def decision(d):
                    h=q['w']@d.nodes(q['indices']).astype(float)
                    mf=select('MF',h,p.units.length)
                    guarded=select('MFS',h,p.units.length)
                    return dict(h=mf['h'],best=float(h[1:].max()),positive=mf['positive'],
                                next_h=mf['next_h'],index=mf['index'],guarded=guarded['index'])
                values={a:decision(f.pair[j]) for a,f in arms.items()}
                if archive:
                    old=archive['rows'][len(answers)]
                    assert old['ms']==r['ms'] and old['ref']==r['index']
                    assert all(old['picks'][a+'32']==values[a]['index'] for a in ('P','H'))
                else:
                    assert abs(values['H']['h']-r['h'])<1e-12 and values['H']['index']==r['index']
                    if r['status']=='infeasible':
                        assert job['changed'] and i>0
                        # Reuse the exact H32 history through i-1, swapping only the last injection.
                        for a,selected in starts.items():
                            f=arms['H']
                            f.advance(snap.plane,1-j,j,selected,a,32,False)
                            counterfactual[a]=decision(f.pair[j])
                        assert counterfactual['H']==values['H']
                answers.append(dict(ms=r['ms'],ref=r['index'],arms=values))
    return dict(source=sha(log),case=case['id'],rows=answers,last_change_only=counterfactual)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for k in ('src','archive','hybrid'):
        parser.add_argument('--'+k,type=Path,required=True)
    args=parser.parse_args()
    scenes=cases(args.archive/'novel.json')
    dest=args.src/'decisions'
    dest.mkdir(exist_ok=False)
    logs=list(sorted((args.archive/'rules').glob('*_MF_E_*.json')))
    logs.append(args.hybrid/'online/qbot_forward_S2029_01_MF_H_32_40_0.json')
    for log in logs:
        name=log.stem.split('_MF_')[0]
        prior=args.hybrid/'matched'/(name+'.json') if '_MF_E_' in log.name else None
        result=compare(scenes[name],log,args.src/'hybrid.so',prior)
        write_json(dest/log.name,result)
        print(log.stem,len(result['rows']),result['last_change_only'],flush=True)
