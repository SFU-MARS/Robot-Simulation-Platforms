"""Does the first primitive change subsequent P128 actions? Frozen E/MF requests only."""
from argparse import ArgumentParser
from contextlib import ExitStack
import json
from pathlib import Path

import numpy as np

from benchmarks.a14_online import (Fields, ParallelMotion, cases, controller, decide, make_nominal,
                                   scene_inputs, sha, write_json)


def compare(src,name):
    path=src/'rules'/(name+'_MF_E_370_40_0.json')
    run=json.loads(path.read_text())
    matched=json.loads((src/'matched'/(name+'.json')).read_text())
    assert matched['source']==sha(path)
    case=cases(src/'novel.json')[name]
    g,op,p,v0,_=scene_inputs(case)
    sensor=ParallelMotion(g,p,case,'a14_online')
    planner=make_nominal(p,'pursuit')
    goal=np.asarray(case['goal'])
    rows=[]
    prev=None
    by_scan={}
    for r in run['rows']:
        by_scan.setdefault(r['scan'],[]).append(r)
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        fields={a:Fields(stack,src/'local.so',g,op,v0) for a in ['U128','E128','E370']}
        j=0
        for i,requests in by_scan.items():
            sensor.captures[i]=np.asarray(run['captures'][str(i)])
            snap=sensor.observe(i,0.)
            assert all(r['key']==snap.key for r in requests)
            if snap.key!=prev:
                faces=gate.scene(np.asarray(snap.state),sensor.occ).faces if i==0 else None
                for a,d in fields.items():
                    d.advance(snap.plane,j,1-j,faces if a=='U128' else None,
                              'P' if i else a[0],128 if i else int(a[1:]),i==0)
                j=1-j
                prev=snap.key
            for r in requests:
                x=np.asarray(r['state'])
                u=np.atleast_1d(planner.control(x,goal))
                picks={a:decide('MF',gate,g,d.pair[j],x,u)[1]['index'] for a,d in fields.items()}
                rows.append(dict(ms=r['ms'],scan=i,ref=r['index'],**picks))
    assert len(rows)==matched['queries']
    different={a:sum(t[a]!=t['ref'] for t in rows) for a in fields}
    assert different['U128']==matched['arms']['P128']['different']
    delta={a:sum(t[a]!=t['U128'] for t in rows) for a in fields}
    return dict(source=sha(path),different=different,vs_primitive=delta,rows=rows)


if __name__=='__main__':
    ap=ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--case',required=True)
    args=ap.parse_args()
    path=args.src/'first'/(args.case+'.json')
    if path.exists():
        raise FileExistsError(path)
    data=compare(args.src,args.case)
    write_json(path,data)
    print(args.case,data['different'],data['vs_primitive'])
