"""Time resident GPU work only on the same archived maps. Never advances a robot."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from benchmarks.a14_online import Fields, ParallelMotion, cases, controller, scene_inputs, sha, write_json


def peers():
    pids=subprocess.check_output(['nvidia-smi','--query-compute-apps=pid','--format=csv,noheader'],text=True)
    return sorted(set(pids.split())-{str(os.getpid())})


def measure(log,case,lib):
    run=json.loads(log.read_text())
    s=run['summary']
    assert s['outcome']=='reach' and s['k']==370 and s['start']=='E' and s['rule']=='MF'
    g,op,p,v0,_=scene_inputs(case)
    sensor=ParallelMotion(g,p,case,'a14_online')
    changes=[j['scan'] for j in run['jobs'] if j['changed']]
    scans=[changes[len(changes)*q//4] for q in (1,2,3)]
    arms=[('E',370),('E',128),('U',128),('US',128),('P',128),('PL',128)]
    rng=np.random.default_rng(2029)
    records=[]
    with ExitStack() as stack:
        gate=stack.enter_context(controller(p))
        fields=Fields(stack,lib,g,op,v0)
        old=0
        for i in range(max(scans)+1):
            sensor.captures[i]=np.array(run['captures'][str(i)])
            snap=sensor.observe(i,0.)
            assert snap.key==(run['jobs'][i-1] if i else run['bootstrap'])['key']
            if i and i not in changes:
                continue
            t=perf_counter()
            faces=gate.scene(np.array(snap.state),sensor.occ).faces
            fit=1000*(perf_counter()-t)
            if i in scans:
                for rep in range(6):
                    others=peers()
                    rng.shuffle(arms)
                    for start,k in arms:
                        placed=faces if start in ('U','US') else None
                        row=fields.advance(snap.plane,old,1-old,placed,start,k,False)
                        if rep:
                            records.append(dict(scan=i,faces=len(faces),fit=fit,rep=rep,arm=start+str(k),
                                                total=sum(row.values()),peers=others,**row))
                    after=peers()
                    if after and rep:
                        for r in records[-len(arms):]:
                            r['peers']=sorted(set(r['peers']+after))
            # Keep exactly the same incoming P history for both P and PL.
            fields.advance(snap.plane,old,1-old,None if i else faces,'P',128,i==0)
            old=1-old
    return dict(source=sha(log),records=records)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    scene=cases(args.src/'novel.json')
    data={}
    for name in ('qbot_forward_A04','qbot_forward_S2029_01'):
        log=args.src/'rules'/(name+'_MF_E_370_40_0.json')
        data[name]=measure(log,scene[name],args.src/'local.so')
        print(name,sum(bool(r['peers']) for r in data[name]['records']),'contended samples')
    write_json(args.out,data)
