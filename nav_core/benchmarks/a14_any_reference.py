"""Reconstruct the full cold-ell CPU FP32 target for 297 full-grid interventions."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a14_p0_local import ARCHIVE, RESULTS, K, SCENES, digest, records
from benchmarks.a14_query_classes import classify
from benchmarks.a14_window import Cpu, controller, make_nominal, obs, pick, prepare, scene_inputs


def groups():
    full=records(RESULTS/'paired.csv','K')
    selected={k:int(r['full']) for k,r in full.items() if classify(r)=='margin'}
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    assert len(selected)==297
    for name in sorted({k[1] for k in selected}):
        case=cases[name]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        L=p.units.length
        assert L==1.6
        xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
        dist=np.min([b.distance(xy) for b in obs.scene(case)['w'].boxes],0)
        plane=((dist-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
        planner=make_nominal(p,'pursuit')
        queries=[]
        with controller(p) as gate:
            for group in ('path','sudden'):
                path=ARCHIVE/group/(name+'.json')
                if not path.exists():
                    continue
                for j,row in enumerate(json.loads(path.read_text())['rows']):
                    k=(group,name,j)
                    if k not in selected:
                        continue
                    x=np.array(row['x'])
                    z=x*np.array([L,L,1.,L/p.units.time])
                    u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(case['goal']))).tolist()
                    q=prepare(gate,g,dict(state=z.tolist(),nominal=u))
                    ids,back=np.unique(q['indices'],return_inverse=True)
                    assert q['indices'].ndim==1 and len(ids)==len(back) and len(q['w'])<=61
                    w=q['w'][:,np.argsort(back)]
                    assert np.allclose(w.sum(1),1,atol=1.e-12,rtol=0) and np.count_nonzero(w,axis=1).max()<=16
                    queries.append((k,x,ids.astype('i'),w,selected[k]))
        yield name,g,op,v0.dynamics_params,plane,queries


def main(out):
    out.mkdir(parents=True,exist_ok=False)
    for key,h in json.loads((RESULTS/'manifest.json').read_text())['sha256'].items():
        if key.startswith(('benchmarks/','outputs/')):
            assert digest(Path(key))==h
    for name,g,op,dyn,plane,queries in groups():
        cpu=Cpu(ARCHIVE/'cpu.so',g,op,dyn)
        union=np.unique(np.concatenate([r[2] for r in queries]))
        b=cpu.boxes(None,union,K,0,0,full=True)
        start=perf_counter()
        whole,_=cpu.solve(plane,None,None,b,union,8)
        ms=(perf_counter()-start)*1.e3
        for k,x,ids,w,a in queries:
            h=w@whole[np.searchsorted(union,ids)].astype(float)
            assert pick(h,.025)==a and (h[1:]-.025>=.8*(h[0]-.025)).any()
        np.savez(out/(name+'.npz'),ids=union,whole=whole,ms=ms)
        print(name,len(queries),round(ms),flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',required=True,type=Path)
    main(ap.parse_args().out)
