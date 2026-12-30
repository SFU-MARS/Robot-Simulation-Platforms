"""Independent full-grid rerun for every reported passing candidate."""
import argparse
import csv
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from benchmarks.a14_query_starts import (ARCHIVE, CPU, SCENES, Cpu, controller,
    make_nominal, obs, pick, prepare, scene_inputs)


def audit(source):
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    with source.open() as f:
        records=list(csv.DictReader(f))
    for name in sorted({r['case'] for r in records}):
        case=cases[name]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        cpu=Cpu(CPU,g,op,v0.dynamics_params)
        L=p.units.length
        xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
        dist=np.min([b.distance(xy) for b in obs.scene(case)['w'].boxes],0)
        plane=((dist-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
        planner=make_nominal(p,'pursuit')
        queries={}
        with controller(p) as gate:
            for group in ('path','sudden'):
                path=ARCHIVE/group/(name+'.json')
                if not path.exists():
                    continue
                for j,entry in enumerate(json.loads(path.read_text())['rows']):
                    z=np.array(entry['x'])*np.array([L,L,1.,L/p.units.time])
                    u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(case['goal']))).tolist()
                    queries[group,j]=prepare(gate,g,dict(state=z.tolist(),nominal=u))
        ids=np.unique(np.concatenate([q['indices'] for q in queries.values()])).astype(np.int32)
        b=cpu.boxes(None,ids,256,0,0,full=True)
        start=perf_counter()
        whole,_=cpu.solve(plane,None,None,b,ids,8)
        elapsed=(perf_counter()-start)*1000
        print(name,round(elapsed),flush=True)
        for r in records:
            if r['case']!=name:
                continue
            q=queries[r['group'],int(r['row'])]
            h=q['w']@whole[np.searchsorted(ids,q['indices'])].astype(float)
            a=pick(h,.04/L)
            assert a==int(r['full'])
            s=L*(h[1:]-.04/L-.8*(h[0]-.04/L))
            assert (r['branch']=='fallback')==(s.max()<0)
            assert float(r['chosen_lo'])<=s[a]<=float(r['chosen_hi'])
            first=r['any_pass']
            score=None
            if first!='':
                score=s[int(first)]
                assert score>=0 and int(first)>=a
            yield dict(group=r['group'],case=name,row=r['row'],arm=r['arm'],branch=r['branch'],
                       full=a,full_slack=s[a],any_pass=first,any_slack=score,grid_ms=elapsed)


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    with args.out.open('x') as f:
        writer=None
        for r in audit(Path('benchmarks/results/experiment_a/a14_refine/decisions.csv')):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(r),lineterminator='\n')
                writer.writeheader()
            writer.writerow(r)
            f.flush()
