"""Separate finite-horizon mismatch from residual capsule placement errors at layer 64."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from benchmarks.a14_query_starts import (CPU, SCENES, Cpu, cpu_tables, HALVES, ARCHIVE,
    obs, prepare, edges, make_nominal, controller, compile_init, scene_inputs)


def finite(src,out,op,p,dyn):
    # Match Slide3 dimensions and sampling exactly. Only the new table solver
    # is CPU FP32 (the 40 s baseline used the archived CUDA implementation).
    save={}
    with np.load(src) as f:
        for i,half in enumerate(HALVES):
            v,lo,dx=[f[f't{i}_{j}'] for j in range(3)]
            nx,ny,nv,nt=v.shape
            assert np.allclose(dx[:2],op.dx)
            x,y=np.meshgrid((np.arange(nx)-nx//2)*op.dx,(np.arange(ny)-ny//2)*op.dy,indexing='ij')
            L=p.units.length
            ell=(np.hypot(np.maximum(abs(x)-half/L,0.),y)-p.footprint_radius/L).astype(np.float32)
            table=obs.MonotoneReference(v.shape,op.dx,op.dy,op.theta,op.speeds,dyn['wMax'],dyn['aMax'],op.cfl)
            assert table.dt==op.dt and np.array_equal(table.cx,op.cx)
            cpu=Cpu(CPU,None,table,dyn)
            ids=np.arange(v.size,dtype=np.int32)
            b=cpu.boxes(None,ids,64,0,0,full=True)
            z=cpu.solve(ell,None,None,b,ids,8)[0].reshape(v.shape)
            assert np.isfinite(z).all()
            save.update({f't{i}_0':z,f't{i}_1':lo,f't{i}_2':dx})
    with out.open('xb') as f:
        np.savez(f,**save,speeds=op.speeds,dt=op.dt,radius=p.footprint_radius)


def run(src,out):
    init=compile_init(out)
    cases={r['id']:r for r in json.loads(SCENES.read_text())['cases']}
    with (src/'bounds.csv').open() as f:
        old={(r['group'],r['case'],int(r['row'])):r for r in csv.DictReader(f) if r['arm']=='only'}
    for name in sorted({k[1] for k in old}):
        case=cases[name]
        g,op,p,v0,_=scene_inputs(case,(2,1,1))
        dyn=v0.dynamics_params
        if not (out/'finite.npz').exists():
            finite(src/'slide.npz',out/'finite.npz',op,p,dyn)
        caps=cpu_tables(out/'finite.npz',g,op,p)
        cpu=Cpu(CPU,g,op,dyn)
        read=Cpu(init,g,op,dyn,caps)
        L=p.units.length
        obstacles=obs.scene(case)['w'].boxes
        xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
        P=((np.min([b.distance(xy) for b in obstacles],0)-p.footprint_radius)/L).reshape(op.shape[:2]).astype('f')
        planner=make_nominal(p,'pursuit')
        records=[]
        with controller(p) as gate:
            for group in ('path','sudden'):
                path=ARCHIVE/group/(name+'.json')
                if not path.exists():
                    continue
                for j,r in enumerate(json.loads(path.read_text())['rows']):
                    x=np.array(r['x'])
                    z=x*np.array([L,L,1.,L/p.units.time])
                    u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(case['goal']))).tolist()
                    q=prepare(gate,g,dict(state=z.tolist(),nominal=u))
                    records.append((group,j,x,q['indices'].astype('i'),q['w'],r['box']))
        union=np.unique(np.concatenate([r[3] for r in records]))
        full=cpu.solve(P,None,None,cpu.boxes(None,union,64,0,0,full=True),union,8)[0]
        for group,j,x,ids,w,i in records:
            faces=read.faces(edges(obstacles[i]))
            b=cpu.boxes(x,ids,64,2,1)
            initial=read.solve(P,None,faces,b,ids,8)[0]
            gap=(initial.astype(float)-full[np.searchsorted(union,ids)])*L
            assert np.isfinite(gap).all()
            yield dict(group=group,case=name,row=j,nodes=len(ids),below=int((gap<0).sum()),
                       min_gap=gap.min(),current_gap=w[0]@gap,old_gap=old[group,name,j]['min_gap'])


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    a=ap.parse_args()
    a.out.mkdir(exist_ok=False)
    with (a.out/'finite.csv').open('x') as f:
        writer=None
        for row in run(a.src,a.out):
            if writer is None:
                writer=csv.DictWriter(f,fieldnames=list(row),lineterminator='\n')
                writer.writeheader()
            writer.writerow(row)
