"""A1.4 P1/P3. Matched CPU starts. GPU is used only to recreate offline archive inputs."""
import argparse
import csv
import json
import subprocess
from collections import defaultdict
from math import ceil
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from benchmarks.a14_window import (HALVES, Cpu, Capsules, Resident, edges, controller,
                                  obs, prepare, scene_inputs, pick, make_nominal)
from benchmarks.a14_query_audit import digest
from benchmarks.a14_p0_local import FLAGS, SOURCE, build, check_plane, check_boxes
from benchmarks.a14_capsule import window

ARCHIVE=Path('outputs/a14-window')
SCENES=Path('outputs/a14-heldout/scenes.json')
LIB=Path('outputs/a14-prev/starts.so')
CPU=ARCHIVE/'cpu.so'
ARMS=('ell','prev','only','cap')


def tables(path, g, op, p, dyn):
    # Recreate Slide3 base tables on GPU once, then load as CPU arrays only.
    if not path.exists():
        c=Capsules(LIB,g,op,p,dyn,halves=HALVES,slide=True)
        try:
            with path.open('xb') as stream:
                np.savez(stream,**{f't{i}_{j}':a for i,t in enumerate(c.tables) for j,a in enumerate(t)},
                         speeds=op.speeds,dt=op.dt,radius=p.footprint_radius)
        finally:
            c.close()
    return cpu_tables(path,g,op,p)


def cpu_tables(path,g,op,p):
    c=Capsules.__new__(Capsules)
    c.halves=np.array(HALVES)
    c.slide,c.L,c.g=True,p.units.length,g
    with np.load(path,allow_pickle=False) as file:
        assert file['dt']==op.dt and file['radius']==p.footprint_radius
        np.testing.assert_array_equal(file['speeds'],op.speeds)
        c.tables=[tuple(file[f't{i}_{j}'] for j in range(3)) for i in range(3)]
    c.levels=[]
    for i,t in enumerate(c.tables):
        assert t[0].shape[2:]==op.shape[2:] and t[2][0]==op.dx
        top=(c.halves[i+1] if i<2 else 1.5)-c.halves[i]
        row=[(0.,SimpleNamespace(data_np=t))]
        m=1
        while m*t[2][0]*c.L<=top:
            row.append((m*t[2][0]*c.L,SimpleNamespace(data_np=window(t,m))))
            m*=2
        c.levels.append(row)
    return c


def compile_init(out):
    src=SOURCE.read_text()
    stmt='for(int k=0;k<n;k++){'
    assert src.count(stmt)==1
    code=out/'init.cpp'
    code.write_text(src.replace(stmt,'for(int k=0;k<0;k++){'))
    lib=out/'init.so'
    subprocess.run(['g++',*FLAGS,str(code),'-o',str(lib)],check=True)
    return lib


def fail(a,h,e):
    ok=(h[1:]-e>=.8*(h[0]-e)).any()
    return a<0 or (h[1+a]-e<.8*(h[0]-e) if ok else h[1+a]<h[1:].max()-.01)


def audit_case(c,paths,out,initlib,highlib,steps):
    g,op,p,v0,_=scene_inputs(c,(2,1,1))
    dyn=v0.dynamics_params
    L=p.units.length
    e=.04/L
    caps=tables(out/'slide.npz',g,op,p,dyn)
    cpu=Cpu(CPU,g,op,dyn,caps)
    init=Cpu(initlib,g,op,dyn,caps)
    high=Cpu(highlib,g,op,dyn)
    planner=make_nominal(p,'pursuit')
    boxes=obs.scene(c)['w'].boxes
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
    dist=np.asarray([b.distance(xy) for b in boxes])
    def plane(d):
        return ((d-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
    P=plane(dist.min(0))
    check_plane(cpu,P)
    records=[]
    with controller(p) as gate:
        for path in paths:
            group=path.parent.name
            for j,r in enumerate(json.loads(path.read_text())['rows']):
                x=np.array(r['x'])
                z=x*np.array([L,L,1.,L/p.units.time])
                u=[0.,0.] if group=='sudden' else np.atleast_1d(planner.control(z,np.array(c['goal']))).tolist()
                q=prepare(gate,g,dict(state=z.tolist(),nominal=u))
                ids=q['indices'].astype(np.int32)
                assert np.all(ids[1:]>ids[:-1])
                records.append((group,j,r,x,ids,q['w']))
    if not records:
        return
    union=np.unique(np.concatenate([r[4] for r in records]))
    full=cpu.boxes(records[0][3],union,64,0,0,full=True)
    W64=cpu.solve(P,None,None,full,union,8)[0]
    d=Resident(LIB,op,32)
    def field(a):
        d.seed(a)
        d.run(ceil(40/(op.dt*p.units.time)),3)
        return d.field()
    try:
        J=field(P).reshape(-1)
        old={}
        for i in sorted({r[2]['box'] for r in records}):
            Q=plane(np.delete(dist,i,axis=0).min(0))
            old[i]=np.ascontiguousarray(field(Q).transpose(2,3,0,1))
    finally:
        d.close()
    for group,j,r,x,ids,w in records:
        h=w@J[ids].astype(float)
        assert pick(h,e)==r['ref'] and abs(h[0]*L-r['h'])<1.e-6
        i=r['box']
        F=cpu.faces(edges(boxes[i]))
        args={'ell':(None,None),'prev':(old[i],None),'only':(None,F),'cap':(old[i],F)}
        b=cpu.boxes(x,ids,64,2,1)
        check_boxes(b,op.shape,ids)
        target=W64[np.searchsorted(union,ids)]
        # A positive control: replace the map by the new box alone. With a
        # common XY boundary rule the monotone upper recursion dominates W64.
        single=plane(dist[i])
        assert np.all(single>=P)
        ctrl=high.solve(single,None,None,b,ids,8)[0]
        assert np.all(ctrl>=target)
        base=dict(group=group,case=c['id'],row=j,ref=r['ref'])
        for arm in ('prev','only','cap','box64'):
            z=ctrl if arm=='box64' else init.solve(P,*args[arm],b,ids,8)[0]
            gap=(z.astype(float)-target)*L
            assert np.isfinite(gap).all()
            yield 'bounds',dict(**base,arm=arm,nodes=len(ids),below=int((gap<0).sum()),
                                min_gap=gap.min(),current_gap=w[0]@gap)
        for n in steps:
            b=cpu.boxes(x,ids,n,2,1)
            for arm in np.roll(ARMS,(j+n//32)%4):
                t=perf_counter()
                nodes,ms=cpu.solve(P,*args[arm],b,ids,8)
                scores=w@nodes.astype(float)
                a=pick(scores,e)
                dt=1e3*(perf_counter()-t)
                failed=int(fail(a,h,e))
                if arm!='only':
                    saved=r['arms'][f'{arm}|2,1|{n}']
                    assert a==saved[0] and failed==saved[1],(c['id'],j,n,arm,a,saved)
                yield 'starts',dict(**base,steps=n,arm=arm,action=a,fail=failed,extra=int(r['ref']==0 and a>0),
                                    placement_ms=ms[1],kernel_ms=ms.sum(),solve_pick_ms=dt)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--limit',type=int)
    ap.add_argument('--steps',nargs='+',type=int,default=[64,128,192])
    a=ap.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    init=compile_init(a.out)
    high=build(a.out)[1]
    cases={v['id']:v for v in json.loads(SCENES.read_text())['cases']}
    paths=defaultdict(list)
    for g in ('sudden','path'):
        for f in sorted((ARCHIVE/g).glob('*.json')):
            paths[f.stem].append(f)
    with (a.out/'bounds.csv').open('x') as b,(a.out/'starts.csv').open('x') as s:
        streams={'bounds':b,'starts':s}
        writers={}
        for name in sorted(paths)[:a.limit]:
            for key,row in audit_case(cases[name],paths[name],a.out,init,high,a.steps):
                if key not in writers:
                    writers[key]=csv.DictWriter(streams[key],fieldnames=list(row),lineterminator='\n')
                    writers[key].writeheader()
                writers[key].writerow(row)
            b.flush()
            s.flush()
            print(name,flush=True)
    files=[Path(__file__).relative_to(Path.cwd()),SCENES,CPU,LIB,SOURCE,a.out/'slide.npz']
    files.extend(f for pp in paths.values() for f in pp)
    (a.out/'inputs.json').write_text(json.dumps({str(f):digest(f) for f in files},indent=2)+'\n')


if __name__=='__main__':
    main()
