"""Reconstruct fixed-clock terminal queries. All counterfactual solves are offline."""
import argparse
import csv
import json
from pathlib import Path
from itertools import product

import numpy as np

from benchmarks.a13_query import weights
from benchmarks.a14_query_clock import Body, Sensor, detected, motion
from benchmarks.a14_query_starts import (CPU, SCENES, LIB, Cpu, Resident, cpu_tables,
    controller, prepare, scene_inputs, pick, make_nominal, obs)
from benchmarks.a12_frontend import FixedLevel

OLD=Path('benchmarks/results/experiment_a/a14_query_progress')


def replay(case,run,g,p):
    sensor=Sensor(g,p,case,run['event'])
    world=obs.scene(case)['w']
    b=Body(p,world,sensor.start.copy(),np.zeros(2))
    rows={r['ms']:r for r in run['rows']}
    sensor.captures[0]=b.x.copy()
    snap=sensor.observe(0,0.)
    for ms,query,i in motion.ol.events(run['stop_ms']//100+1,run['phase']):
        b.commit(ms,b.peek(ms))
        if not query:
            sensor.captures[i]=b.x.copy()
            snap=sensor.observe(i,0.)
            assert run['jobs'][i]['ell_version']==snap.ell_version
            continue
        row=rows[ms]
        np.testing.assert_allclose(b.x,row['state'],atol=2e-12,rtol=0)
        if ms==run['stop_ms']:
            assert row['idx']==-1
            return sensor,snap,b.x
        b.pending=(ms+row['delay_ms'],np.asarray(row['cmd']))
    raise ValueError('no failed query')


def circle(x,p,world):
    # Exact arc under a feasible constant command at the speed floor.
    assert abs(x[3]-p.model.v_min)<1.e-9
    v,w=p.model.v_min,p.model.w_max
    t=np.linspace(0,2*np.pi/w,2049)
    def arc(sign):
        angle=x[2]+sign*w*t
        xy=x[:2]+v/(sign*w)*np.c_[np.sin(angle)-np.sin(x[2]),np.cos(x[2])-np.cos(angle)]
        return float(world.distance(xy).min()-p.footprint_radius-v*t[1]/2)
    return max(arc(-1),arc(1))


def probe(gate,g,p,x,u):
    q=prepare(gate,g,dict(state=x.tolist(),nominal=u.tolist()))
    acts=np.array(list(product(np.linspace(-.5,.5,21),np.linspace(-.5,.5,41))))
    assert np.array_equal(p.model.u_high,[.5,.5])
    successors=p.model.step_batch(np.tile(x,(len(acts),1)),acts,.05)
    zs=np.array([gate.to_model(s) for s in successors])
    ids,w=weights(g,np.vstack((q['states'],zs)))
    return ids.astype('i'),w,len(q['actions'])


def scores(v,w,count,L):
    h=w@v.astype(float)
    a=pick(h[:count+1],.04/L)
    return dict(h=h[0]*L,best=h[1:count+1].max()*L,
                dense_best=h[1:].max()*L,idx=a,slack=(h[1:count+1].max()-.8*h[0]-.2*.04/L)*L)


def gpu(op,plane,ids,steps):
    d=Resident(LIB,op,32)
    try:
        d.seed(plane)
        d.run(steps,3)
        return d.nodes(ids)
    finally:
        d.close()


def planes(g,p,world,grid):
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1)*p.units.length
    real=world.distance(xy.reshape(-1,2)).reshape(xy.shape[:2])-p.footprint_radius
    obs_level,_=FixedLevel().update(grid,xy,p.footprint_radius)
    return {k:np.ascontiguousarray(a/p.units.length,dtype='f') for k,a in
            [('observed',obs_level),('physical',real)]}


def diagnose(path,case,slide):
    run=json.loads(path.read_text())
    if run['outcome']!='infeasible':
        return
    g,op,p,v0,_=scene_inputs(case,(2,1,1))
    L=p.units.length
    world=obs.scene(case)['w']
    sensor,snap,x=replay(case,run,g,p)
    steps=run['steps']
    caps=cpu_tables(slide,g,op,p)
    cpu=Cpu(CPU,g,op,v0.dynamics_params,caps)
    u=make_nominal(p,'pursuit').control(x,np.asarray(case['goal']))
    ph=planes(g,p,world,sensor.occ)
    np.testing.assert_array_equal(ph['observed'],snap.plane.astype('f'))
    faces=detected(cpu,sensor) if run['inject'] else None
    rows=run['rows']
    base=dict(case=case['id'],arm=path.stem.split('_')[-1],ms=run['stop_ms'],speed=x[3],
              gap=world.distance(x[None,:2])[0]-p.footprint_radius,circle=circle(x,p,world),
              fallbacks=sum(r['kind']=='fallback' for r in rows),terminal_faces=0 if faces is None else len(faces))
    with controller(p) as gate:
        q=prepare(gate,g,dict(state=x.tolist(),nominal=u.tolist()))
        ids=q['indices'].astype('i')
        b=cpu.boxes(gate.to_model(x),ids,steps,2,1)
        values,_=cpu.solve(ph['observed'],None,faces,b,ids,8)
        s=scores(values,q['w'],len(q['actions']),L)
        assert s['idx']==-1 and abs(s['h']-rows[-1]['h'])<1.e-10
        yield {**base,'field':'original','K':steps,**s}
        ids,w,count=probe(gate,g,p,x,u)
        def field(name,n,a):
            return dict(**base,field=name,K=n,**scores(a,w,count,L))
        for name,plane in ph.items():
            v,_=cpu.solve(plane,None,None,cpu.boxes(None,ids,steps,0,0,full=True),ids,8)
            yield field(name,steps,v)
        yield field('half_horizon',steps//2,gpu(op,ph['observed'],ids,steps//2))
        yield field('gpu_check',steps,gpu(op,ph['observed'],ids,steps))
        fg,fop,_,_,_=scene_inputs(case,(4,1,1))
        ids,w,count=probe(gate,fg,p,x,u)
        n=round(steps*op.dt/fop.dt)
        for name,plane in planes(fg,p,world,sensor.occ).items():
            yield field('fine_'+name,n,gpu(fop,plane,ids,n))


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',required=True,type=Path)
    ap.add_argument('--slide',required=True,type=Path)
    args=ap.parse_args()
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    with args.out.open('x') as f:
        writer=None
        for path in sorted((OLD/'parallel30').glob('*.json')):
            name=json.loads(path.read_text())['case']
            for r in diagnose(path,cases[name],args.slide):
                if writer is None:
                    writer=csv.DictWriter(f,fieldnames=list(r),lineterminator='\n')
                    writer.writeheader()
                writer.writerow(r)
                f.flush()
            print(path.stem,flush=True)
