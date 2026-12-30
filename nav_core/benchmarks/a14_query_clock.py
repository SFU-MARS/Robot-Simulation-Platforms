"""Fixed-clock CPU probe, 10 Hz hidden-obstacle LiDAR, 20 Hz delayed commands.

Uncertified small windows. No GPU, previous full field or simulator time pause.
The seg arm uses only newly observed segments. The mem arm retains recent placements.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from copy import copy
import gc
import json
from math import ceil
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks.a14_popup import Sensor, new_segments, Body, motion, AGE, RESPONSE
from benchmarks.a14_query_starts import CPU, SCENES, cpu_tables
from benchmarks.a14_window import Cpu, controller, obs, prepare, scene_inputs, pick, make_nominal


def decide(cpu,gate,plane,x,nominal,units,n,faces=None):
    q=prepare(gate,cpu.g,dict(state=x.tolist(),nominal=np.atleast_1d(nominal).tolist()))
    model=x/np.array([units.length,units.length,1.,units.length/units.time])
    ids=q['indices'].astype(np.int32)
    b=cpu.boxes(model,ids,n,2,1)
    values,ms=cpu.solve(plane,None,faces,b,ids,8)
    if not np.isfinite(values).all():
        raise ValueError('nonfinite query')
    h=q['w']@values.astype(float)
    e=.04/units.length
    a=pick(h,e)
    kind='infeasible' if a<0 else 'rule' if h[a+1]-e>=.8*(h[0]-e) else 'fallback'
    return dict(idx=a,kind=kind,cmd=q['actions'][a].tolist() if a>=0 else None,
                h=float(h[0]*units.length),kernel_ms=float(ms.sum()))


def detected(cpu,sensor):
    seg=new_segments(sensor)
    if seg is None:
        return None
    a,b,slack=seg
    rows=[]
    for x,y,s in zip(a,b,slack):
        f=cpu.faces([(x,y)])
        # Match Capsules.groups: positive slack raises the value at placement.
        f['f'][:,4]=-s/cpu.caps.L
        rows.append(f)
    return np.concatenate(rows)


def drive(cpu,gate,p,case,event,n,inject,phase,after,hold=0,limit=None,top=0,live=None,body_type=Body):
    sensor=Sensor(cpu.g,p,case,event)
    if live is not None:
        from benchmarks.a14_control_path import ParallelMinimum
        sensor.cache=ParallelMinimum()
    body=body_type(p,obs.scene(case)['w'],sensor.start.copy(),np.zeros(p.model.n_control))
    planner=make_nominal(p,'pursuit')
    goal=np.array(case['goal'])
    radius=obs.load()['study']['robots'][p.name]['goal_radius']
    reveal=event['scan']*100
    end=reveal+after*1000
    ticks=motion.ol.events(end//100,phase)+[(end,0,end//100)]
    rows,jobs,future=[],[],{}

    bank=[]
    def update(i,target):
        start=perf_counter()
        snap=sensor.observe(i,target)
        plane=np.ascontiguousarray(snap.plane,np.float32)
        plane.flags.writeable=False
        maps=perf_counter()
        faces=detected(cpu,sensor) if inject and i>0 else None
        fresh=0 if faces is None else len(faces)
        if inject and hold:
            # Only the mapping worker writes this bank. Invalidate on any removal.
            if sensor.before is not None and np.any(sensor.before & ~sensor.cache.mask):
                bank.clear()
            bank[:]=[(k,f) for k,f in bank if i-k<=hold]
            if faces is not None:
                bank.append((i,faces))
            faces=np.concatenate([f for _,f in bank]) if bank else None
        if faces is not None:
            if top and len(faces)>top:
                centers=(faces['f'][:,:2]+cpu.g.lo[:2])*p.units.length
                d=np.linalg.norm(centers-sensor.captures[i][:2],axis=1)
                faces=faces[np.argsort(d,kind='stable')[:top]]
            faces.flags.writeable=False
        done=perf_counter()
        jobs.append(dict(i=i,fresh=fresh,map_version=snap.map_version,ell_version=snap.ell_version,
                         placements=0 if faces is None else len(faces),
                         map_ms=1e3*(maps-start),faces_ms=1e3*(done-maps),
                         ready_ms=None if not i else 1e3*(done-target)))
        return i,plane,faces,done

    def query(job):
        nominal=planner.control(body.x,goal)
        if limit is not None:
            nominal[0]=min(nominal[0],max(-p.model.a_max,2*(limit-body.x[3])))
        if live is not None:
            return live(gate,job[1],body.x,nominal,p.units)
        return decide(cpu,gate,job[1],body.x,nominal,p.units,n,job[2])

    def predict(m):
        tmp=copy(body)
        for ms,q,_ in ticks[m:]:
            future[ms]=tmp.peek(ms)
            if tmp.commit(ms,future[ms])[1] or q:
                break

    sensor.captures[0]=body.x.copy()
    job=update(0,0.)
    for _ in range(3):
        query(job)
    if inject:
        detected(cpu,sensor)
    predict(0)
    gap,outcome,task=np.inf,'window',None
    gc.collect()
    gc.disable()
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            pool.submit(perf_counter).result()
            start=perf_counter()+.02
            for m,(ms,q,i) in enumerate(ticks):
                target=start+ms/1000
                sleep(max(0.,target-perf_counter()))
                distance,flag=body.commit(ms,future.pop(ms))
                if ms>=reveal:
                    gap=min(gap,distance)
                if flag or np.linalg.norm(body.x[:2]-goal)<=radius:
                    outcome=flag or 'reach'
                    break
                if ms==end:
                    break
                if task is not None:
                    if not task.done():
                        outcome='update_pending' if q else 'backlog'
                        break
                    job=task.result()
                    task=None
                if not q:
                    sensor.captures[i]=body.x.copy()
                    task=pool.submit(update,i,target)
                    continue
                assert i==job[0]
                if job[3]>target:
                    outcome='update_pending'
                    break
                wake=perf_counter()
                try:
                    row=query(job)
                except ValueError as exc:
                    if 'outside' not in str(exc):
                        raise
                    outcome='out_of_grid'
                    break
                done=perf_counter()
                delay=ceil(1000*(done-target))
                rows.append(dict(ms=ms,scan=i,state=body.x.tolist(),wake_ms=1e3*(wake-target),response_ms=1000*(done-target),
                                 age_ms=1000*(done-start)-100*i,delay_ms=delay,**row))
                if delay>round(1000*RESPONSE) or ms+delay-100*i>round(1000*AGE):
                    outcome='late'
                    break
                if row['idx']<0:
                    outcome=row['kind']
                    break
                body.pending=(ms+delay,np.array(row['cmd']))
                predict(m+1)
    finally:
        gc.enable()
    return dict(case=case['id'],event=event,steps=n,phase=phase,after=after,inject=inject,hold=hold,limit=limit,top=top,
                outcome=outcome,stop_ms=body.ms,gap=float(gap) if np.isfinite(gap) else None,
                rows=rows,jobs=jobs)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--slide',type=Path,required=True)
    ap.add_argument('--phase',type=int,default=30)
    ap.add_argument('--after',type=int,default=3)
    ap.add_argument('--count',type=int,default=3)
    ap.add_argument('--arms',nargs='+',default=['ell128','seg128','ell192'])
    ap.add_argument('--hold',type=int,default=5,help='extra scans for mem arms')
    ap.add_argument('--limit',type=float,help='nominal speed target cap in m/s')
    ap.add_argument('--top',type=int,default=0,help='use at most N nearest placements, zero for all')
    args=ap.parse_args()
    if args.top<0 or args.hold<0 or any(a[:3] not in ('seg','ell','mem') for a in args.arms):
        ap.error('invalid hold or arm')
    args.out.mkdir(exist_ok=False,parents=True)
    cases={c['id']:c for c in json.loads(SCENES.read_text())['cases']}
    for kind in ['C','S']:
        events=[json.loads(p.read_text()) for p in Path('outputs/a14-popup/events').glob('qbot_forward_'+kind+'*.json')]
        events=sorted((r for r in events if r and 'scan' in r),key=lambda r:(r['scan'],r['case']))
        for j,event in enumerate(events[:args.count]):
            case=cases[event['case']]
            g,op,p,v0,_=scene_inputs(case,(2,1,1))
            caps=cpu_tables(args.slide,g,op,p)
            cpu=Cpu(CPU,g,op,v0.dynamics_params,caps)
            with controller(p) as gate:
                for arm in np.roll(args.arms,j):
                    result=drive(cpu,gate,p,case,event,int(arm[3:]),arm[:3]!='ell',args.phase,args.after,
                                 args.hold if arm.startswith('mem') else 0,args.limit,args.top)
                    with (args.out/f"{case['id']}_{arm}.json").open('x') as f:
                        json.dump(result,f,allow_nan=False)
                    print(case['id'],arm,result['outcome'],result['stop_ms'],result['gap'],flush=True)


if __name__=='__main__':
    main()
