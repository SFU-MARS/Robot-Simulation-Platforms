"""A1.4 controller ablations with a running clock and two device buffers.

No paused simulation mode. A missed deadline ends a trial. We drain and log
the unfinished worker only after terminating that trial, never to pick an action.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from copy import copy
import ctypes as ct
import gc
import json
import math
import os
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal, motion
from benchmarks.a13_fixed_clock import AGE, RESPONSE, Body
from benchmarks.a14_budget import (ParallelMotion, Primitive, Resident, controller, inherit,
                                   obs, scene_inputs, sha, write_json)
from benchmarks.a14_policy import RULES, decide

from benchmarks.a14_delta import FaceDelta
from benchmarks.a14_geometry import Discovery, bevel, place

# H inserts newly placed faces. HA inserts every current face.
HYBRIDS = ('H','HA','HB','HN')
STARTS = ('E','U','P','US','PL') + HYBRIDS


class Local:
    def __init__(self,d):
        self.dll = d.dll
        for f in ('open_work','owners','local_run','read_owner'):
            getattr(self.dll,f).restype=ct.c_char_p
        self.dll.free_work.restype=None
        self.s=ct.c_void_p()
        d.call('open_work',ct.byref(self.s),d.s)

    def close(self):
        self.dll.free_work(self.s)

    def owners(self,d,table,n):
        d.call('owners',d.s,self.s,table.s,n)

    def read(self,d):
        x,y,v,t=d.op.shape
        a=np.empty((v,t,x,y),np.uint8)
        d.call('read_owner',self.s,a.ctypes)
        return np.ascontiguousarray(a.transpose(2,3,0,1))

    def run(self,d,k,switch):
        d.call('local_run',d.s,self.s,int(k),int(switch))


class Fields:
    """One writer. The reader queries only the completed buffer for its scan."""
    def __init__(self,stack,lib,g,op,v0,*,table=None):
        self.pair=[Resident(lib,op,32) for _ in range(2)]
        for d in self.pair:
            stack.callback(d.close)
        # Serial matched audits can share the V0 store across histories on the same grid.
        if table is None:
            table=Primitive(lib,g,v0)
            stack.callback(table.close)
        self.table=table
        self.local=Local(self.pair[0])
        stack.callback(self.local.close)

    def advance(self,plane,old,new,faces,start,k,first):
        d=self.pair[new]
        t=perf_counter()
        d.seed(plane)
        m=0 if faces is None else len(faces)
        if start in ('P','PL') and not first:
            inherit(d,self.pair[old])
        elif m:
            self.table.place(d,faces)
        if start in HYBRIDS and not first:
            if m:
                # place() initialized the interior to min(ell_new, union(selected)).
                d.dll.lower_field.restype=ct.c_char_p
                d.call('lower_field',d.s,self.pair[old].s)
            else:
                inherit(d,self.pair[old])
        placed=perf_counter()
        switch=start=='US' and m>1
        if switch:
            self.local.owners(d,self.table,m)
        ready=perf_counter()
        if switch or start=='PL':
            self.local.run(d,k,switch)
        elif k:
            d.run(k,3)
        end=perf_counter()
        return dict(start_ms=1000*(placed-t),owners_ms=1000*(ready-placed),sweep_ms=1000*(end-ready))


def finish(job,t0):
    scan=job['scan']
    data={k:v for k,v in job.items() if k not in ('done','start','snap')}
    data.update(ready_ms=1000*(job['done']-t0)-100*scan,
                wake_ms=1000*(job['start']-t0)-100*scan)
    return data


def drive(case,g,op,p,fields,gate,rule,start,k,phase):
    if not 0<=phase<50 or (rule!='N' and (k<1 or start not in STARTS)):
        raise ValueError('invalid schedule')
    name=case['id']
    cfg=obs.load()['study']
    sensor=ParallelMotion(g,p,case,'a14_online')
    planner=make_nominal(p,'pursuit')
    goal=np.array(case['goal'])
    radius=cfg['robots'][p.name]['goal_radius']
    body=Body(p,obs.scene(case)['w'],sensor.start.copy(),np.zeros(p.model.n_control))
    end=int(cfg['t_max']*1000)
    ticks=motion.ol.events(end//100,phase)+[(end,0,end//100)]
    rows,jobs,future=[],[],{}
    gap=np.inf
    outcome='timeout'

    delta=FaceDelta()
    discovery=Discovery()

    def update(i,target,prev):
        t=perf_counter()
        snap=sensor.observe(i,target)
        a=perf_counter()
        changed=prev is None or snap.key!=prev['key']
        j=0 if prev is None else prev['buffer']
        faces=None
        costs=dict(start_ms=0.,owners_ms=0.,sweep_ms=0.)
        changes={}
        if changed and (start in ('U','US') or start in HYBRIDS or (start in ('P','PL') and prev is None)):
            faces=gate.scene(np.array(snap.state),sensor.occ).faces
            if start in HYBRIDS:
                if start=='HB':
                    faces=place(gate,bevel(gate.obstacles,sensor.occ,p.footprint_radius))
                additions,changes=delta.select(faces)
                changes['events']=[e.kind for e in gate.events]
                if start in ('H','HB'):
                    faces=additions
                elif start=='HN':
                    chosen=discovery.choose(gate.obstacles.faces,gate.events,prev is None)
                    changes['injected_ids']=sorted({f.obstacle for f in chosen})
                    faces=place(gate,chosen) if chosen else None
        b=perf_counter()
        if changed:
            costs=fields.advance(snap.plane,j,1-j,faces,start,k,prev is None)
            j=1-j
        return dict(scan=i,key=snap.key,map_version=snap.map_version,ell_version=snap.ell_version,
                    buffer=j,changed=changed,faces=(0 if changes else None) if faces is None else len(faces),
                    start=t,done=perf_counter(),map_ms=1000*(a-t),faces_ms=1000*(b-a),**costs,**changes)

    def request(job):
        nominal=np.atleast_1d(planner.control(body.x,goal))
        d=None if job is None else fields.pair[job['buffer']]
        return decide(rule,gate,g,d,body.x,nominal)

    def predict(n):
        # Predict only until the next decision, under commands already issued.
        pred=copy(body)
        for ms,is_control,_ in ticks[n:]:
            future[ms]=pred.peek(ms)
            if pred.commit(ms,future[ms])[1] or is_control:
                break

    job=None
    if rule!='N':
        sensor.captures[0]=body.x.copy()
        job=update(0,0.,None)
    for _ in range(3):
        request(job)
    bootstrap=None if job is None else finish(job,job['start'])
    predict(0)
    gc.collect()
    gc.disable()
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            pool.submit(lambda: None).result()
            task=None
            t0=perf_counter()+.02
            for n,(ms,is_control,i) in enumerate(ticks):
                target=t0+ms/1000
                ahead=future.pop(ms)
                sleep(max(0.,target-perf_counter()))
                distance,flag=body.commit(ms,ahead)
                gap=min(gap,distance)
                if flag or np.linalg.norm(body.x[:2]-goal)<=radius:
                    outcome=flag or 'reach'
                    break
                if ms==end:
                    break
                if not is_control:
                    if rule=='N':
                        continue
                    assert task is None
                    sensor.captures[i]=body.x.copy()
                    task=pool.submit(update,i,target,job)
                    continue
                if task is not None:
                    if not task.done():
                        outcome='update_pending'
                        break
                    job=task.result()
                    task=None
                    jobs.append(finish(job,t0))
                    # A late consumer may find the field ready after its logical deadline.
                    if job['done']>target:
                        outcome='update_pending'
                        break
                assert job is None or job['scan']==i
                wake=perf_counter()
                try:
                    cmd,info=request(job)
                except ValueError as exc:
                    if 'outside' not in str(exc):
                        raise
                    outcome='out_of_grid'
                    break
                now=perf_counter()
                response=1000*(now-target)
                age=1000*(now-t0)-100*i
                status=('expired' if job is not None and age>1000*AGE else
                        'late' if response>1000*RESPONSE else
                        'current_nonpositive' if info['current_bad'] else
                        'infeasible' if cmd is None else 'available')
                row=dict(ms=ms,scan=i,key=job and job['key'],state=body.x.tolist(),status=status,
                         response_ms=response,age_ms=age if job is not None else None,
                         decision_ms=1000*(now-wake),**info)
                rows.append(row)
                if status!='available':
                    outcome=status
                    break
                apply_ms=ms+math.ceil(response)
                row.update(cmd=cmd.tolist(),apply_ms=apply_ms)
                body.pending=(apply_ms,cmd)
                predict(n+1)
            # Freeze the outcome before draining a failed or unconsumed scan.
            if task is not None:
                jobs.append(dict(finish(task.result(),t0),drained=True))
    finally:
        gc.enable()
    accepted=[r for r in rows if r['status']=='available']
    summary=dict(case=name,rule=rule,start=start,k=k,phase=phase,outcome=outcome,
                 ms=body.ms,grid=list(op.shape),dt_s=op.dt*p.units.time,
                 gap=gap,controls=len(accepted),interventions=sum(r['index']>0 for r in accepted),
                 fallbacks=sum(r['fallback'] for r in accepted),
                 failed_C=sum(r['slack'] is not None and r['slack']<0 for r in accepted),
                 nonpositive_next=sum(r['next_h'] is not None and r['next_h']<=0 for r in accepted))
    return dict(summary=summary,bootstrap=bootstrap,jobs=jobs,rows=rows,final=body.x.tolist(),
                captures={str(i):v.tolist() for i,v in sensor.captures.items()})


def cases(path):
    all_cases={c['id']:c for c in obs.load()['cases']}
    new=json.loads(path.read_text())['cases']
    for c in new:
        assert c['id'] not in all_cases
        all_cases[c['id']]=c
    return all_cases


def matrix(group,name,op,p):
    full=math.ceil(10/(op.dt*p.units.time))
    if group=='nominal':
        return [('N','none',0,40,0)]
    if group=='rules':
        return [(r,'E',full,40,0) for r in RULES[1:]]
    if group=='phase':
        return [('C','E',full,phase,rep) for rep in range(3) for phase in (30,35,40)]
    if group=='geometry':
        arms=[('MF',a,32,40,0) for a in ('P','H','HB','HN')]
        if name=='qbot_forward_S2029_01':
            arms.extend([('MFS',a,32,40,0) for a in ('H','HN')])
        return arms
    if group=='hybrid':
        return [('MF',s,k,40,0) for k in (32,128) for s in ('P','H')]
    if group=='work':
        return [('MF',s,k,40,0) for s,k in
                [('E',full),('E',128),('U',128),('US',128),('P',128),('PL',128)]]
    raise ValueError(group)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--lib',type=Path)
    ap.add_argument('--scenes',type=Path,required=True)
    ap.add_argument('--cases',nargs='+',required=True)
    ap.add_argument('--group',choices=['nominal','rules','phase','work','hybrid','geometry'],required=True)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    scenes=cases(args.scenes)
    sources={p.name:sha(p) for p in Path(__file__).parent.glob('a14_*') if p.suffix in ('.py','.cu')}
    meta=dict(affinity=sorted(os.sched_getaffinity(0)),threads=os.getenv('NUMBA_NUM_THREADS'),
              library=sha(args.lib) if args.lib else None,scenes=sha(args.scenes),sources=sources)
    write_json(args.out/'protocol.json',meta)
    rng=np.random.default_rng(2029)
    for name in args.cases:
        case=scenes[name]
        g,op,p,v0,_=scene_inputs(case)
        with ExitStack() as stack:
            fields=None if args.group=='nominal' else Fields(stack,args.lib,g,op,v0)
            plan=matrix(args.group,name,op,p)
            rng.shuffle(plan)
            for rule,start,k,phase,rep in plan:
                with controller(p) as gate:
                    run=drive(case,g,op,p,fields,gate,rule,start,k,phase)
                s=run['summary']
                s['rep']=rep
                print(name,rule,start,k,phase,rep,s['outcome'],s['ms'],flush=True)
                write_json(args.out/f'{name}_{rule}_{start}_{k}_{phase}_{rep}.json',run)


if __name__=='__main__':
    main()
