"""Offline-only event extraction and paired checks. No geometry is sent to controllers."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from benchmarks.a_scenarios import MANIFEST, digest, load, scene, load_profile
from benchmarks.forward_leak import witness
from benchmarks.study_report import check_trace
from nav_core.sim.world import World


def trap(x, world, p):
    # Burger is the constant-speed special case of the turning envelope.
    if len(x)==3:
        v=p.model.v
        x=[*x,v]
        phys=dict(v_min=v,a_max=1.,w_max=p.model.w_max)
    else:
        phys=p.phys
    # A straight, maximum-braking trajectory stays in this ball.
    b=min((x[3]-phys['v_min'])/phys['a_max'],np.pi/(2*phys['w_max']))
    reach=(x[3]-phys['v_min'])*b-.5*phys['a_max']*b*b+phys['v_min']*np.pi/(2*phys['w_max'])
    if world.distance(x[:2])[0] > p.footprint_radius+reach:
        return 'escape'
    return witness(x,world.boxes,p.footprint_radius,phys)


def events(log,p,case,world,scale):
    ds = log['decisions']
    sensor = p.sensor
    rays = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    objects = World(world.boxes[:-4])
    focus = np.asarray(case['focus'])
    def speed(x):
        return x[3] if len(x)==4 else p.model.v

    def detected(d):
        pose=p.sensor_pose(np.asarray(d['state']))
        hit=objects.raycast(pose[:2],rays+pose[2],sensor.range)
        return np.any(np.isfinite(hit)&(hit>=sensor.range_min))

    jobs=log.get('repairs',[])
    near=[j for j in jobs if any(np.linalg.norm(pt-focus)<=.5*scale for pt in j['points_m'])]
    # FIFO's first tick is dt. Align its submit/ready timestamps with plant t=0.
    def first(jobs,key):
        vals=[j[key] for j in jobs if j[key] is not None]
        if not vals:
            return None
        return round(min(vals)-(0 if key=='first_use_s' else p.ctrl_dt),8)

    out=dict(v_init=speed(ds[0]['state']),t_update_submitted=first(near,'submit_s'),
             t_update_ready=first(near,'ready_s'),t_update_used=first(near,'first_use_s'),
             t_any_update_used=first(jobs,'first_use_s'),target_jobs=len(near))
    predicates=dict(detection=detected,corner_detected=lambda d:d['corner_seen'],
                    corner=lambda d:np.linalg.norm(d['state'][:2]-focus)<=.75*scale,
                    intervention=lambda d:d['modified'],infeasible=lambda d:d['infeasible']>0)
    for key,fn in predicates.items():
        match=next((d for d in ds if fn(d)),None)
        out['t_'+key]=None if match is None else round(match['t'],8)
        if key in ('detection','corner','intervention'):
            out['v_'+key]=None if match is None else speed(match['state'])
    out['t_first_intervention']=out.pop('t_intervention')
    out['t_first_infeasible']=out.pop('t_infeasible')
    out.update(t_physical_trap=None,trap_kind=None)
    for d in ds:
        label=trap(d['state'],world,p)
        if label in ('joint','single'):
            out.update(t_physical_trap=round(d['t'],8),trap_kind=label)
            break
    return out


def paired(a,b):
    change=None
    lower=None
    for x,y in zip(a['decisions'],b['decisions']):
        if x['state']!=y['state'] or x['nominal']!=y['nominal']:
            raise ValueError('different states or MPPI proposal before action split')
        delta=y['risk']['h_mm']-x['risk']['h_mm']
        if delta>1e-6:
            raise ValueError('repair raised h')
        if lower is None and delta < -1e-6:
            lower=round(x['t'],8)
        if x['commands']!=y['commands']:
            change=round(x['t'],8)
            break
    if change is None and a['trajectory']!=b['trajectory']:
        raise ValueError('trajectory changed without command change')
    return dict(t_action_change=change,t_lower_h=lower)


def analyze(task):
    folder,c,ctrl,cfg,design=task
    p=load_profile(c['robot'])
    w=scene(c)['w']
    result=dict(id=c['id'],robot=p.name,geometry=c['world'],controller=ctrl)
    for m in design['methods']:
        path=folder/ctrl/(c['id']+'_'+m+'.json')
        row=json.loads(path.with_suffix('.stats.json').read_text())
        trace=json.loads(path.read_text())
        if (row['id'],row['method'],row['world'])!=(c['id'],m,c['world']):
            raise ValueError('trace identity mismatch')
        check_trace(row,c,trace,p,w,cfg,nominal=ctrl)
        if row['status'] not in ('collision','reached','timeout'):
            raise ValueError(row)
        summary={k:row[k] for k in ['status','time_s','path_m','min_clearance_m','cbf_infeasible','cbf_substeps',
                                    'modified_periods','corner_solves','corner_unconverged','model_delay_s']}
        summary.update(events(trace,p,c,w,design['scale'][p.name]))
        if m=='M5':
            summary['service_s']=[round(j['ready_s']-j['begin_s'],9) for j in trace['repairs']]
        if m=='M4':
            base=trace
        if m=='M5':
            summary.update(paired(base,trace))
            if summary['t_action_change'] is not None and (summary['t_any_update_used'] is None or
                    summary['t_any_update_used']>summary['t_action_change']):
                raise ValueError('different action before a window could be queried')
        result[m]=summary
    return result


def totals(rows):
    summary={}
    for m in ['M0','M4','M5']:
        summary[m]=dict(Counter(r[m]['status'] for r in rows))
    for m in ['M4','M5']:
        summary[m]['infeasible_substeps']=sum(r[m]['cbf_infeasible'] for r in rows)
        summary[m]['substeps']=sum(r[m]['cbf_substeps'] for r in rows)
    summary['transitions'] = dict(Counter(r['M4']['status']+' -> '+r['M5']['status'] for r in rows))
    for key in ['t_update_submitted','t_update_ready','t_update_used','t_any_update_used','t_action_change','t_lower_h']:
        summary[key]=sum(r['M5'][key] is not None for r in rows)
    summary['ready_by_end']=sum(r['M5']['t_update_ready'] is not None and
                                r['M5']['t_update_ready']<=r['M5']['time_s']+1e-8 for r in rows)
    for key in ['corner_solves','corner_unconverged']:
        summary[key]=sum(r['M5'][key] for r in rows)
    service=[t for r in rows for t in r['M5']['service_s']]
    if service:
        summary['service_median_s'], summary['service_p95_s']=np.percentile(service,[50,95])
    return summary


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('out',type=Path)
    ap.add_argument('--workers',type=int,default=4)
    args=ap.parse_args()
    data=load()
    if json.loads((args.out/'inputs.json').read_text())['manifest']!=digest(MANIFEST):
        raise ValueError('scenario change')
    design=data['design']
    tasks=[(args.out,c,ctrl,data['study'],design) for c in data['cases'] for ctrl in design['controllers']]
    with ProcessPoolExecutor(args.workers) as pool:
        rows=list(pool.map(analyze,tasks))
    summary={n:{ctrl:totals([r for r in rows if r['robot']==n and r['controller']==ctrl])
                for ctrl in design['controllers']} for n in data['profiles']}
    report=dict(provenance=json.loads((args.out/'inputs.json').read_text()),totals=totals(rows),by_robot=summary,records=rows)
    report['strata']={n:{group:totals([r for r in rows if r['robot']==n and (r['geometry']=='L')==corner])
                         for group,corner in [('L',True),('controls',False)]} for n in data['profiles']}
    (args.out/'a2.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report['totals'],indent=2))
