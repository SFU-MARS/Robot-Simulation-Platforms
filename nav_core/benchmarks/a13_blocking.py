"""P2 control ablation. Feed commands back at simulated ticks with no real-time claim."""
from argparse import ArgumentParser
from contextlib import closing
from pathlib import Path

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal, propagate, motion
from benchmarks.a13_adaptive import request, scales
from benchmarks.a13_locked import inputs
from benchmarks.a13_policy_replay import ARMS, sources, validate
from benchmarks.a13_timing import (BASE, Bounds, controller, digest_array, full_solver, obs,
                                    prepare, read, reference, sha, write_json)


def drive(args,name,arm,gate,g,c,p,case,contract,planes):
    cfg = obs.load()['study']
    sensor = motion.Motion(g,p,case,contract)
    world = obs.scene(case)['w']
    planner = make_nominal(p,'pursuit')
    goal = np.array(case['goal'])
    radius = cfg['robots'][p.name]['goal_radius']
    x,cmd = sensor.start.copy(),np.zeros(p.model.n_control)
    end = int(cfg['t_max']*1000)
    rows,scans = [],[]
    gap = np.inf
    last = 0
    outcome = 'timeout'
    schedule,rho = ARMS[arm]
    ticks = [(0,0,0)]+motion.ol.events(end//100,40)+[(end,0,end//100)]
    with closing(Bounds(args.library,c.op)) as b:
        for ms,query,i in ticks:
            if ms:
                x,d,flag = propagate(p,world,x,cmd,ms-last)
                last,gap = ms,min(gap,d)
                if flag or np.linalg.norm(x[:2]-goal)<=radius:
                    outcome = flag or 'reach'
                    break
            if ms==end:
                break
            if not query:
                sensor.captures[i] = x.copy()
                snap = sensor.observe(i,0.)
                planes.setdefault(snap.key,snap.plane)
                scans.append(dict(key=snap.key,map_hash=sensor.scans[-1][1]['map_hash'],
                                  state=x.tolist()))
                continue
            z = dict(state=x.tolist(),nominal=np.atleast_1d(planner.control(x,goal)).tolist())
            try:
                r = request(b,gate,g,snap.plane,z,schedule,rho)
            except ValueError as exc:
                if 'outside' not in str(exc):
                    raise
                outcome = 'out_of_grid'
                break
            except ArithmeticError as exc:
                if str(exc)!='unresolved at budget':
                    raise
                outcome = 'unresolved'
                break
            rows.append(dict(**z,tick=ms,scan=i,result=r))
            if r['index']<0:
                outcome = 'infeasible'
                break
            cmd = np.array(r['command'])
    slow = motion.ol.Sensor(g,p,case,contract)
    slow.state = lambda t:sensor.captures[round(t*10)]
    for i,scan in enumerate(scans):
        assert slow.observe(i,0.).key==scan['key']
        assert slow.scans[-1][1]['map_hash']==scan['map_hash']
    summary = dict(outcome=outcome,ms=ms,queries=len(rows),scans=len(scans),
                   gap=gap,goal_distance=float(np.linalg.norm(x[:2]-goal)),
                   interventions=sum(z['result']['index']>0 for z in rows))
    print(name,arm,summary,flush=True)
    return dict(summary=summary,scans=scans,rows=rows,final=x.tolist())


def run(args,name):
    g,c,p,case,contract = inputs(name)
    path = args.live/(name+'_4.json')
    assert sha(path)==read(BASE.parent/'live.json')['logs'][path.name]
    original = read(path)
    planes,checked,pending = {},{},{}
    archive = read(args.locked/(name+'.json'))
    assert archive['log']==sha(path)
    results = {}
    with controller(p) as gate:
        for arm in ('AdaptiveOrdered','Cap50','AdaptiveGuard'):
            data = drive(args,name,arm,gate,g,c,p,case,contract,planes)
            results[arm] = data
            rho = ARMS[arm][1]
            hits = 0
            for n,z in enumerate(data['rows']):
                key = data['scans'][z['scan']]['key']
                ref = archive['rows'][n] if n<len(archive['rows']) else None
                if (ref and original['scans'][ref['scan']]['key']==key
                        and z['state']==ref['state'] and z['nominal']==ref['nominal']):
                    q = prepare(gate,g,z)
                    z['ref'] = ref['ref']
                    validate(z['result'],q,scales(gate),z['ref'],ref['slack'],ref['cost'],rho)
                    hits += 1
                else:
                    pending.setdefault(key,[]).append((z,rho))
            data['summary']['archived_queries'] = hits
            if rho==0:
                assert hits==len(original['queries'])==len(data['rows'])
                assert data['final']==original['final']
                assert all(data['summary'][k]==original['summary'][k] for k in ('ms','outcome','gap'))
        # Changed trajectories get an independent cold E solve on each distinct plane.
        for key,items in pending.items():
            plane = planes[key]
            ell = np.broadcast_to(plane[:,:,None,None],c.op.shape).copy()
            with full_solver(args,c,p,0.,ell)[0] as full:
                _,w,stats = full.update(plane)
            assert stats['final']['residual_F']<=1e-10
            assert np.max(w-ell)<=0 and np.array_equal(w[[0,-1]],ell[[0,-1]])
            assert np.array_equal(w[:,[0,-1]],ell[:,[0,-1]])
            checked[key] = dict(hash=digest_array(w),residual=stats['final']['residual_F'])
            for z,rho in items:
                q = prepare(gate,g,z)
                idx,slack,cost = reference(gate,g,w,z,q)
                z['ref'] = idx
                validate(z['result'],q,scales(gate),idx,slack,cost,rho)
    for data in results.values():
        data['summary']['changed_actions'] = sum(z['ref']!=z['result']['index'] for z in data['rows'])
    return dict(arms=results,checked=checked,log=sha(path))


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('out','library','live','two','locked'):
        ap.add_argument('--'+flag,type=Path,required=True)
    args = ap.parse_args()
    if not __debug__:
        raise ValueError('enable assertions')
    args.out.mkdir(exist_ok=False,parents=True)
    results = {}
    for name in reversed(obs.SELECTED):
        results[name] = run(args,name)
        write_json(args.out/(name+'.json'),results[name])
    src = sources(args.library)
    for f in [Path(__file__),args.two,Path(__file__).with_name('a12_nav_pilot.py')]:
        src[f.name] = sha(f)
    write_json(args.out/'results.json',dict(cases=results,sources=src))
