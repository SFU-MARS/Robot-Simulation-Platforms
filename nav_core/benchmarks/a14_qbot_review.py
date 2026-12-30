"""Offline matched-state diagnostics. Never supply oracle geometry to navigation."""
from argparse import ArgumentParser
from pathlib import Path
import numpy as np
from nav_core.sim.world import Box, World

from benchmarks.a12_nav_pilot import make_nominal, motion, propagate
from benchmarks.a13_locked import inputs
from benchmarks.a13_timing import (BASE, controller, digest_array, full_solver, obs,
                                   prepare, read, sha, write_json)


def pursuit(p, case, world):
    cfg = obs.load()['study']
    planner = make_nominal(p,'pursuit')
    goal = np.array(case['goal'])
    x,cmd = np.array(case['start']),np.zeros(p.model.n_control)
    last,end = 0,int(cfg['t_max']*1000)
    gap = np.inf
    result = 'timeout'
    path = [x[:2].tolist()]
    for ms,query,_ in motion.ol.events(end//100,40)+[(end,0,end//100)]:
        x,d,flag = propagate(p,world,x,cmd,ms-last)
        last,gap = ms,min(gap,d)
        path.append(x[:2].tolist())
        if flag or np.linalg.norm(x[:2]-goal)<=cfg['robots'][p.name]['goal_radius']:
            result = flag or 'reach'
            break
        if query:
            cmd = np.atleast_1d(planner.control(x,goal))
    return dict(outcome=result,ms=ms,min_gap=gap,path=path)


def probe(args,g,c,p,gate,plane,z):
    ell = np.broadcast_to(plane[:,:,None,None],c.op.shape).copy()
    with full_solver(args,c,p,0.,ell)[0] as solver:
        _,w,stats = solver.update(plane)
    assert stats['final']['residual_F']<=1e-10
    q = prepare(gate,g,z)
    field = motion.Field(g,w)
    values = field.hj_margin(q['states'])
    h,hn = values[0],values[1:]
    # Include the original action set to make the dense control check a true superset.
    plant = gate.plant_model
    axes = [np.linspace(-m,m,257) for m in plant.u_high]
    u = np.stack(np.meshgrid(*axes),axis=-1).reshape(-1,2)
    zz = np.repeat(q['states'][:1],len(u),axis=0)
    fine = field.hj_margin(plant.step_batch(zz,u,.05/gate.units.time))
    return dict(terminal=digest_array(plane),residual=stats['final']['residual_F'],
                h=float(h),count=len(hn),positive=int((hn>0).sum()),step=int((hn>=.8*h).sum()),
                nominal_next=float(hn[0]),best_next=float(hn.max()),required=float(.8*h),
                best_slack=float(hn.max()-.8*h),dense_best=float(max(fine.max(),hn.max())-.8*h),
                best_command=q['actions'][hn.argmax()].tolist())


def run(args,name):
    g,c,p,case,contract = inputs(name)
    world = obs.scene(case)['w']
    path = args.live/(name+'_4.json')
    assert sha(path)==read(BASE.parent/'live.json')['logs'][path.name]
    log = read(path)
    cache = read(args.locked/(name+'.json'))
    data = args.locked/(name+'.npz')
    assert cache['log']==sha(path) and sha(data)==cache['sha']
    with np.load(data) as f:
        planes = f['planes']
    assert len(cache['rows'])==len(log['queries'])
    intervention = next(i for i,t in enumerate(cache['rows']) if t['ref']>0)
    chosen = [intervention]
    if name.endswith('15'):
        chosen += [len(log['queries'])-2,len(log['queries'])-1]
    xy = np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1)*p.units.length
    true = (world.distance(xy.reshape(-1,2)).reshape(xy.shape[:2])-p.footprint_radius)/p.units.length
    obstacles = World([Box(**box) for box in case['boxes']])
    interior = (obstacles.distance(xy.reshape(-1,2)).reshape(xy.shape[:2])-p.footprint_radius)/p.units.length
    rows, exhausted = [], set()
    with controller(p) as gate:
        sensor = motion.Motion(g,p,case,contract)
        counts = []
        for i,scan in enumerate(log['scans']):
            sensor.captures[i] = np.array(scan['state'])
            snap = sensor.observe(i,0.)
            assert snap.key==scan['key'] and np.array_equal(planes[i],snap.plane)
            counts.append(len(gate.scene(sensor.captures[i],sensor.occ).faces))
        for i in chosen:
            z = log['queries'][i]
            scan = z['scan']
            versions = {'observed':planes[scan], 'capped':np.maximum(planes[scan],true), 'obstacles':interior, 'room':true}
            if i==len(log['queries'])-1:
                versions['previous'] = planes[scan-1]
            v = {}
            for k,a in versions.items():
                print(name,z['ms'],k,flush=True)
                key = digest_array(a)
                if key not in exhausted:
                    try:
                        v[k] = probe(args,g,c,p,gate,a,z)
                        continue
                    except RuntimeError as error:
                        if str(error)!='region sweep budget exhausted' or k=='observed':
                            raise
                        exhausted.add(key)
                v[k] = dict(terminal=key,status='unresolved at 30000 sweeps')
            assert abs(v['observed']['best_slack']-z['decision']['step_best'])<1e-8
            assert abs(v['observed']['h']-z['decision']['h'])<1e-8
            rows.append(dict(ms=z['ms'],scan=scan,state=z['state'],nominal=z['nominal'],
                             gradient_best=z['decision']['gradient_best'],fields=v))
            print(name,z['ms'],[(k,round(a['best_slack'],7),a['step'],a['positive']) for k,a in v.items() if 'step' in a],flush=True)
    return dict(probes=rows,face_counts=counts,nominal=pursuit(p,case,world),step=log['summary'],
                path=[z['state'][:2] for z in log['queries']]+[log['final'][:2]],
                boxes=case['boxes'],goal=case['goal'],radius=p.footprint_radius,log=sha(path))


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('live','two','locked','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    args = ap.parse_args()
    if not __debug__:
        raise ValueError('enable assertions')
    args.out.mkdir(exist_ok=False,parents=True)
    rows = {name:run(args,name) for name in ('qbot_forward_A04','qbot_forward_A15')}
    write_json(args.out/'probes.json',dict(cases=rows,source=sha(Path(__file__)),solver=sha(args.two)))
