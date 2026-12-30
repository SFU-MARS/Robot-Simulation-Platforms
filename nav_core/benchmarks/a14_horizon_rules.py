"""Stop-and-wait runs of the forward-only QBot with a fixed number of sweeps.

Compares the control rule (C: h(z') >= 0.8 h(z), S: h(z') > 0), the initializer
(ell, or B0 = min(ell, lookups)) and the horizon T = k dt. Simulated time pauses
during each computation. Run from nav_core on an otherwise idle GPU.
"""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
import json
from pathlib import Path
import subprocess
from time import perf_counter

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal, motion, propagate
from benchmarks.a13_timing import obs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import controller, inputs, prepare, sha, write_json
from benchmarks.a12_observation import grid_min_value

RAW = {}                                     # lookups per map key, shared by the arms


def initializer(gate, sensor, snap, g, v0, shape):
    """B0 in the layout [v,theta,x,y]; ell on the XY boundary; ell itself without segments."""
    if snap.key not in RAW:
        t = perf_counter()
        faces = gate.scene(np.array(snap.state), sensor.occ).faces
        ell = np.broadcast_to(snap.plane[:,:,None,None], shape)
        b = np.minimum(grid_min_value(v0,g,faces).reshape(shape), ell) if len(faces) else ell.copy()
        for edge in (0,-1):
            b[edge], b[:,edge] = ell[edge], ell[:,edge]
        RAW[snap.key] = (np.ascontiguousarray(b.transpose(2,3,0,1),np.float32), len(faces), perf_counter()-t)
    return RAW[snap.key]


def start(d, plane, field):
    d.seed(plane)
    if field is not None:
        d.dll.load_field.restype = ct.c_char_p
        d.call('load_field', d.s, field.ctypes)


def sweeps(d, target, dt):
    """T<seconds> or an update tolerance. Returns the number of sweeps."""
    if target[0] == 'T':
        k = int(np.ceil(float(target[1:])/dt))
        d.run(k,3)
        return k
    for k in range(32,30001,32):
        if d.run(32,2)[-1] <= float(target):
            return k
    raise ArithmeticError('no convergence')


def drive(name, arm, d, gate, g, p, case, contract, v0):
    rule, first, target = arm.split('_')
    cfg = obs.load()['study']
    sensor = motion.Motion(g,p,case,contract)
    world = obs.scene(case)['w']
    planner = make_nominal(p,'pursuit')
    goal = np.array(case['goal'])
    radius = cfg['robots'][p.name]['goal_radius']
    x, cmd = sensor.start.copy(), np.zeros(p.model.n_control)
    end = int(cfg['t_max']*1000)
    gap, last, prev, outcome, rows = np.inf, 0, None, 'timeout', []
    dt = d.op.dt*p.units.time
    for ms,query,i in [(0,0,0)]+motion.ol.events(end//100,40)+[(end,0,end//100)]:
        if ms:
            x,dist,flag = propagate(p,world,x,cmd,ms-last)
            last,gap = ms,min(gap,dist)
            if flag or np.linalg.norm(x[:2]-goal) <= radius:
                outcome = flag or 'reach'
                break
        if ms == end:
            break
        if not query:
            sensor.captures[i] = x.copy()
            snap = sensor.observe(i,0.)
            continue
        try:
            q = prepare(gate,g,dict(state=x.tolist(),nominal=np.atleast_1d(planner.control(x,goal)).tolist()))
        except ValueError as exc:
            if 'outside' not in str(exc):
                raise
            outcome = 'out_of_grid'
            break
        solve = None
        if prev != snap.key:
            b,n,_ = initializer(gate,sensor,snap,g,v0,d.op.shape) if first=='prim' else (None,None,None)
            t = perf_counter()
            start(d,snap.plane,b)
            t1 = perf_counter()
            k = sweeps(d,target,dt)
            solve = dict(k=k,segments=n,load_ms=1000*(t1-t),sweep_ms=1000*(perf_counter()-t1))
            prev = snap.key
        h = q['w']@d.nodes(q['indices']).astype(np.float64)
        good = np.flatnonzero(h[1:] > 0 if rule=='S' else h[1:] >= .8*h[0])
        idx = int(good[0]) if len(good) else -1
        rows.append(dict(ms=ms,state=x.tolist(),key=snap.key,h=float(h[0]),
                         next=float(h[1+idx]) if len(good) else None,passed=len(good),idx=idx,solve=solve))
        if idx < 0:
            outcome = 'infeasible'
            break
        cmd = np.atleast_1d(q['actions'][idx])
    times = [r['solve']['sweep_ms'] for r in rows if r['solve']]
    s = dict(outcome=outcome,ms=ms,gap=gap,queries=len(rows),maps=len(times),
             interventions=sum(r['idx']>0 for r in rows),
             sweeps=[min(r['solve']['k'] for r in rows if r['solve']),max(r['solve']['k'] for r in rows if r['solve'])],
             sweep_ms=[float(np.median(times)),max(times)])
    print(name,arm,json.dumps(s),flush=True)
    return dict(summary=s,rows=rows,final=x.tolist())


def accuracy(name, d, gate, g, p, case, contract, v0, states, horizons, stride):
    """False safe / false unsafe states of both initializers on maps along one recorded run."""
    sensor = motion.Motion(g,p,case,contract)
    out, seen, dt = [], set(), d.op.dt*p.units.time
    for i,x in states:
        sensor.captures[i] = np.array(x)
        snap = sensor.observe(i,0.)
        if snap.key in seen:
            continue
        seen.add(snap.key)
        if (len(seen)-1) % stride:
            continue
        b,n,_ = initializer(gate,sensor,snap,g,v0,d.op.shape)
        start(d,snap.plane,None)
        k = sweeps(d,'2e-06',dt)
        ref = d.field()[1:-1,1:-1] < 0
        ell = np.broadcast_to(snap.plane[:,:,None,None] < 0, d.op.shape)[1:-1,1:-1]
        row = dict(scan=i,segments=n,k=k,brt=int((ref & ~ell).sum()))
        for arm,field in (('ell',None),('prim',b)):
            for T in horizons:
                start(d,snap.plane,field)
                if T:
                    sweeps(d,f'T{T}',dt)
                w = d.field()[1:-1,1:-1] < 0
                row[f'{arm}_{T}'] = [int((ref & ~w).sum()),int((w & ~ref).sum())]
        out.append(row)
        print(name,json.dumps(row),flush=True)
    return out


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--name',required=True)
    ap.add_argument('--arms',nargs='+',default=[])
    ap.add_argument('--accuracy',action='store_true')
    ap.add_argument('--stride',type=int,default=1)
    args = ap.parse_args()
    args.out.mkdir(exist_ok=False,parents=True)
    src = Path(__file__).with_suffix('.cu')
    lib = args.out/'horizon.so'
    subprocess.run(['/usr/local/cuda/bin/nvcc','-O3','-arch=sm_86','--fmad=false','--ftz=false',
                    '-Xcompiler=-fPIC','--shared',str(src),'-o',str(lib)],check=True)
    write_json(args.out/'sources.json',{f:sha(src.with_name(f)) for f in
        (src.name,Path(__file__).name,'a14_sweep.cu','a14_sweep.py','a14_feedback.cu','a14_feedback.py')})
    g,c,p,case,contract = inputs(args.name)
    _,_,v0 = obs.worker_inputs(p.name,p.sensor.range)
    with ExitStack() as stack:
        gate = stack.enter_context(controller(p))
        d = Resident(lib,c.op,32)
        stack.callback(d.close)
        for arm in args.arms:
            write_json(args.out/f'{args.name}_{arm}.json',drive(args.name,arm,d,gate,g,p,case,contract,v0))
        if args.accuracy:
            log = json.loads(Path('outputs/a13-p25-hbHK8maK/locked',args.name+'.json').read_text())['rows']
            # Scan poses along the recorded run: replay the recorded commands is not needed, any pose list
            # gives valid maps. Use the recorded query states, one per scan.
            states = {r['scan']:r['state'] for r in log[::-1]}
            write_json(args.out/f'{args.name}_accuracy.json',
                       accuracy(args.name,d,gate,g,p,case,contract,v0,sorted(states.items()),
                                [0,.5,1,2,3,5,10],args.stride))


if __name__ == '__main__':
    main()
