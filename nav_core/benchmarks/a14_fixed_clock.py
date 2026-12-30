"""Forward-only QBot on a fixed clock with a complete FP32 update per changed map.

10 Hz scans, 20 Hz control, rule C (h(z') >= 0.8 h(z)), start from ell, fixed horizon T = k dt.
A worker thread maps each scan, builds ell and sweeps on the GPU. A control tick never waits: it reads the
field of the current scan or the run stops. Limits as in a13_fixed_clock.py: age 100 ms, response 50 ms.
ideal:   an accepted command acts from the tick on.
delayed: the previous command is held until the decision is ready, rounded up to 1 ms.
Simulated robot. Run from nav_core on an otherwise idle GPU.
"""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import gc
import json
from math import ceil
import os
from pathlib import Path
import subprocess
from time import perf_counter, sleep

import numpy as np

from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal, motion
from benchmarks.a13_fixed_clock import AGE, RESPONSE, Body
from benchmarks.a13_timing import obs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_sweep import controller, inputs, prepare, sha, write_json


def spread(x):
    return [float(np.median(x)), float(np.max(x))] if len(x) else None


def choose(d, q):
    h = q['w']@d.nodes(q['indices']).astype(np.float64)
    good = np.flatnonzero(h[1:] >= .8*h[0])
    return int(good[0]) if len(good) else -1, h


def drive(name, T, pair, gate, g, p, case, contract, phase, delayed):
    cfg = obs.load()['study']
    sensor = ParallelMotion(g, p, case, contract)
    planner = make_nominal(p, 'pursuit')
    goal, radius = np.array(case['goal']), cfg['robots'][p.name]['goal_radius']
    body = Body(p, obs.scene(case)['w'], sensor.start.copy(), np.zeros(p.model.n_control))
    end = int(cfg['t_max']*1000)
    k = int(ceil(T/(pair[0].op.dt*p.units.time)))

    def update(i, target, prev):
        """prev = (map key, buffer). Writes only the other buffer, which no control tick reads any more."""
        t = perf_counter()
        snap = sensor.observe(i, target)
        t1 = perf_counter()
        key, j = prev
        if key != snap.key:
            j = 1-j
            pair[j].seed(snap.plane)
            pair[j].run(k, 3)
        t2 = perf_counter()
        return dict(snap=snap, scan=i, buffer=j, changed=key != snap.key, done=t2,
                    map_ms=1000*(t1-t), solve_ms=1000*(t2-t1))

    def decide(job):
        q = prepare(gate, g, dict(state=body.x.tolist(),
                                  nominal=np.atleast_1d(planner.control(body.x, goal)).tolist()))
        return (q, *choose(pair[job['buffer']], q))

    sensor.captures[0] = body.x.copy()
    for _ in range(3):                      # the t=0 field exists before the clock starts, as in the earlier runs
        job = update(0, 0., (None, 0)) if not sensor.scans else job
        decide(job)
    first = job
    ticks = motion.ol.events(end//100, phase)+[(end, 0, end//100)]
    rows, jobs = [], []
    gap, outcome = np.inf, 'timeout'
    gc.collect()
    gc.disable()
    t0 = perf_counter()+.02
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            task = None
            for ms, query, i in ticks:
                target = t0+ms/1000
                ahead = body.peek(ms)
                sleep(max(0., target-perf_counter()))
                d, flag = body.commit(ms, ahead)
                gap = min(gap, d)
                if flag or np.linalg.norm(body.x[:2]-goal) <= radius:
                    outcome = flag or 'reach'
                    break
                if ms == end:
                    break
                if not query:
                    if task is not None:
                        if not task.done():
                            outcome = 'backlog'
                            break
                        job = task.result()
                    sensor.captures[i] = body.x.copy()
                    task = pool.submit(update, i, target, (job['snap'].key, job['buffer']))
                    continue
                if task is not None:
                    if not task.done():
                        outcome = 'update_pending'
                        break
                    job = task.result()
                    if not jobs or jobs[-1]['scan'] != i:
                        jobs.append(dict(scan=i, key=job['snap'].key, changed=job['changed'], map_ms=job['map_ms'],
                                         solve_ms=job['solve_ms'], ready_ms=1000*(job['done']-t0-i/10)))
                assert job['scan'] == i
                wake = perf_counter()
                try:
                    q, idx, h = decide(job)
                except ValueError as exc:
                    if 'outside' not in str(exc):
                        raise
                    outcome = 'out_of_grid'
                    break
                now = perf_counter()
                row = dict(ms=ms, scan=i, key=job['snap'].key, state=body.x.tolist(), idx=idx, h=float(h[0]),
                           wake_ms=1000*(wake-target), decision_ms=1000*(now-wake),
                           response_ms=1000*(now-target), age_ms=1000*(now-t0-i/10))
                row['status'] = ('expired' if row['age_ms'] > 1000*AGE else 'late' if row['response_ms'] > 1000*RESPONSE
                                 else 'infeasible' if idx < 0 else 'available')
                rows.append(row)
                if row['status'] != 'available':
                    outcome = row['status']
                    break
                body.pending = (ms+(ceil(row['response_ms']) if delayed else 0), np.atleast_1d(q['actions'][idx]))
            if task is not None:
                task.result()
    finally:
        gc.enable()
    new = [j for j in jobs if j['changed']]
    s = dict(case=name, T=T, sweeps=k, phase=phase, delayed=delayed, outcome=outcome, ms=body.ms, gap=gap,
             controls=len(rows), interventions=sum(r['idx'] > 0 for r in rows), scans=len(jobs), updates=len(new),
             map_ms=spread([j['map_ms'] for j in jobs]), solve_ms=spread([j['solve_ms'] for j in new]),
             ready_ms=spread([j['ready_ms'] for j in new]), decision_ms=spread([r['decision_ms'] for r in rows]),
             age_ms=spread([r['age_ms'] for r in rows]), goal_distance=float(np.linalg.norm(body.x[:2]-goal)))
    print(json.dumps(s), flush=True)
    planes = {x.key: x.plane for x, _ in sensor.scans}
    planes[first['snap'].key] = first['snap'].plane
    return dict(summary=s, rows=rows, jobs=jobs, final=body.x.tolist()), planes


def audit(run, planes, d, gate, g, p, goal):
    """Repeat every decision on a fresh solve of its map, and test the chosen control on the converged field."""
    planner = make_nominal(p, 'pursuit')
    qs = [prepare(gate, g, dict(state=r['state'], nominal=np.atleast_1d(
        planner.control(np.array(r['state']), goal)).tolist())) for r in run['rows']]
    out = dict(repeat_errors=0, differ=0, fails_converged=0, unsafe_converged=0)
    for key in {r['key'] for r in run['rows']}:
        mine = [(r, q) for r, q in zip(run['rows'], qs) if r['key'] == key]
        d.seed(planes[key])
        d.run(run['summary']['sweeps'], 3)
        for r, q in mine:
            idx, h = choose(d, q)
            out['repeat_errors'] += idx != r['idx'] or float(h[0]) != r['h']
        d.seed(planes[key])
        for _ in range(900):
            if d.run(32, 2)[-1] <= 2e-6:
                break
        else:
            raise ArithmeticError('no convergence')
        for r, q in mine:
            idx, h = choose(d, q)
            r['ref'] = idx
            out['differ'] += idx != r['idx']
            if r['idx'] >= 0:
                nxt = h[1+r['idx']]
                out['fails_converged'] += bool(nxt < .8*h[0])
                out['unsafe_converged'] += bool(nxt < 0)
    return out


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--name', default='qbot_forward_A04')
    ap.add_argument('--horizons', type=float, nargs='+', default=[5.])
    ap.add_argument('--phases', type=int, nargs='+', default=[40])
    ap.add_argument('--repeats', type=int, default=1)
    ap.add_argument('--waiting', type=Path, help='stop-and-wait record of the same T, phase 40')
    args = ap.parse_args()
    args.out.mkdir(exist_ok=False, parents=True)
    src = Path(__file__).with_name('a14_feedback.cu')
    lib = args.out/'feedback.so'
    subprocess.run(['/usr/local/cuda/bin/nvcc', '-O3', '-arch=sm_86', '--fmad=false', '--ftz=false',
                    '-Xcompiler=-fPIC', '--shared', str(src), '-o', str(lib)], check=True)
    g, c, p, case, contract = inputs(args.name)
    table = []
    with ExitStack() as stack:
        gate = stack.enter_context(controller(p))
        pair = [Resident(lib, c.op, 32) for _ in range(2)]
        for d in pair:
            stack.callback(d.close)
        for rep in range(args.repeats):
            for T in args.horizons:
                for phase in args.phases:
                    for delayed in (False, True):
                        run, planes = drive(args.name, T, pair, gate, g, p, case, contract, phase, delayed)
                        s = run['summary']
                        s['audit'] = audit(run, planes, pair[0], gate, g, p, np.array(case['goal']))
                        if args.waiting and T == 5 and phase == 40 and not delayed:
                            old = json.loads(args.waiting.read_text())
                            s['same_as_waiting'] = (run['final'] == old['final'] and
                                [(r['ms'], r['state'], r['idx']) for r in run['rows']] ==
                                [(r['ms'], r['state'], r['idx']) for r in old['rows']])
                        print(s['audit'], s.get('same_as_waiting'), flush=True)
                        write_json(args.out/f'T{T:g}_p{phase}_{"delayed" if delayed else "ideal"}_{rep}.json', run)
                        table.append(s)
    files = ('a14_fixed_clock.py', 'a14_feedback.py', 'a14_feedback.cu', 'a14_sweep.py', 'a14_sweep.cu', 'a13_fixed_clock.py')
    write_json(args.out/'summary.json', dict(runs=table, sources={f: sha(src.with_name(f)) for f in files},
                                             cpus=sorted(os.sched_getaffinity(0)), threads=os.environ.get('NUMBA_NUM_THREADS')))


if __name__ == '__main__':
    main()
