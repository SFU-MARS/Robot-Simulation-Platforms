"""P2.7. Decision-only (AdaptiveOrdered) feedback on a fixed clock. Simulated robot, never sends a command to hardware.

Same scans, pursuit, step rule, age limit (100 ms), response limit (50 ms) and abort conditions as the complete-field
runs in a12_m9_feedback.py. A control tick computes bounds for one decision instead of reading a published field.
ideal:   an accepted command acts from the tick on, the convention of the earlier runs.
delayed: the previous command is held until the decision is ready, rounded up to 1 ms.
"""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import gc
import os
from math import ceil
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal, motion, propagate
from benchmarks.a13_adaptive import request, scales
from benchmarks.a13_locked import inputs
from benchmarks.a13_policy_replay import ARMS, sources, validate
from benchmarks.a13_timing import (Bounds, controller, digest_array, full_solver, obs, prepare,
                                    read, reference, sha, write_json)

AGE, RESPONSE = .1, .05


class Body:
    """Robot state at integer ms under the applied command and at most one pending switch."""
    def __init__(self, p, world, x, cmd):
        self.p, self.world, self.x, self.cmd = p, world, x, cmd
        self.ms, self.pending = 0, None

    def peek(self, ms):
        x, cmd, t, gap, pending = self.x, self.cmd, self.ms, np.inf, self.pending
        if pending is not None and pending[0] <= ms:
            x, gap, flag = propagate(self.p, self.world, x, cmd, pending[0]-t)
            t, cmd, pending = *pending, None
            if flag:
                return x, cmd, pending, gap, flag
        x, d, flag = propagate(self.p, self.world, x, cmd, ms-t)
        return x, cmd, pending, min(gap, d), flag

    def commit(self, ms, ahead):
        self.x, self.cmd, self.pending, gap, flag = ahead
        self.ms = ms
        return gap, flag


def drive(b, name, gate, g, c, p, case, contract, phase, delayed):
    cfg = obs.load()['study']
    sensor = ParallelMotion(g, p, case, contract)
    planner = make_nominal(p, 'pursuit')
    goal, radius = np.array(case['goal']), cfg['robots'][p.name]['goal_radius']
    body = Body(p, obs.scene(case)['w'], sensor.start.copy(), np.zeros(p.model.n_control))
    end = int(cfg['t_max']*1000)
    schedule, rho = ARMS['AdaptiveOrdered']

    def observe(i, target):
        snap = sensor.observe(i, target)
        return snap, perf_counter()

    def decide(snap):
        z = dict(state=body.x.tolist(), nominal=np.atleast_1d(planner.control(body.x, goal)).tolist())
        return z, request(b, gate, g, snap.plane, z, schedule, rho)
    sensor.captures[0] = body.x.copy()
    first = sensor.observe(0, 0.)
    for _ in range(3):                      # bootstrap before the clock starts, as in the complete-field runs
        decide(first)
    ticks = motion.ol.events(end//100, phase)+[(end, 0, end//100)]
    rows, ready = [], {}
    snap, gap, outcome = first, np.inf, 'timeout'
    gc.collect()
    gc.disable()
    t0 = perf_counter()+.02
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            task = None
            for ms, query, i in ticks:
                target = t0+ms/1000
                ahead = body.peek(ms)       # motion under commands that are already fixed, known before the tick
                sleep(max(0., target-perf_counter()))
                d, flag = body.commit(ms, ahead)
                gap = min(gap, d)
                if flag or np.linalg.norm(body.x[:2]-goal) <= radius:
                    outcome = flag or 'reach'
                    break
                if ms == end:
                    break
                if not query:
                    sensor.captures[i] = body.x.copy()
                    if task is not None and not task.done():
                        outcome = 'mapping_backlog'
                        break
                    task = pool.submit(observe, i, target)
                    continue
                if task is not None:
                    if not task.done():
                        outcome = 'mapping_pending'
                        rows.append(dict(state=body.x.tolist(), tick=ms, scan=i, status=outcome))
                        break
                    snap, done = task.result()
                    ready[i] = 1000*(done-t0-i/10)
                wake = perf_counter()
                row = dict(tick=ms, scan=i, key=snap.key)
                try:
                    z, r = decide(snap)
                except ValueError as exc:
                    if 'outside' not in str(exc):
                        raise
                    outcome = 'out_of_grid'
                    rows.append(dict(row, state=body.x.tolist(), status=outcome))
                    break
                now = perf_counter()
                row.update(**z, result=r, wake_ms=1000*(wake-target), response_ms=1000*(now-target),
                           age_ms=1000*(now-t0-i/10))
                status = ('expired' if row['age_ms'] > 1000*AGE else 'late' if row['response_ms'] > 1000*RESPONSE
                          else 'infeasible' if r['index'] < 0 else 'available')
                rows.append(dict(row, status=status))
                if status != 'available':
                    outcome = status
                    break
                body.pending = (ms+(ceil(row['response_ms']) if delayed else 0), np.array(r['command']))
            if task is not None:
                task.result()
    finally:
        gc.enable()
    slow = motion.ol.Sensor(g, p, case, contract)
    slow.state = lambda t: sensor.captures[round(t*10)]
    planes = {}
    for k, (s, stats) in enumerate(sensor.scans):
        assert slow.observe(k, 0.).key == s.key and slow.scans[-1][1]['map_hash'] == stats['map_hash']
        planes[s.key] = s.plane
    done = [q for q in rows if 'result' in q]
    new = [q for a, q in zip([dict(key=first.key)]+done, done) if a['key'] != q['key']]
    summary = dict(case=name, phase=phase, delayed=delayed, outcome=outcome, ms=body.ms, gap=gap, queries=len(rows),
                   scans=len(sensor.scans), maps=len(planes), interventions=sum(q['result']['index'] > 0 for q in done),
                   map_ms=[float(np.median(list(ready.values()))), max(ready.values())] if ready else None,
                   decision_ms=[float(np.median([q['result']['ms'] for q in done])), max(q['result']['ms'] for q in done)],
                   changed_ms=[float(np.median([q['result']['ms'] for q in new])), max(q['result']['ms'] for q in new)] if new else None,
                   response_ms=max(q['response_ms'] for q in done), age_ms=max(q['age_ms'] for q in done),
                   goal_distance=float(np.linalg.norm(body.x[:2]-goal)))
    print(summary, flush=True)
    return dict(summary=summary, rows=rows, final=body.x.tolist(), ready=ready), planes


def audit(args, c, p, g, gate, runs, planes, fields):
    """Every decision against an independent complete solve of its map."""
    seen = {}
    for run in runs:
        for q in run['rows']:
            if 'result' not in q:
                continue
            tag = (q['key'], tuple(q['state']), tuple(q['nominal']))
            if tag not in seen:
                if q['key'] not in fields:
                    plane = planes[q['key']]
                    ell = np.broadcast_to(plane[:, :, None, None], c.op.shape).copy()
                    with full_solver(args, c, p, 0., ell)[0] as full:
                        _, w, stats = full.update(plane)
                    assert stats['final']['residual_F'] <= 1e-10 and np.max(w-ell) <= 0
                    fields[q['key']] = w
                z = prepare(gate, g, q)
                seen[tag] = (z, *reference(gate, g, fields[q['key']], q, z))
            z, idx, slack, cost = seen[tag]
            validate(q['result'], z, scales(gate), idx, slack, cost, 0)
            q['ref'] = idx
    return len(seen)


if __name__ == '__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('out', 'library', 'two', 'live'):
        ap.add_argument('--'+flag, type=Path, required=True)
    ap.add_argument('--cases', nargs='+', default=['burger_A09', 'burger_A15'])
    ap.add_argument('--phases', type=int, nargs='+', default=[40, 47])
    ap.add_argument('--repeats', type=int, default=5)
    args = ap.parse_args()
    if not __debug__:
        raise ValueError('enable assertions')
    args.out.mkdir(exist_ok=False, parents=True)
    table = []
    for name in args.cases:
        g, c, p, case, contract = inputs(name)
        runs, planes, fields = [], {}, {}
        with controller(p) as gate:
            for rep in range(args.repeats):
                for phase in args.phases:
                    for delayed in (False, True):
                        with closing(Bounds(args.library, c.op)) as b:
                            run, new = drive(b, name, gate, g, c, p, case, contract, phase, delayed)
                        planes.update(new)
                        runs.append(run)
                write_json(args.out/(name+'.json'), dict(runs=runs, audited=False))
            old = read(args.live/(name+'_4.json'))
            for run in runs:
                s = run['summary']
                if s['phase'] == 40 and not s['delayed']:
                    n = len(run['rows'])
                    s['same_as_waiting'] = bool(n == len(old['queries']) and run['final'] == old['final'])
                    s['prefix_of_waiting'] = all(a['state'] == q['state'] for a, q in zip(run['rows'], old['queries']))
            checked = audit(args, c, p, g, gate, runs, planes, fields)
        print(name, 'decisions checked', checked, 'complete solves', len(fields), flush=True)
        write_json(args.out/(name+'.json'), dict(runs=runs, audited=True, checked=checked, solves=len(fields)))
        table += [r['summary'] for r in runs]
    src = sources(args.library)
    src[Path(__file__).name] = sha(Path(__file__))
    write_json(args.out/'summary.json', dict(runs=table, sources=src, cpus=sorted(os.sched_getaffinity(0)),
                                             threads=os.environ.get('NUMBA_NUM_THREADS')))
