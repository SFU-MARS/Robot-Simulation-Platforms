"""An obstacle that the LiDAR cannot see until a given scan: previous field alone against previous field + new primitive.
Closed loop on the fixed clock, forward-only QBot, pursuit (ignores the map), detection from the simulated LiDAR.

--make   For every held-out scene the box that pursuit hits first is hidden. Rays that hit it first give no return, so
         its area stays unknown. It is revealed at the last scan at which a robot filtered with the exact field of the
         other walls still has J >= --value cm at the first control after that scan (4 cm grid, exact geometry).
arms     prev_N<n>  n sweeps per scan from min(ell, previous field), also when the map did not change
         cap_N<n>   the same, and wall segments fitted to the hits of newly occupied cells add the values of
                    a14_capsule.py
A frame whose map update was slow gets fewer sweeps, so that the field is ready READY ms after the scan (at least 8).
Rule: 4 cm margin, else the largest h(z'), also if it is not positive (counted as recovery), so a run ends by reaching
the goal, by collision, by a missed deadline or --after seconds after the reveal. Simulated robot. Run from nav_core.
"""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from copy import copy
import ctypes as ct
from dataclasses import replace
import gc
import json
from math import ceil
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks.a12_frontend import Rays
from benchmarks.a12_m9_feedback import ParallelMotion
from benchmarks.a12_nav_pilot import make_nominal, motion, propagate
from benchmarks.a13_fixed_clock import AGE, RESPONSE, Body
from benchmarks.a13_timing import obs
from benchmarks.a14_capsule import Capsules
from benchmarks.a14_cases import reuse, scene_inputs
from benchmarks.a14_feedback import Resident
from benchmarks.a14_fixed_clock import spread
from benchmarks.a14_sweep import controller, prepare, sha, write_json
from nav_core.mapping import OCCUPIED
from nav_core.sim.world import World


READY = 37.                                                 # ms after the scan; the first control is at 40


def pick(h, e):
    """(candidate, kind). The nominal control is candidate 0."""
    good = np.flatnonzero(h[1:]-e >= .8*(h[0]-e))
    if len(good):
        return int(good[0]), 'rule'
    k = int(np.argmax(h[1:]))
    return k, 'fallback' if h[1+k] > 0 else 'recovery'


class HiddenRays:
    def __init__(self, world, hidden):
        self.all, self.others = Rays(world), Rays(World([b for i, b in enumerate(world.boxes) if i != hidden]))
        self.blind = True

    def raycast(self, pos, phis, limit):
        r = self.all.raycast(pos, phis, limit)
        if self.blind:
            r = np.where(r < self.others.raycast(pos, phis, limit), np.nan, r)
        self.last = pos, phis, r
        return r


class Sensor(ParallelMotion):
    def __init__(self, g, p, case, event):
        super().__init__(g, p, case, 'a14_popup')
        self.world, self.reveal = HiddenRays(obs.scene(case)['w'], event['box']), event['scan']

    def observe(self, i, target):
        self.world.blind = i < self.reveal
        self.before = None if self.cache.mask is None else self.cache.mask
        return super().observe(i, target)


def split(P, tol):
    """Douglas-Peucker: index pairs of straight runs."""
    todo, out = [(0, len(P)-1)], []
    while todo:
        i, j = todo.pop()
        d = P[j]-P[i]
        n = np.hypot(*d)
        if j-i > 1:
            q = P[i+1:j]-P[i]
            off = np.abs(d[0]*q[:, 1]-d[1]*q[:, 0])/n if n > 1e-9 else np.hypot(*q.T)
            k = int(np.argmax(off))
            if off[k] > tol:
                todo += [(i, i+1+k), (i+1+k, j)]
                continue
        out.append((i, j))
    return out


def new_segments(sensor, tol=.01, gap=.12):
    """Wall segments (a, b, slack) in metres seen in the last scan that contain newly occupied cells. The ends are hits.
    slack: largest distance of the segment from the occupied cells."""
    occ, mask = sensor.occ, sensor.cache.mask
    pos, phi, r = sensor.world.last
    ok = np.isfinite(r) & (r < sensor.p.sensor.range)
    P = pos+r[ok, None]*np.column_stack((np.cos(phi[ok]), np.sin(phi[ok])))
    if not len(P):
        return None
    i, j, inside = occ.world_to_cell(P)
    P, i, j = P[inside], i[inside], j[inside]
    new = mask[i, j] & ~sensor.before[i, j] if sensor.before is not None else mask[i, j]
    if not new.any():
        return None
    cut = np.flatnonzero(np.hypot(*(np.roll(P, -1, 0)-P).T) > gap)+1
    k = cut[0] % len(P) if len(cut) else 0
    P, new = np.roll(P, -k, 0), np.roll(new, -k)
    cut = np.r_[0, np.sort((cut-k) % len(P)), len(P)]
    out = []
    for lo, hi in zip(cut[:-1], cut[1:]):
        if hi > lo and new[lo:hi].any():
            out += [(P[lo+a], P[lo+b]) for a, b in split(P[lo:hi], tol) if new[lo+a:lo+b+1].any()]
    a, b = (np.array(v) for v in zip(*out))
    t = np.linspace(0, 1, 25)[None, :, None]
    Q = a[:, None]*(1-t)+b[:, None]*t
    cells = np.argwhere(mask)
    lo, hi = Q.min((0, 1))-.2, Q.max((0, 1))+.2
    C = occ.origin+(cells[:, ::-1]+.5)*occ.res
    C = C[((C >= lo) & (C <= hi)).all(1)]
    d = np.maximum(np.abs(Q[:, :, None]-C)-occ.res/2, 0)
    return a, b, np.hypot(d[..., 0], d[..., 1]).min(2).max(1)


def make(case, lib, value):
    """Hidden box and reveal scan, from exact geometry only."""
    g, op, p, _, _ = scene_inputs(case, (2, 1, 1))
    L, e, boxes = p.units.length, .04/p.units.length, obs.scene(case)['w'].boxes
    planner, goal = make_nominal(p, 'pursuit'), np.array(case['goal'])
    world, x = World(boxes), np.array(case['start'], float)
    hit = None
    for _ in range(600):                                    # pursuit alone
        x, _, flag = propagate(p, world, x, np.atleast_1d(planner.control(x, goal)), 50)
        if flag or np.linalg.norm(x[:2]-goal) < .2:
            hit = flag
            break
    if not hit:
        return None
    box = int(np.argmin([b.distance(x[None, :2])[0] for b in boxes]))
    if box >= len(case['boxes']):
        return None
    xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
    F = []
    d = Resident(lib, op, 32)
    try:
        for bs in ([b for i, b in enumerate(boxes) if i != box], boxes):
            d.seed(((np.min([b.distance(xy) for b in bs], 0)-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32))
            d.run(ceil(15/(op.dt*p.units.time)), 3)
            F.append(d.field().reshape(-1))
    finally:
        d.close()
    x, values = np.array(case['start'], float), []
    with controller(p) as gate:
        cmd = np.zeros(p.model.n_control)
        for n in range(600):                                # controls at 40, 90, 140, ... ms
            x, _, flag = propagate(p, world, x, cmd, 50 if n else 40)
            if flag or np.linalg.norm(x[:2]-goal) < .2:
                break
            try:
                q = prepare(gate, g, dict(state=x.tolist(), nominal=np.atleast_1d(planner.control(x, goal)).tolist()))
            except ValueError:
                break
            h = [q['w']@f[q['indices']].astype(float) for f in F]
            values.append(float(h[1][0]*L*100))
            cmd = np.atleast_1d(q['actions'][pick(h[0], e)[0]])
    first = np.array(values[::2])                           # the first control after each scan
    low = np.flatnonzero(first < value)
    if not flag or not len(low) or low[0] < 4:
        return None
    return dict(case=case['id'], box=box, scan=int(low[0]-1), value_cm=float(first[low[0]-1]), next_cm=float(first[low[0]]))


def drive(case, event, arm, pair, caps, g, p, phase, after):
    cfg = obs.load()['study']
    n, L = int(arm.split('_N')[1]), p.units.length
    e, first_run = .04/L, int(ceil(10/(pair[0].op.dt*p.units.time)))
    sensor, planner = Sensor(g, p, case, event), make_nominal(p, 'pursuit')
    goal, radius = np.array(case['goal']), cfg['robots'][p.name]['goal_radius']
    body = Body(p, obs.scene(case)['w'], sensor.start.copy(), np.zeros(p.model.n_control))
    end = int(1000*(event['scan']/10+after))
    jobs, rows = [], []
    with controller(p) as gate:
        def update(i, target, prev):
            t = [perf_counter()]
            snap = sensor.observe(i, target)
            t.append(perf_counter())
            key, j = prev
            seg = new_segments(sensor) if arm.startswith('cap') and key != snap.key else None
            t.append(perf_counter())
            j = 1-j
            pair[j].seed(snap.plane)
            if key is not None:
                reuse(pair[j], pair[1-j])
            if seg is not None and key is not None:
                caps.add(pair[j], *seg)
            t.append(perf_counter())
            m = first_run if key is None else n
            if key is not None and target:
                m = min(n, max(8, int((READY-1000*(t[-1]-target))/per_sweep)))
            pair[j].run(m, 3)
            t.append(perf_counter())
            return dict(key=snap.key, scan=i, buffer=j, sweeps=m, changed=key != snap.key, done=t[-1], segments=0 if seg is None else len(seg[0]),
                        slack=0. if seg is None else float(seg[2].max()), start=1000*(t[0]-target), ms=(1000*np.diff(t)).tolist())

        def decide(job):
            q = prepare(gate, g, dict(state=body.x.tolist(), nominal=np.atleast_1d(planner.control(body.x, goal)).tolist()))
            h = q['w']@pair[job['buffer']].nodes(q['indices']).astype(np.float64)
            k, kind = pick(h, e)
            return np.atleast_1d(q['actions'][k]), k, kind, h

        sensor.captures[0] = body.x.copy()
        job = update(0, 0., (None, 0))                       # before the clock starts
        for _ in range(3):
            decide(job)
        if caps:                                             # warm the placement path
            pair[1].seed(np.ones(pair[1].op.shape[:2], np.float32))
            caps.add(pair[0 if job['buffer'] else 1], np.zeros((1, 2)), np.array([[.3, 0.]]))
        pair[1-job['buffer']].seed(np.ones(pair[0].op.shape[:2], np.float32))
        t = perf_counter()
        pair[1-job['buffer']].run(n, 3)
        per_sweep = 1000*(perf_counter()-t)/n
        ticks = motion.ol.events(end//100, phase)+[(end, 0, end//100)]
        future = {}

        def predict(m):
            b = copy(body)
            for ms, query, _ in ticks[m:]:
                future[ms] = b.peek(ms)
                if b.commit(ms, future[ms])[1] or query:
                    break
        predict(0)
        gap, outcome, task = np.inf, 'window', None
        gc.collect()
        gc.disable()
        t0 = perf_counter()+.02
        try:
            with ThreadPoolExecutor(max_workers=1) as pool:
                for m, (ms, query, i) in enumerate(ticks):
                    target = t0+ms/1000
                    sleep(max(0., target-perf_counter()))
                    d, flag = body.commit(ms, future.pop(ms))
                    gap = min(gap, d) if i >= event['scan'] else gap
                    if flag or np.linalg.norm(body.x[:2]-goal) <= radius:
                        outcome = flag or 'reach'
                        break
                    if ms == end:
                        break
                    if task is not None:
                        if not task.done():
                            outcome = 'update_pending' if query else 'backlog'
                            break
                        job = task.result()
                    if not query:
                        sensor.captures[i] = body.x.copy()
                        task = pool.submit(update, i, target, (job['key'], job['buffer']))
                        continue
                    if not jobs or jobs[-1]['scan'] != i:
                        jobs.append(dict({k: v for k, v in job.items() if k not in ('done', 'key')}, ready_ms=1000*(job['done']-t0-i/10)))
                    try:
                        cmd, k, kind, h = decide(job)
                    except ValueError as exc:
                        if 'outside' not in str(exc):
                            raise
                        outcome = 'out_of_grid'
                        break
                    now = perf_counter()
                    rows.append(dict(ms=ms, scan=i, state=body.x.tolist(), idx=k, kind=kind, h=float(h[0]*L), next=float(h[1+k]*L),
                                     cmd=cmd.tolist(), response_ms=1000*(now-target), age_ms=1000*(now-t0-i/10)))
                    if rows[-1]['age_ms'] > 1000*AGE or rows[-1]['response_ms'] > 1000*RESPONSE:
                        outcome = 'late'
                        break
                    body.pending = (ms+ceil(rows[-1]['response_ms']), cmd)
                    predict(m+1)
                if task is not None:
                    task.result()
        finally:
            gc.enable()
    seen = [r for r in rows if r['scan'] >= event['scan']]
    at = [j for j in jobs if j['scan'] == event['scan']]
    s = dict(case=case['id'], arm=arm, outcome=outcome, ms=body.ms, reveal_ms=100*event['scan'], gap=gap if np.isfinite(gap) else None,
             cut=[j['sweeps'] for j in jobs[1:] if j['sweeps'] < n], controls=len(rows),
             interventions=sum(r['idx'] > 0 for r in seen), before=sum(r['idx'] > 0 for r in rows)-sum(r['idx'] > 0 for r in seen),
             fallback=sum(r['kind'] == 'fallback' for r in seen), recovery=sum(r['kind'] == 'recovery' for r in seen),
             first=next((r['ms']-100*event['scan'] for r in seen if r['idx'] > 0), None),
             ready_ms=spread([j['ready_ms'] for j in jobs]), response_ms=spread([r['response_ms'] for r in rows]),
             reveal_job=at[0] if at else None, segments=max((j['segments'] for j in jobs), default=0),
             detect_ms=spread([j['ms'][1] for j in jobs if j['segments']] or [0.]),
             start_ms=spread([j['ms'][2] for j in jobs if j['segments']] or [0.]))
    return dict(summary=s, event=event, rows=rows, jobs=jobs)


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--lib', type=Path, required=True, help='built from a14_starts.cu')
    ap.add_argument('--scenes', type=Path, required=True)
    ap.add_argument('--cases', nargs='+', required=True)
    ap.add_argument('--make', action='store_true')
    ap.add_argument('--value', type=float, default=8., help='J in cm at the reveal')
    ap.add_argument('--events', type=Path)
    ap.add_argument('--arms', nargs='+', default=[])
    ap.add_argument('--refine', type=int, nargs=3, default=(2, 1, 1), metavar=('XY', 'THETA', 'V'))
    ap.add_argument('--map-res', type=float, default=.02)
    ap.add_argument('--phase', type=int, default=40)
    ap.add_argument('--after', type=float, default=8.)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cases = {c['id']: c for c in json.loads(args.scenes.read_text())['cases']}
    if args.make:
        for name in args.cases:
            ev = make(cases[name], args.lib, args.value)
            print(name, ev, flush=True)
            if ev:
                write_json(args.out/f'{name}.json', ev)
        return
    for name in args.cases:
        case, event = cases[name], json.loads((args.events/f'{name}.json').read_text())
        g, op, p, v0, _ = scene_inputs(case, tuple(args.refine))
        p = replace(p, map=replace(p.map, resolution=args.map_res))
        with ExitStack() as stack:
            pair = [Resident(args.lib, op, 32) for _ in range(2)]
            for d in pair:
                stack.callback(d.close)
            caps = None
            if any(a.startswith('cap') for a in args.arms):
                caps = Capsules(args.lib, g, op, p, v0.dynamics_params)
                stack.callback(caps.close)
            for arm in args.arms:
                run = drive(case, event, arm, pair, caps if arm.startswith('cap') else None, g, p, args.phase, args.after)
                run['source'] = sha(Path(__file__))
                print(json.dumps(run['summary']), flush=True)
                write_json(args.out/f'{name}_{arm}.json', run)


if __name__ == '__main__':
    main()
