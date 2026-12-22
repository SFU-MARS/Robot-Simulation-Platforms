"""Paced development episodes with one real background worker, no artificial solve delay."""
import argparse
import json
from pathlib import Path
from time import perf_counter, sleep

import numpy as np
import yaml

from benchmarks.run import options
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.sim import run_episode


def paced(profile, v0, case, duration, local_cfl=False, warmup=False, queue='priority'):
    cfg = yaml.safe_load((ROOT / 'v1.yaml').read_text())
    robot = cfg['robots'][profile.name]
    spec = worlds(profile)[case['world']]
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], profile.map.resolution)
    kind, kw = options(cfg, profile.name, 'M5')
    kw.update(corner_mode='thread', corner_delay='measured', corner_queue=queue,
              corner_warm='active_set', corner_local_cfl=local_cfl, monitor=True)
    gate = make_filter(profile, kind, v0, **kw)
    planner = make_nominal(profile, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    dt = profile.ctrl_dt
    rows = []
    origin = release = start = 0.
    stale = failures = 0

    def pace(k, t):
        nonlocal origin, release, start
        if k == 0:
            origin = perf_counter()
        release = origin + k * dt
        wait = release - perf_counter()
        if wait > 0:
            sleep(wait)
        start = perf_counter()

    def record(t, x, u, us, mapping, planning, filtering):
        nonlocal stale, failures
        end = perf_counter()
        rows.append(dict(t=t, state=x.tolist(), nominal=u.tolist(), commands=us.tolist(),
                         response_ms=(end-release)*1000, work_ms=(end-start)*1000,
                         missed=end > release + dt, mapping_s=mapping, planning_s=planning,
                         filter_s=filtering, stale=gate.corner_stale-stale, stale_here=gate.corner_stale_here,
                         started=gate.corner_solves,
                         promoted_points=gate.corner_point_updates, promoted_s=gate.corner_seconds,
                         infeasible=gate.infeasible-failures, risk=gate.risk))
        stale, failures = gate.corner_stale, gate.infeasible

    try:
        ep = run_episode(profile, spec['w'], case['start'], case['goal'], planner, safety=gate, grid=grid,
                         goal_radius=robot['goal_radius'], seed=case['lidar_seed'], noise_std=cfg['noise_std'],
                         t_max=duration, before_scan=pace, on_decision=record)
        if ep.error or not rows:
            raise RuntimeError(ep.error or 'empty episode')
        if warmup:
            for slot in gate._slots:
                if slot['job'] and 'future' in slot['job']:
                    slot['job']['future'].result()  # surface compilation errors outside the measured episode
    finally:
        gate.close()
    response = [r['response_ms'] for r in rows]
    summary = dict(case=case['id'], local_cfl=local_cfl, queue=queue, status=ep.status, period_ms=1000*dt,
                   decisions=len(rows), p95_ms=float(np.percentile(response, 95)), max_ms=max(response),
                   missed=sum(r['missed'] for r in rows), started=gate.corner_solves,
                   promoted_points=gate.corner_point_updates, promoted_s=gate.corner_seconds,
                   stale_ticks=sum(r['stale'] > 0 for r in rows),
                   stale_here_ticks=sum(r['stale_here'] > 0 for r in rows), infeasible=gate.infeasible,
                   warned=sum(r['risk']['warning'] for r in rows))
    return dict(summary=summary, decisions=rows)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robot', choices=['burger', 'qbot'], default='qbot')
    ap.add_argument('--indices', type=int, nargs='+', default=[21, 1, 17])
    ap.add_argument('--queue', choices=['fifo', 'priority', 'deadline'], default='priority')
    ap.add_argument('--global-only', action='store_true')
    ap.add_argument('--seconds', type=float, default=10.)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    p = load_profile(args.robot)
    cases = json.loads((ROOT / f'scenarios/{p.name}_dev.json').read_text())['cases']
    if args.seconds < p.ctrl_dt or any(i < 0 or i >= len(cases) for i in args.indices):
        ap.error('expected at least one period and valid dev indices')
    args.out.mkdir(parents=True, exist_ok=False)
    asset = load_v0(ROBOTS_DIR.parent / p.base_value)
    paced(p, asset, cases[args.indices[0]], p.ctrl_dt, warmup=True, queue=args.queue)
    for j, i in enumerate(args.indices):
        flags = [True, False] if j % 2 else [False, True]
        for flag in ([False] if args.global_only else flags):
            result = paced(p, asset, cases[i], args.seconds, local_cfl=flag, queue=args.queue)
            path = args.out / (cases[i]['id'] + ('_local.json' if flag else '_global.json'))
            path.write_text(json.dumps(result, indent=2, allow_nan=False))
            print(result['summary'], flush=True)
