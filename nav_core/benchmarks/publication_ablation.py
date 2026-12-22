"""Closed-loop intervention on recorded publication ticks. No wall-clock timing claims."""
import argparse
from concurrent.futures import Future
import json
from pathlib import Path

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


class PublicationClock:
    """Offline worker. Only results released before the current scan are observable."""

    def __init__(self, ticks):
        if any(t <= 0 for t in ticks) or ticks != sorted(set(ticks)):
            raise ValueError('publication ticks must be positive and strictly increasing')
        self.ticks = set(ticks)
        self.pending = None
        self.releases = []

    def submit(self, solve):
        if self.pending is not None:
            raise RuntimeError('overlapping jobs on one worker')
        future = Future()
        self.pending = future, solve()
        return future

    def advance(self, k, t):
        if k in self.ticks and self.pending is not None:
            future, result = self.pending
            self.pending = None
            future.set_result(result)
            self.releases.append(k)


def run(schedule, local=False, guard=False):
    experiment = yaml.safe_load((ROOT / 'publications.yaml').read_text())
    cfg = yaml.safe_load((ROOT / 'v1.yaml').read_text())
    profile = load_profile('qbot')
    case = next(c for c in json.loads((ROOT / 'scenarios/qbot_dev.json').read_text())['cases']
                if c['id'] == experiment['case'])
    spec = worlds(profile)[case['world']]
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], profile.map.resolution)
    kind, kw = options(cfg, profile.name, 'M5')
    kw.update(corner_mode='thread', corner_delay='measured', corner_queue='priority',
              corner_warm='active_set', corner_local_cfl=local, monitor=True)
    if guard:
        kw['guard_on_warning'] = True
    gate = make_filter(profile, kind, load_v0(ROBOTS_DIR.parent / profile.base_value), **kw)
    gate.close()
    ticks = experiment['schedules'][schedule]
    gate._corner_pool = clock = PublicationClock(ticks)
    robot = cfg['robots'][profile.name]
    planner = make_nominal(profile, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    rows = []
    previous = 0

    def record(t, x, nominal, commands, *timings):
        nonlocal previous
        rows.append(dict(t=t, state=x.tolist(), nominal=nominal.tolist(), commands=commands.tolist(),
                         infeasible=gate.infeasible-previous, risk=gate.risk, points=gate.corner_point_updates,
                         stale_here=gate.corner_stale_here, guard=getattr(gate, 'guard_active', False)))
        previous = gate.infeasible

    ep = run_episode(profile, spec['w'], case['start'], case['goal'], planner, safety=gate, grid=grid,
                     goal_radius=robot['goal_radius'], seed=case['lidar_seed'], noise_std=cfg['noise_std'],
                     t_max=experiment['ticks']*profile.ctrl_dt, before_scan=clock.advance, on_decision=record)
    published = [k for k in range(1, len(rows)) if rows[k]['points'] != rows[k-1]['points']]
    if ep.error or not set(published).issubset(ticks):
        raise ValueError(f'unexpected publications {published} for {schedule}, status {ep.status} {ep.error}')
    summary = dict(case=case['id'], schedule=schedule, local_cfl=local, guard=guard, published=published,
                   planned=ticks, releases=clock.releases, matched=published == ticks,
                   steps=len(rows), status=ep.status, failures=gate.infeasible,
                   guarded=sum(r['guard'] for r in rows), min_h_mm=min(r['risk']['h_mm'] for r in rows),
                   clearance_m=float(spec['w'].distance(ep.traj[:, :2]).min()-profile.footprint_radius),
                   final_goal_m=float(np.linalg.norm(ep.traj[-1, :2]-case['goal'])))
    return dict(summary=summary, decisions=rows)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--schedule', required=True)
    ap.add_argument('--local-cfl', action='store_true')
    ap.add_argument('--guard', action='store_true')
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    if args.out.exists():
        ap.error('use a fresh output path')
    result = run(args.schedule, args.local_cfl, args.guard)
    with args.out.open('x') as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(result['summary'])
