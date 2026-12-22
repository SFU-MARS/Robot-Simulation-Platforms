"""Causal MPPI soft-distance ablation. Re-run every episode crossing the same stall rule."""
import argparse
from collections import deque
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options, worker_inputs
from benchmarks.scenarios import ROOT, digest
from benchmarks.study_report import check_pairs
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import load_profile, ROBOTS_DIR
from nav_core.safety import make_filter
from nav_core.sim import run_episode


class Stall:
    """QBot at 10 Hz. React for one 3 s planning horizon, then refill the history."""
    def __init__(self):
        self.xy = deque(maxlen=50)
        self.modified = deque(maxlen=50)
        self.until = 0
        self.margin = .08
        self.events = []

    def before(self, tick, xy):
        if tick < self.until:
            return self.margin
        if len(self.xy) == 50 and np.linalg.norm(np.vstack([*self.xy, xy])-self.xy[0], axis=1).max() <= .05:
            self.margin = .12 if sum(self.modified) >= 25 else .04
            self.events.append([tick, self.margin])
            self.until = tick + 30
            self.xy.clear()
            self.modified.clear()
            return self.margin
        return .08

    def after(self, tick, xy, changed):
        if tick >= self.until:
            self.xy.append(np.array(xy, copy=True))
            self.modified.append(changed)


def first(rows):
    monitor = Stall()
    for i, r in enumerate(rows):
        monitor.before(i, r['state'][:2])
        if monitor.events:
            return monitor.events[0]
        monitor.after(i, r['state'][:2], r['modified'])
    return None


def jobs(folder, method, split, original_fit=False):
    p = load_profile('qbot')
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    path = ROOT/'scenarios'/f'qbot_{split}.json'
    data = json.loads(path.read_text())
    if method != 'M0' and not original_fit:
        cfg['safety']['face_tol_cells'] = 1.
    resolved = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    selected = resolved.pop('selected')[method]
    meta = json.loads((folder/'metadata.json').read_text())
    if (resolved != dict(cfg, robot='qbot', nominal='mppi', split=split, effective_sensing_range=p.sensor.range)
            or selected != list(options(cfg, 'qbot', method)) or meta['manifest_sha256'] != digest(path)
            or meta['v0_sha256'] != digest(ROBOTS_DIR.parent/p.base_value)
            or json.loads((folder/'scenarios.json').read_text()) != data):
        raise ValueError(f'unmatched QBot baseline {folder}')
    with (folder/'episodes.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['method'] == method]
    check_pairs(rows, data['cases'], [method])
    cases = {c['id']:c for c in data['cases']}
    for r in rows:
        name = r['id']
        file = folder/'trajectories'/f'{name}_{method}.json'
        change = first(json.loads(file.read_text())['decisions'])
        if change is not None:
            yield file, r, cases[name], cfg, change


def replay(job):
    file, row, case, cfg, change = job
    p, maps, v0 = worker_inputs('qbot', load_profile('qbot').sensor.range)
    log = json.loads(file.read_text())['decisions']
    kind, kw = options(cfg, 'qbot', row['method'])
    gate = make_filter(p, kind, v0, **kw)
    spec, robot = maps[case['world']], cfg['robots']['qbot']
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], p.map.resolution)
    mppi = make_nominal(p, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    monitor = Stall()
    tick = 0

    class Adaptive:
        def control(self, x, goal, grid):
            if tick <= change[0]:
                np.testing.assert_allclose(x, log[tick]['state'], atol=1e-9, rtol=0)
            mppi.margin = monitor.before(tick, x[:2])
            return mppi.control(x, goal, grid)

    def record(t, x, u, us, *timings):
        nonlocal tick
        if tick < change[0]:
            np.testing.assert_allclose(us, log[tick]['commands'], atol=1e-9, rtol=0)
            np.testing.assert_allclose(u, log[tick]['nominal'], atol=1e-9, rtol=0)
        monitor.after(tick, x[:2], bool((np.linalg.norm((us-u)/p.model.u_high, axis=1) > 1e-9).any()))
        tick += 1

    ep = run_episode(p, spec['w'], case['start'], np.array(case['goal']), Adaptive(), safety=gate,
                     grid=grid, goal_radius=robot['goal_radius'], seed=case['lidar_seed'],
                     noise_std=cfg['noise_std'], t_max=cfg['t_max'], on_decision=record)
    if ep.error or not monitor.events or monitor.events[0] != change:
        raise ValueError((row['id'], ep.error, change, monitor.events))
    return dict(id=row['id'], method=row['method'], prior=row['status'], status=ep.status,
                t=round(ep.t, 4), changes=monitor.events,
                clearance_mm=round(float(spec['w'].distance(ep.traj[:, :2]).min()-p.footprint_radius)*1000, 4))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    ap.add_argument('method', choices=['M0', 'M4', 'M5'])
    ap.add_argument('--split', choices=['test', 'dev'], default='test')
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--original-fit', action='store_true', help='use the original 1.5-cell fit for M4/M5')
    a = ap.parse_args()
    todo = list(jobs(a.folder, a.method, a.split, a.original_fit))
    with ProcessPoolExecutor(a.workers) as pool:
        for r in pool.map(replay, todo):
            print(json.dumps(r, allow_nan=False), flush=True)
