"""Exploratory Burger ablation on every warning-positive episode. No backup execution."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from benchmarks.run import options, worker_inputs
from benchmarks.swept_audit import inputs
from nav_core.mapping import OccupancyGrid
from nav_core.nominal import make_nominal
from nav_core.robots import load_profile
from nav_core.safety import make_filter
from nav_core.safety.swept import command_path, constant_turns
from nav_core.sim import run_episode


def warning(r, fixed_end=False):
    remaining = r['same_end'] if fixed_end else r['after']
    return r['h'] is not None and r['h'] > 0 and not r['fail'] and r['now'] > 0 and remaining == 0


def alternative(gate, z, nominal, plan, fixed_end=False):
    """Use current geometry only. Require strict CBF throughout the replacement."""
    scene = gate.model
    rates = np.linspace(-1., 1., 9)
    durations = np.full(4, .05)
    future = command_path(z, plan, durations)[-1]
    steps = 36 if fixed_end else 40
    if constant_turns(scene.faces, future, rates, steps=steps)[0].any():
        return False, None
    now = constant_turns(scene.faces, z, rates)[0]
    if not now.any():
        return False, None
    for w in rates[np.argsort(np.abs(rates - nominal), kind='stable')]:
        candidate = np.full(4, w)
        if not constant_turns(scene.faces, z, [w], steps=steps+4)[0][0]:
            continue
        path = command_path(z, candidate, durations)
        h = scene.hj_margin(path) - gate.margin_model
        if np.all(h[1:] >= (1.-gate.gamma)*h[:-1]):
            return True, candidate
    return True, None


def rerun(job):
    args, expected, fixed_end = job
    folder, row, case, cfg, _ = args
    p, maps, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    name, method = row['id'], row['method']
    log = json.loads((folder/'trajectories'/f'{name}_{method}.json').read_text())['decisions']
    kind, kw = options(cfg, 'burger', method)
    gate = make_filter(p, kind, v0, **kw)
    spec, robot = maps[case['world']], cfg['robots']['burger']
    grid = None if spec['grid'] is None else OccupancyGrid(*spec['grid'], p.map.resolution)
    planner = make_nominal(p, 'mppi', **cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    alarms, changes = [], []
    def safety(x, u, grid):
        tick = gate.steps
        before = gate.infeasible
        plan = gate(x, u, grid)
        if not changes:
            r = log[tick]
            for actual, key in [(x, 'state'), (np.atleast_1d(u), 'nominal'), (plan.reshape(4, 1), 'commands')]:
                np.testing.assert_allclose(actual, r[key], atol=1e-9, rtol=0)
        if before == gate.infeasible and gate.risk['h_mm'] is not None and gate.risk['h_mm'] > 0:
            alarm, candidate = alternative(gate, gate.to_model(x), float(np.ravel(u)[0]), plan, fixed_end)
            if alarm:
                alarms.append(round(tick*.2, 5))
            if candidate is not None:
                changes.append(round(tick*.2, 5))
                return candidate
        return plan

    ep = run_episode(p, spec['w'], case['start'], np.array(case['goal']), planner, safety=safety,
                     grid=grid, goal_radius=robot['goal_radius'], seed=case['lidar_seed'],
                     noise_std=cfg['noise_std'], t_max=cfg['t_max'])
    if ep.error or not alarms or alarms[0] != expected or (not changes and ep.status != row['status']):
        raise ValueError((name, ep.error, expected, alarms))
    return dict(id=name, original=row['status'], status=ep.status, first_warning=alarms[0],
                warnings=len(alarms), changes=len(changes), first_change=changes[0] if changes else None,
                clearance_mm=round(float(spec['w'].distance(ep.traj[:, :2]).min()-p.footprint_radius)*1000, 4))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    ap.add_argument('method', choices=['M4', 'M5'])
    ap.add_argument('audit', type=Path)
    ap.add_argument('--extension', action='store_true')
    ap.add_argument('--fixed-end', action='store_true', help='compare both paths up to t+2 s')
    ap.add_argument('--workers', type=int, default=4)
    args = ap.parse_args()
    runs = inputs(args.folder, args.method, args.extension)
    logs = {d['id']: d for d in map(json.loads, args.audit.read_text().splitlines())}
    if set(logs) != {r[1]['id'] for r in runs}:
        raise ValueError('incomplete audit')
    jobs = []
    for run in runs:
        row = run[1]
        audit = logs[row['id']]
        if (audit['method'] != args.method or audit['extension'] != args.extension
                or audit['status'] != row['status'] or abs(audit['end']-float(row['time_s'])) > 1e-5):
            raise ValueError('mismatched audit')
        first = next((r['t'] for r in audit['flags'] if warning(r, args.fixed_end)), None)
        if first is not None:
            jobs.append((run, first, args.fixed_end))
    with ProcessPoolExecutor(args.workers) as pool:
        for result in pool.map(rerun, jobs):
            print(json.dumps(result, allow_nan=False), flush=True)
