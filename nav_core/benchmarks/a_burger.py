"""Offline Burger impact audit. Never give ground truth to the filter."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np

from benchmarks.a_scenarios import load, load_profile, scene
from benchmarks.a_sync import config, inputs, run_one
from benchmarks.run import options, worker_inputs
from nav_core.mapping import OccupancyGrid
from nav_core.safety import make_filter
from nav_core.nominal import make_nominal
from nav_core.sim.loop import run_episode, unicycle_step


def circles(p, w, states):
    """Clearance lower bound for both forever-held maximum turns, right then left."""
    r = p.model.v/p.model.w_max
    normal = r*np.column_stack((-np.sin(states[:, 2]), np.cos(states[:, 2])))
    # The physical footprint radius exceeds the turn radius for Burger, so this
    # disk test is exact for the swept footprint of an entire circle.
    if r > p.footprint_radius:
        raise ValueError('turning annulus has a hole')
    return np.column_stack([w.distance(states[:, :2]+s*normal)-p.footprint_radius-r for s in (-1,1)])


def alternative(gate, p, x, commands):
    dt = p.ctrl_dt/gate.n_sub
    scale = 1000*gate.units.length
    path = [np.asarray(x)]
    for cmd in commands:
        path.append(unicycle_step(path[-1], p.model.v, float(cmd), dt))
    z = np.asarray([gate.to_model(state) for state in path])
    h = (gate.model.hj_margin(z)-gate.margin_model)*scale
    slack = h[1:]-(1-gate.gamma)*h[:-1]
    return dict(h_mm=h.tolist(), slack_mm=slack.tolist())


def replay(p, case, trace, k, cfg, omega):
    """Rebuild the online map and FIFO queue up to the last physical orbit opportunity."""
    _, _, v0 = worker_inputs(p.name, p.sensor.range)
    spec = scene(case)
    grid = OccupancyGrid(*spec['grid'], p.map.resolution)
    kind, kw = options(cfg, p.name, 'M5')
    gate = make_filter(p, kind, v0, **kw)
    s = p.sensor
    angles = np.arange(s.n_rays)*s.fov/s.n_rays
    old = None
    for d in trace['decisions'][:k+1]:
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], pose[2]+angles, s.range)
        grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
        if gate.steps:
            old = gate.model
        u = gate(x, np.array(d['nominal']), grid)
        bounded = np.clip(np.asarray(u).reshape(-1, 1), p.model.u_low, p.model.u_high)
        if not np.array_equal(bounded, d['commands']) or abs(gate.risk['h_mm']-d['risk']['h_mm'])>1e-7:
            raise ValueError(('delayed replay diverged',case['id'],d['t'],u,d['commands'],gate.risk,d['risk']))
    action = np.asarray(d['commands']).ravel()
    return dict(stale_here=int(gate.corner_stale_here), geometry=gate.geometry_audit(x, old),
                executed_w=action.tolist(), executed=alternative(gate,p,x,action),
                orbit=alternative(gate,p,x,np.full(gate.n_sub,omega)))


def turn_probe(p, case, ctrl, trace, k, cfg, omega, periods):
    """Offline counterfactual. Force a fixed turn, then return to the actual closed loop."""
    spec = scene(case)
    grid = OccupancyGrid(*spec['grid'], p.map.resolution)
    _, _, v0 = worker_inputs(p.name, p.sensor.range)
    kind, kw = options(cfg, p.name, 'M5')
    gate = make_filter(p, kind, v0, **kw)
    robot = cfg['robots'][p.name]
    args = {} if ctrl == 'pursuit' else dict(cfg['mppi'], seed=case['mppi_seed'], margin=robot['mppi_margin'])
    planner = make_nominal(p, ctrl, **args)
    tick = 0

    def intervene(x, nominal, grid):
        nonlocal tick
        us = gate(x, nominal, grid)
        i = tick
        tick += 1
        if i <= k:
            d = trace['decisions'][i]
            if (not np.array_equal(d['state'], x) or not np.array_equal(d['nominal'], np.atleast_1d(nominal))
                    or not np.array_equal(d['commands'], np.asarray(us).reshape(-1, 1))):
                raise ValueError('common prefix changed before intervention')
        return np.full_like(us, omega) if k <= i < k+periods else us

    ep = run_episode(p, spec['w'], case['start'], case['goal'], planner, safety=intervene, grid=grid,
                     t_max=cfg['t_max'], goal_radius=robot['goal_radius'], seed=case['lidar_seed'],
                     noise_std=cfg['noise_std'])
    if tick <= k or ep.error:
        raise ValueError('intervention failed')
    return dict(status=ep.status, time_s=ep.t, min_clearance_mm=float(
        (spec['w'].distance(ep.traj[:, :2]).min()-p.footprint_radius)*1000))


def analyze(task):
    root, case, row, cfg, design = task
    p = load_profile(case['robot'])
    w = scene(case)['w']
    ctrl = row['controller']
    filename = Path(ctrl)/(case['id']+'_M5.json')
    base = json.loads((root/filename).read_text())
    ds = base['decisions']
    clear = circles(p, w, np.asarray([d['state'] for d in ds]))
    k = int(np.flatnonzero(clear.max(axis=1)>1e-9)[-1])
    if k+1 == len(ds):
        raise ValueError('no complete subsequent period')
    omega = float(p.model.w_max*(2*clear[k].argmax()-1))
    audit = replay(p, case, base, k, cfg, omega)
    audit['one_period'] = turn_probe(p, case, ctrl, base, k, cfg, omega, 1)
    periods = int(np.ceil(np.pi/(2*p.ctrl_dt*p.model.w_max)))
    audit['quarter_turn'] = turn_probe(p, case, ctrl, base, k, cfg, omega, periods)
    result = run_one((case, ctrl, root/'burger_audit/sync', config(dict(study=cfg)), design))
    sync = json.loads((root/'burger_audit/sync'/filename).read_text())
    split = next((d['t'] for d,e in zip(ds,sync['decisions']) if d['commands']!=e['commands']),None)
    if split is None and base['trajectory'] != sync['trajectory']:
        raise ValueError('paths differ before action split')
    return dict(id=case['id'], controller=ctrl, last_orbit_s=round(ds[k]['t'],8),
                orbit_w=omega, orbit_clearance_mm=float(clear[k].max()*1000),
                next_clearance_mm=float(clear[k+1].max()*1000), h_mm=ds[k]['risk']['h_mm'],
                failed_substeps=ds[k]['infeasible'], trap=row['M5']['trap_kind'],
                trap_s=row['M5']['t_physical_trap'], intervention_s=row['M5']['t_first_intervention'],
                infeasible_s=row['M5']['t_first_infeasible'], collision_s=row['M5']['time_s'],
                sync_status=result['status'], sync_time_s=result['time_s'], sync_solves=result['corner_solves'],
                sync_unconverged=result['corner_unconverged'], sync_split_s=split, **audit)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('--workers', type=int, default=3)
    args = ap.parse_args()
    data = load()
    cases = {c['id']:c for c in data['cases']}
    rows = json.loads((args.root/'a2.json').read_text())['records']
    tasks = [(args.root, cases[r['id']], r, data['study'], data['design']) for r in rows
             if r['robot']=='burger' and r['geometry']=='L' and r['M5']['status']=='collision']
    # Use a separate folder from the QBot run for the selected diagnostic cohort.
    out = args.root/'burger_audit'
    inputs(out/'sync', data)
    if (out/'sync/inputs.json').read_bytes() != (args.root/'inputs.json').read_bytes():
        raise ValueError('mismatched A2 baseline')
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(analyze, tasks))
    (out/'cases.json').write_text(json.dumps(results, indent=2, allow_nan=False)+'\n')
    for r in results:
        print(r['id'],r['controller'],r['sync_status'],r['last_orbit_s'],r['h_mm'],r['failed_substeps'])
