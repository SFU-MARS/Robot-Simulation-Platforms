"""Inspect a QBot development decision on its recorded map. No ground-truth planner input."""
import argparse
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options
from benchmarks.scenarios import validate_set, ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid, OCCUPIED
from nav_core.nominal import CostMap
from nav_core.robots import load_profile, ROBOTS_DIR
from nav_core.safety import load_v0, make_filter


def gap_costs(profile, grid, goal, x, cfg):
    """Compare stopping and reversing toward the middle on exactly the same map."""
    cm = CostMap(grid, goal, profile.footprint_radius)
    radius = profile.footprint_radius
    dt, horizon = cfg['mppi']['dt'], cfg['mppi']['horizon']
    cg, dist = cm.lookup(np.array([x[:2], [0., 0.]]))
    _, j = cm._cell(np.zeros((1, 2)))
    report = dict(c2g_m=cg.tolist(), edt_m=dist.tolist(), occupied=int((grid.state() == OCCUPIED).sum()),
                  open_cells_at_wall=int((cm.obst[:, j[0]] > radius).sum()))
    # Brake to zero vs accelerate backwards and steer until aligned with the gap.
    z = np.tile(x, (2, 1))
    controls = np.zeros((2, 2))
    controls[1, 0] = profile.model.u_low[0]
    clearance, geodesic = [], np.zeros(2)
    for _ in range(horizon):
        controls[0, 0] = -z[0, 3] / dt
        # Reverse bearing towards (0,0) equals the outward heading from there.
        yaw = np.arctan2(x[1], x[0]) - z[1, 2]
        controls[1, 1] = np.arctan2(np.sin(yaw), np.cos(yaw)) / dt
        z = profile.model.step_batch(z, np.clip(controls, profile.model.u_low, profile.model.u_high), dt)
        cg, dist = cm.lookup(z[:, :2])
        clearance.append(dist - radius)
        geodesic += 0.1 * cg
    geodesic += 2 * cg
    clearance = np.array(clearance)
    hard = 1e3 * (clearance <= 0).sum(axis=0)
    report.update(end_xy=z[:, :2].tolist(), geodesic=geodesic.tolist(), hard=hard.tolist(),
                  min_grid_clearance_m=clearance.min(axis=0).tolist(), costs={})
    for margin in (0.08, 0.04, 0.02):
        soft = 0.5 * np.exp(-clearance / margin).sum(axis=0)
        report['costs'][margin] = dict(soft=soft.tolist(), total=(geodesic + hard + soft).tolist())
    return report


def constraint(gate, x, nominal, commands):
    """First substep on an uncorrected 4D scene. All h values in physical metres."""
    scene = gate.model
    z = gate.to_model(x)
    controls = np.stack([gate.control_to_model(u) for u in (nominal, commands[0])])
    follow = gate.plant_model.step_batch(np.tile(z, (2, 1)), controls, gate.sub_dt)
    states = np.vstack([z, follow])
    h = (scene.hj_margin(states) - gate.margin_model) * gate.units.length
    margins = scene.v0.margins(scene._v0_states(states), scene.faces)
    active = margins.argmin(axis=0)
    kinds = ['obstacle' if k < gate._n_obstacle_faces else 'frontier' for k in active]
    return dict(h_m=h.tolist(), residual_m=(h[1:] - (1 - gate.gamma) * h[0]).tolist(),
                active=kinds, face_indices=active.tolist(), obstacle_faces=gate._n_obstacle_faces,
                frontier_faces=len(scene.faces) - gate._n_obstacle_faces)


def diagnose(folder, index, method, period, audit=False):
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    if tuple(cfg.get(k) for k in ('robot', 'split', 'nominal', 'noise_std')) != ('qbot', 'dev', 'mppi', 0):
        raise ValueError('requires a noise-free QBot MPPI development run')
    profile = load_profile('qbot')
    data = json.loads((ROOT/'scenarios/qbot_dev.json').read_text())
    validate_set(data, profile, cfg, 'dev')
    if not 0 <= index < len(data['cases']):
        raise ValueError('invalid dev index')
    case = data['cases'][index]
    if case not in json.loads((folder/'scenarios.json').read_text())['cases']:
        raise ValueError('recorded scenario mismatch')
    profile = replace(profile, sensor=replace(profile.sensor, range=cfg['effective_sensing_range']))
    spec = worlds(profile)[case['world']]
    grid = (OccupancyGrid.from_profile(profile) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], profile.map.resolution))
    trace = folder/'trajectories'/f"{case['id']}_{method}.json"
    rows = json.loads(trace.read_text())['decisions']
    if not 0 <= period < len(rows):
        raise ValueError('decision outside trace')
    s = profile.sensor
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    if audit and method != 'M4':
        raise ValueError('constraint audit requires M4')
    if method == 'M4':
        kind, kw = options(cfg, 'qbot', method)
        gate = make_filter(profile, kind, load_v0(ROBOTS_DIR.parent/profile.base_value), **kw)
    rejected = Counter()
    for k, row in enumerate(rows if audit else rows[:period+1]):
        x = np.array(row['state'])
        xs = profile.sensor_pose(x)
        ranges = spec['w'].raycast(xs[:2], xs[2] + angles, s.range)
        grid.integrate_scan(xs, angles, ranges, s.range, s.range_min)
        if k != period and not audit:
            continue
        if method == 'M4':
            commands = gate(x, row['nominal'], grid)
            np.testing.assert_allclose(commands, row['commands'], atol=1e-10, rtol=0)
            info = constraint(gate, x, row['nominal'], commands)
            if info['residual_m'][0] < 0:
                rejected[info['active'][1]] += 1
        if k == period:
            result = {key: row[key] for key in ['t', 'state', 'nominal', 'commands', 'goal_m']}
            if case['world'].startswith('gap'):
                result['stop_vs_reverse'] = gap_costs(profile, grid, case['goal'], x, cfg)
            if method == 'M4':
                result['cbf'] = info
    if audit:
        result['audit'] = dict(periods=len(rows), first_nominal_rejected_by=dict(rejected),
                               modified_periods=sum(r['modified'] for r in rows), infeasible=gate.infeasible)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('index', type=int, help='zero-based QBot development index')
    parser.add_argument('method', choices=['M0', 'M4'])
    parser.add_argument('--period', type=int, default=100)
    parser.add_argument('--audit', action='store_true', help='verify every M4 command and count first-step violations')
    args = parser.parse_args()
    print(json.dumps(diagnose(args.folder, args.index, args.method, args.period, args.audit), indent=2, allow_nan=False))
