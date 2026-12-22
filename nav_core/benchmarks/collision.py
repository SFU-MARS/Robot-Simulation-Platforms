"""Audit Burger's dev_028 decision log by rebuilding the per-period scene, including delayed repairs."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options, write_rows
from benchmarks.scenarios import ROOT, validate_set
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid, OCCUPIED
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.safety.witness import arc_step


def inspect_state(gate, x, nominal, commands, grid, world):
    scene, length = gate.model, gate.units.length
    z = gate.to_model(x)[None]
    face_h = scene.v0.margins(z, scene.faces)[:, 0] * length
    nearest = int(face_h.argmin())
    covering = sum(bool(w.covers(z)[0]) for w in scene.corners)
    h = float(scene.hj_margin(z)[0] * length - gate.margin)
    # Check the first predicted substep on a dense grid, including the original controls.
    rates = np.unique(np.r_[np.linspace(-1., 1., 201), gate.control_to_model(nominal),
                            gate.control_to_model(commands[0])])
    follow = np.repeat(z, len(rates), axis=0)
    arc_step(follow, rates, gate.sub_dt)
    residual = scene.hj_margin(follow) * length - gate.margin - (1 - gate.gamma) * h
    obs = np.argwhere(grid.state() == OCCUPIED)
    centers = grid.origin + (obs[:, ::-1] + 0.5) * grid.res
    boxes = [float(b.distance(x[:2])[0]) - gate.profile.footprint_radius for b in world.boxes]
    return dict(clearance_m=min(boxes), box=int(np.argmin(boxes)),
                grid_clearance_m=float(np.linalg.norm(centers - x[:2], axis=1).min() - gate.profile.footprint_radius),
                rect_m=float(scene.margin(z)[0] * length), h_m=h, primitive_m=float(face_h.min()),
                active='window' if h+gate.margin < face_h.min()-1e-12 else
                       ('obstacle' if nearest < gate._n_obstacle_faces else 'frontier'),
                windows=len(scene.corners), covering=covering, dense_best_m=float(residual.max()),
                nominal_residual_m=float(residual[np.searchsorted(rates, gate.control_to_model(nominal)[0])]),
                chosen_residual_m=float(residual[np.searchsorted(rates, gate.control_to_model(commands[0])[0])]))


def turn_bound(profile, world, trajectory, box_index, direction, sample_dt):
    """First sampled pose from which even fastest steering cannot avoid a vertical wall.

    Until the heading is tangent, travel along the normal is at least
    R*(1-|sin(theta)|). Check the finite face spans all possible y positions
    up to that time, or terminates at the room boundary (also a collision).
    """
    wall = world.boxes[box_index]
    radius = profile.footprint_radius
    line = wall.center[0] - direction * (wall.half[0] + radius)
    R = profile.phys['v'] / profile.phys['w_max']
    x, y, theta = np.asarray(trajectory).T
    distance = direction * (line - x)
    required = R * (1 - np.abs(np.sin(theta)))
    travel = R * np.arccos(np.clip(np.abs(np.sin(theta)), 0, 1))
    # gap0.35 has room walls at y = +/-1. The central divider ends at y = 0.175.
    lo = max(-1 + radius, wall.center[1] - wall.half[1])
    hi = min(1 - radius, wall.center[1] + wall.half[1])
    spans = (np.maximum(y - travel, -1 + radius) >= lo) & (np.minimum(y + travel, 1 - radius) <= hi)
    trapped = np.flatnonzero(spans & (direction * np.cos(theta) > 0) & (distance > 0) & (distance < required))
    if not len(trapped):
        return None
    i = int(trapped[0])
    return dict(index=i, t=i * sample_dt, available_m=float(distance[i]), required_m=float(required[i]))


def fresh_probe(profile, gate, grid, x, nominal):
    """Re-solve the same mapped corner from scratch, varying only resolution."""
    result = {}
    for dx, nt in [(0.1, 30), (0.1, 60), (0.05, 60)]:
        fresh = make_filter(profile, 'hj_cbf', gate.v0, corners=True, corner_mode='sync',
                            corner_dx=dx, corner_theta=nt, corner_grouping='cover')
        fresh(x, nominal, grid)
        z = gate.to_model(x)[None]
        result[f'{dx}_{nt}'] = float(fresh.model.hj_margin(z)[0] * gate.units.length)
    return result


def audit(folder, method, probe=False):
    profile = load_profile('burger')
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    if (cfg['robot'], cfg['split'], cfg['noise_std'], cfg['effective_sensing_range']) != (
            'burger', 'dev', 0, profile.sensor.range):
        raise ValueError('expected noise-free Burger dev with the profile range')
    manifest = json.loads((ROOT/'scenarios/burger_dev.json').read_text())
    validate_set(manifest, profile, cfg, 'dev')
    case = manifest['cases'][28]
    if case not in json.loads((folder/'scenarios.json').read_text())['cases']:
        raise ValueError('expected burger_dev_028')
    world = worlds(profile)[case['world']]['w']
    data = json.loads((folder/'trajectories'/f"{case['id']}_{method}.json").read_text())
    grid = OccupancyGrid.from_profile(profile)
    s = profile.sensor
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    kind, kw = options(cfg, 'burger', method)
    gate = make_filter(profile, kind, load_v0(ROBOTS_DIR.parent/profile.base_value), **kw)
    # run_episode divides 10 integration ticks among the four held controls (2 per hold).
    stride = gate.n_sub * max(1, 10 // gate.n_sub)
    sample_dt = profile.ctrl_dt / stride
    trajectory = np.asarray(data['trajectory'])
    box = int(np.argmin([b.distance(trajectory[-1, :2])[0] for b in world.boxes]))
    bound = (turn_bound(profile, world, trajectory, box, 1 if box == 4 else -1, sample_dt)
             if box in (2, 4) else None)
    rows = []
    probes = {}
    for row in data['decisions']:
        x = np.array(row['state'])
        pose = profile.sensor_pose(x)
        ranges = world.raycast(pose[:2], pose[2] + angles, s.range)
        grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
        before = gate.infeasible
        commands = gate(x, row['nominal'], grid)
        np.testing.assert_allclose(commands, np.ravel(row['commands']), rtol=0, atol=1e-10)
        if gate.infeasible - before != row['infeasible']:
            raise ValueError('CBF infeasibility differs from recorded trace')
        metrics = inspect_state(gate, x, row['nominal'], commands, grid, world)
        if bound and bound['index'] // stride == len(rows):
            at_bound = gate.to_model(trajectory[bound['index']])[None]
            bound['h_m'] = float(gate.model.hj_margin(at_bound)[0]*gate.units.length-gate.margin)
        if probe and round(row['t'], 2) in ([3.0, 3.2] if method == 'M4' else [58.8, 59.0]):
            probes[round(row['t'], 2)] = fresh_probe(profile, gate, grid, x, row['nominal'])
        rows.append(dict(t=row['t'], x=x[0], y=x[1], theta=x[2], nominal=row['nominal'][0],
                         applied=commands[0], infeasible=row['infeasible'], stale=row['corner_stale'], **metrics))
    end = np.array(data['trajectory'][-1])
    z = gate.to_model(end)[None]
    return rows, dict(end=end.tolist(), box=box, turn_bound=bound, fresh_h_m=probes,
                      clearance_m=float(world.distance(end[None, :2])[0] - profile.footprint_radius),
                      h_m=float(gate.model.hj_margin(z)[0]*gate.units.length-gate.margin),
                      rect_m=float(gate.model.margin(z)[0]*gate.units.length))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('method', choices=['M4', 'M5'])
    parser.add_argument('--probe', action='store_true', help='also cold-solve selected frozen scenes')
    args = parser.parse_args()
    records, contact = audit(args.folder, args.method, args.probe)
    write_rows(args.folder/f'burger_dev_028_{args.method}_audit.csv', records)
    print(json.dumps(contact, indent=2))
