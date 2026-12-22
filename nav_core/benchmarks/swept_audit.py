"""Replay Burger geometry independently of PDE publication. No controller changes."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options, worker_inputs
from benchmarks.scenarios import ROOT, digest, geometry_hash
from benchmarks.study_report import check_pairs, check_trace
from nav_core.mapping import OccupancyGrid
from nav_core.mapping.occupancy import FREE
from nav_core.robots import load_profile, ROBOTS_DIR
from nav_core.safety import make_filter
from nav_core.safety.swept import arc_bounds, command_path, constant_turns


def inputs(folder, method, extension):
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    if extension:
        cfg['cbf']['primitive_extension'] = True
        if method == 'M5':
            cfg['methods']['M5']['window_extension'] = True
    p = load_profile('burger')
    saved = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    selected = saved.pop('selected')[method]
    data = json.loads((ROOT/'scenarios/burger_test.json').read_text())
    if (saved != dict(cfg, robot='burger', nominal='mppi', split='test', effective_sensing_range=p.sensor.range)
            or selected != list(options(cfg, 'burger', method))
            or json.loads((folder/'scenarios.json').read_text()) != data
            or digest(folder/'profile.yaml') != data['profile_sha256']
            or digest(ROBOTS_DIR/'burger.yaml') != data['profile_sha256']
            or json.loads((folder/'metadata.json').read_text())['v0_sha256'] != digest(ROBOTS_DIR.parent/p.base_value)):
        raise ValueError(f'not a matched study arm: {folder}/{method}')
    with (folder/'episodes.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if r['method'] == method]
    check_pairs(rows, data['cases'], [method])
    cases = {c['id']: c for c in data['cases']}
    return [(folder, row, cases[row['id']], cfg, data['worlds'][row['world']]) for row in rows]


def replay(args):
    folder, row, case, cfg, world_hash = args
    name, method = row['id'], row['method']
    p, worlds, v0 = worker_inputs('burger', load_profile('burger').sensor.range)
    spec = worlds[case['world']]
    world = spec['w']
    if geometry_hash(world) != world_hash:
        raise ValueError('world changed')
    log = json.loads((folder/'trajectories'/f'{name}_{method}.json').read_text())
    check_trace(row, case, log, p, world, cfg)
    # The rectangle builder is identical for M4/M5. Do not run the PDE in a geometry audit.
    gate = make_filter(p, 'hj_cbf', v0, corners=False, **cfg['safety'])
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    sensor = p.sensor
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    rates = np.linspace(-1., 1., 9)
    hits, flags = [], []
    end = float(row['time_s'])
    n_steps = 0
    for r in log['decisions']:
        x, t = np.array(r['state']), r['t']
        pose = p.sensor_pose(x)
        ranges = world.raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        scene = gate.scene(x, grid)
        z = gate.to_model(x)
        u = np.ravel(r['commands'])
        path = command_path(z, u, np.full(len(u), .05))
        # Both probes use only the current scene and the proposed plan, including the last period.
        clear, _ = constant_turns(scene.faces, z, rates)
        future, _ = constant_turns(scene.faces, path[-1], rates)
        same_end, _ = constant_turns(scene.faces, path[-1], rates, steps=36)
        prefix = arc_bounds(scene.faces, path[:, :2], u, .05)[0].any()
        flags.append(dict(t=round(t, 5), now=int(clear.sum()), after=int(future.sum()), same_end=int(same_end.sum()),
                          prefix=bool(prefix), eta=r['risk']['warning'], h=r['risk']['h_mm'],
                          fail=bool(r['infeasible'])))
        # Count only executed portions, including a final 25 ms half step.
        dt = np.clip(np.round(end-t-.05*np.arange(len(u)), 8), 0., .05)
        dt = dt[dt > 0]
        n_steps += len(dt)
        used = u[:len(dt)]
        executed = command_path(z, used, dt)
        possible, certain = arc_bounds(scene.faces, executed[:, :2], used, dt)
        if possible.any():
            margins = scene.margin(executed)
            for k in np.flatnonzero(possible):
                hits.append(dict(t=round(t+k*.05, 5), certain=bool(certain[k]),
                                 ends_clear=bool(min(margins[k:k+2]) > 0.)))
    contact = None
    if row['status'] == 'collision':
        xy = np.asarray(log['trajectory'][-1][:2])
        xs, ys = grid.cell_centers()
        i, j = np.where(grid.state() != FREE)
        center = np.linalg.norm(np.column_stack((xs[j], ys[i])) - xy, axis=1).min()
        contact = dict(grid_mm=round((center-p.footprint_radius)*1000, 4),
                       world_mm=round((world.distance(xy[None])[0]-p.footprint_radius)*1000, 4),
                       face_mm=round(scene.margin((xy/p.units.length)[None])[0]*p.units.length*1000, 4))
    return dict(id=name, method=method, extension=bool(cfg['cbf'].get('primitive_extension')),
                status=row['status'], end=round(end, 5), contact=contact, hits=hits,
                flags=flags, executed=n_steps)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('folder', type=Path)
    ap.add_argument('method', choices=['M4', 'M5'])
    ap.add_argument('--extension', action='store_true')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    jobs = inputs(args.folder, args.method, args.extension)
    with ProcessPoolExecutor(args.workers) as pool, args.out.open('x') as f:
        for result in pool.map(replay, jobs):
            print(json.dumps(result, allow_nan=False), file=f, flush=True)
