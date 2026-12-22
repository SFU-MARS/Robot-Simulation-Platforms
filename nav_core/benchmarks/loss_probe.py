"""Inspect the last approach to contact on a frozen Burger M5 trace."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.cbf_audit import dense_best
from benchmarks.run import options
from benchmarks.window_boundary import advance, candidates, replay_fifo
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.mapping.occupancy import FREE
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.safety.witness import arc_step


def turn_paths(dt=.05, horizon=2.):
    """Unit-speed Dubins paths with at most one switch. Offline diagnostics only."""
    n = round(horizon/dt)
    controls = (-1., 0., 1.)
    rows = [[w]*n for w in controls]
    rows.extend([a]*k + [b]*(n-k) for a in controls for b in controls if a != b for k in range(1, n))
    z = np.zeros((len(rows), 3))
    xy = [z[:, :2].copy()]
    for w in np.array(rows).T:
        arc_step(z, w, dt)
        xy.append(z[:, :2].copy())
    return np.stack(xy, axis=1)


def path_points(z, paths):
    c, s = np.cos(z[2]), np.sin(z[2])
    return paths.reshape(-1, 2) @ np.array([[c, s], [-s, c]]) + z[:2]


def best_clearance(z, paths, world, length, radius):
    """Max over paths of min sampled ground-truth footprint clearance, metres."""
    points = path_points(z, paths)*length
    gaps = world.distance(points).reshape(paths.shape[:2]) - radius
    return float(gaps.min(axis=1).max())


def geometry_at_contact(grid, world, points, margins, length, radius, scene=None):
    """First sampled physical contact on the model's best turn, else closest approach."""
    path = int(margins.min(axis=1).argmax())
    xy = points.reshape(*margins.shape, 2)[path] * length
    gaps = world.distance(xy) - radius
    touches = np.flatnonzero(gaps <= 0.)
    k = int(touches[0] if len(touches) else gaps.argmin())
    xs, ys = grid.cell_centers()
    i, j = np.where(grid.state() != FREE)
    delta = np.abs(np.column_stack((xs[j], ys[i])) - xy[k])
    centers = np.linalg.norm(delta, axis=1).min() - radius
    cells = np.linalg.norm(np.maximum(delta - grid.res/2, 0.), axis=1).min() - radius
    result = dict(xy_m=xy[k].tolist(), sample=k, min_rectangle_to_sample_mm=margins[path, :k+1].min()*length*1000,
                  world_mm=gaps[k]*1000, cell_square_mm=cells*1000,
                  cell_center_mm=centers*1000, rectangle_mm=margins[path, k]*length*1000)
    if scene is not None and k:
        # 100 chord intervals per arc. At 0.1 m/s, |omega| <= 1, the
        # interpolation error is <= a_max * dt^2 / 8 = 0.03125 mm.
        # An additional 0.025 mm covers the nearest sample on the chord.
        f = np.linspace(0., 1., 101)[None, :, None]
        chords = (1.-f)*xy[:k, None, :] + f*xy[1:k+1, None, :]
        fine = scene.margin(chords.reshape(-1, 2)/length)*length*1000
        result.update(chord_min_mm=float(fine.min()), continuous_lower_mm=float(fine.min() - .05625))
    return result


def probe(folder, name, seconds=4.):
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    if (cfg['robot'] != 'burger' or cfg['noise_std'] or cfg['repair']['corner_queue'] != 'fifo'
            or cfg['repair']['corner_mode'] != 'delayed' or cfg['cbf']['margin']):
        raise ValueError('requires noiseless Burger M5, original zero margin and delayed FIFO')
    p = load_profile('burger')
    data = json.loads((folder/'trajectories'/f'{name}_M5.json').read_text())
    case = next(c for c in json.loads((folder/'scenarios.json').read_text())['cases'] if c['id'] == name)
    sensor, spec = p.sensor, worlds(p)[case['world']]
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    kind, kw = options(cfg, 'burger', 'M5')
    g = make_filter(p, kind, load_v0(ROBOTS_DIR.parent/p.base_value), **kw)
    if not np.isclose(g.sub_dt, .05) or not np.isclose(p.units.length, .1) or not np.isclose(p.units.time, 1.):
        raise ValueError('turn search assumes the frozen Burger speed and 50 ms substeps')
    paths = turn_paths(g.sub_dt)
    replay_fifo(g, data['repairs'])
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    scale = p.units.length*1000
    rows = data['decisions']
    previous = None
    records = []
    for row in rows:
        x = np.asarray(row['state'])
        pose = p.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        scene = g.scene(x, grid)
        if row['t'] < rows[-1]['t']-seconds-1e-8:
            continue
        scene.corners = [w.solve() for w in scene.corners]
        command = g.apply_scene(x, row['nominal'], scene)
        np.testing.assert_allclose(command, np.ravel(row['commands']), rtol=0, atol=1e-9)
        scene = g.model
        nominal = g.control_to_model(row['nominal'])
        z = g.to_model(x)
        controls = candidates(g, nominal)
        for k, u in enumerate(row['commands']):
            h = scene.hj_margin(z[None])[0]
            old = previous.hj_margin(z[None])[0] if previous is not None and k == 0 else h
            nxt = advance(g, z, controls)
            hn = scene.hj_margin(nxt)
            target = (1-g.gamma)*h
            best = hn.max()
            raw = scene.primitive_margin(z[None])[0]
            dense = dense_best(g, scene, z, nominal) if best < target else best
            chosen = advance(g, z, g.control_to_model(u)[None])[0]
            after = scene.hj_margin(chosen[None])[0]
            arc = np.repeat(z[None], 101, axis=0)
            arc_step(arc, np.full(len(arc), g.control_to_model(u)[0]), np.linspace(0., g.sub_dt, len(arc)))
            rect = scene.margin(arc)*scale
            physical = (spec['w'].distance(arc[:, :2]*p.units.length)-p.footprint_radius)*1000
            clearance = spec['w'].distance(z[None,:2]*p.units.length)[0]-p.footprint_radius
            gap = best_clearance(z, paths, spec['w'], p.units.length, p.footprint_radius)
            model_gap = None
            geometry = None
            if h >= 0 and dense < 0:
                xy = path_points(z, paths)
                distances = np.concatenate([scene.margin(chunk) for chunk in np.array_split(xy, 12)])
                margins = distances.reshape(paths.shape[:2])
                model_gap = float(margins.min(axis=1).max()*scale)
                geometry = geometry_at_contact(grid, spec['w'], xy, margins, p.units.length, p.footprint_radius, scene)
            records.append(dict(t=round(row['t']+k*g.sub_dt, 5), h_mm=h*scale, raw_mm=raw*scale,
                                map_delta_mm=(h-old)*scale, best_mm=best*scale,
                                dense_mm=dense*scale if best < target else None, turn_gap_mm=gap*1000,
                                modeled_turn_gap_mm=model_gap, geometry=geometry,
                                rect_min_mm=float(rect.min()), rect_ends_mm=rect[[0, -1]].tolist(),
                                world_min_mm=float(physical.min()),
                                slack_mm=(best-target)*scale, selected_mm=after*scale,
                                clearance_mm=clearance*1000, omega=u[0]))
            z = chosen
        previous = scene
    if g.corner_solves != len(data['repairs']):
        raise ValueError('incomplete FIFO replay')
    return records


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('case')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=4.)
    args = parser.parse_args()
    trace = probe(args.folder, args.case, args.seconds)
    args.out.write_text(json.dumps(trace, indent=2, allow_nan=False))
