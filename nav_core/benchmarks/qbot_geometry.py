"""Offline geometry ablation for QBot M5. Never feed oracle geometry back to the controller."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np
import yaml

from benchmarks.run import options, write_rows
from benchmarks.scenarios import ROOT, digest, validate_set
from experiments.filter_batch import worlds
from nav_core.mapping import OCCUPIED, OccupancyGrid, extract_obstacles
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.safety.scene import Scene, place_faces


def box_edges(world, radius):
    """Exact wall directions with square joins. This is not the exact disk offset at corners."""
    for box in world.boxes:
        c, s = np.cos(box.yaw), np.sin(box.yaw)
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * (np.array(box.half) + radius)
        pts = corners @ np.array([[c, s], [-s, c]]) + box.center
        for a, b in zip(pts, np.roll(pts, -1, axis=0)):
            n = (a + b) / 2 - box.center
            yield a, b, n / np.linalg.norm(n)


def primitive_scene(gate, segments):
    scale = gate.units.length
    faces = place_faces(gate.v0, [(a / scale, b / scale, n) for a, b, n in segments])
    return Scene(gate.v0, faces, None, gate.clearance, gate.horizon)


def geometry(gate, grid, world):
    r = gate.profile.footprint_radius
    raw = extract_obstacles(grid).faces
    scenes = {}
    for name, tol in [('base', None), ('tight', grid.res)]:
        faces = extract_obstacles(grid, offset=r, tol=tol).faces
        scenes[name] = primitive_scene(gate, [(f.a, f.b, f.normal) for f in faces])
        if name == 'base':
            original = np.array([f.length for f in faces])
    scenes['box'] = primitive_scene(gate, box_edges(world, r))
    return raw, original, scenes


def disk_clearance(grid, raw, xy, radius):
    """Euclidean distance to occupied cell squares and to uninflated finite segments, minus radius."""
    i, j = np.nonzero(grid.state() == OCCUPIED)
    xs, ys = grid.cell_centers()
    cells = np.column_stack([xs[j], ys[i]])
    d = np.full(len(xy), np.inf)
    for chunk in range(0, len(cells), 64):
        delta = np.abs(xy[:, None] - cells[None, chunk:chunk + 64]) - grid.res / 2
        d = np.minimum(d, np.linalg.norm(np.maximum(delta, 0), axis=-1).min(axis=1))
    seg = Scene._seg_dist(xy, np.array([f.a for f in raw]), np.array([f.b for f in raw]))
    return d - radius, seg - radius


def span(values):
    """Widest contiguous run of positive 1 mm samples, measured between first and last."""
    cuts = np.diff(np.r_[0, np.asarray(values) > 1e-9, 0])
    lengths = np.flatnonzero(cuts == -1) - np.flatnonzero(cuts == 1)
    return max(0, int(lengths.max(initial=0)) - 1)


def section(gate, grid, raw, lengths, scenes, width, x):
    # Restrict all layers to the physical throat band, even in front of the wall.
    half_mm = round(1000 * (width / 2 - gate.profile.footprint_radius))
    y = np.arange(-half_mm, half_mm + 1) / 1000
    xy = np.column_stack([np.full_like(y, x), y])
    scale = gate.units.length
    z = np.column_stack([xy / scale, np.zeros_like(xy)])  # heading 0, speed 0
    cells, fitted = disk_clearance(grid, raw, xy, gate.profile.footprint_radius)
    out = dict(x_m=x, band_mm=2 * half_mm, cell_disk_mm=span(cells), fit_disk_mm=span(fitted))
    for name, model in scenes.items():
        rect = model.margin(z)
        hj = model.hj_margin(z)
        out[name + '_rect_mm'] = span(rect)
        out[name + '_hj_mm'] = span(hj)
        out[name + '_hj_max_mm'] = hj.max() * scale * 1000
        out[name + '_hj_center_mm'] = hj[half_mm] * scale * 1000
        if name == 'base':
            # Isolate only the tangential extension to l_min, keeping the same thickness.
            f = model.faces
            delta = z[None, :, :2] - f.center[:, None]
            c, s = np.cos(f.beta)[:, None], np.sin(f.beta)[:, None]
            along = np.abs(delta[..., 0] * c + delta[..., 1] * s)
            across = np.abs(delta[..., 1] * c - delta[..., 0] * s)
            clipped = np.maximum(along - lengths[:, None] / (2 * scale), across - f.half_wid[:, None])
            out['unextended_rect_mm'] = span(clipped.min(axis=0))
    return out


def decision(gate, scenes, d):
    x, u = np.array(d['state']), np.array(d['nominal'])
    z = gate.to_model(x)
    zn = gate.plant_model.step_batch(z[None], gate.control_to_model(u)[None], gate.sub_dt)
    row = dict(v=x[3], nominal_a=u[0], logged_a=np.mean(d['commands'], axis=0)[0],
               modified=d['modified'], logged_h_mm=d['risk']['h_mm'])
    for name, model in scenes.items():
        h, hn = model.hj_margin(np.vstack([z, zn])) * (1000 * gate.units.length)
        row[name + '_h_mm'] = h
        row[name + '_slack_mm'] = hn - (1 - gate.gamma) * h
        row[name + '_a'] = gate.apply_scene(x, u, model)[:, 0].mean()
    if row['base_h_mm'] < row['logged_h_mm'] - 1e-6:
        raise ValueError('obstacle-only margin below recorded full margin')
    return row


def inspect_case(folder, case, spec, status, gate):
    p, world = gate.profile, spec['w']
    grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], p.map.resolution))
    data = json.loads((folder/'trajectories'/f"{case['id']}_M5.json").read_text())
    ds = data['decisions']
    gap = case['world'].startswith('gap')
    timeout = status == 'timeout'
    end = len(ds) - 1 if timeout else next(i for i, d in enumerate(ds) if d['state'][0] >= 0)
    entry = next((i for i, d in enumerate(ds) if d['state'][0] >= -.4), None) if gap else None
    s = p.sensor
    angles = np.arange(s.n_rays) * s.fov / s.n_rays
    rows, sections = [], []
    previous = None
    for i, d in enumerate(ds[:end + 1]):
        x = np.array(d['state'])
        pose = p.sensor_pose(x)
        phi = angles + pose[2]
        ranges = world.raycast(pose[:2], phi, s.range)
        grid.integrate_scan(pose, angles, ranges, s.range, s.range_min)
        tail = timeout and i > end - round(10 / p.ctrl_dt)
        if not tail and i not in (entry, end):
            continue
        state = grid.state()
        if not np.array_equal(state, previous):
            raw, lengths, scenes = geometry(gate, grid, world)
            previous = state
        key = dict(id=case['id'], world=case['world'], status=status, tick=i)
        if tail:
            rows.append(dict(**key, **decision(gate, scenes, d)))
        if i == end or i == entry:
            hit = (ranges >= s.range_min) & (ranges < s.range)
            endpoints = pose[:2] + ranges[hit, None] * np.column_stack([np.cos(phi[hit]), np.sin(phi[hit])])
            err = np.abs(world.distance(endpoints)).max()
            cells, fitted = disk_clearance(grid, raw, x[None, :2], p.footprint_radius)
            for phase in (['entry'] if i == entry else []) + (['end'] if i == end else []):
                common = dict(**key, phase=phase, robot_x=x[0], robot_y=x[1], ray_error_m=err,
                              true_clear_m=world.distance(x[None, :2])[0] - p.footprint_radius,
                              cell_clear_m=cells[0], fit_clear_m=fitted[0])
                if gap:
                    for xx in (-.30, 0.):
                        sections.append(dict(**common, **section(gate, grid, raw, lengths, scenes,
                                                                float(case['world'][3:]), xx)))
                else:
                    sections.append(common)
    return rows, sections


def audit(root):
    folder = root / 'qbot'
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    p = load_profile('qbot')
    meta = json.loads((folder/'metadata.json').read_text())
    manifest = ROOT/'scenarios/qbot_test.json'
    if (cfg['noise_std'] != 0 or meta['config_sha256'] != digest(ROOT/'study.yaml')
            or meta['manifest_sha256'] != digest(manifest)
            or meta['v0_sha256'] != digest(ROBOTS_DIR.parent/p.base_value)):
        raise ValueError('expected the frozen noise-free study')
    data = json.loads(manifest.read_text())
    validate_set(data, p, cfg, 'test')
    kind, kw = options(cfg, 'qbot', 'M4')
    gate = make_filter(p, kind, load_v0(ROBOTS_DIR.parent/p.base_value), **dict(kw, unknown='free', monitor=False))
    specs = worlds(p)
    with (folder/'episodes.csv').open() as f:
        status = {(r['id'], r['method']): r['status'] for r in csv.DictReader(f)}
    rows, sections = [], []
    for case in data['cases']:
        outcome = status[case['id'], 'M5']
        if outcome == 'timeout' or (case['world'].startswith('gap') and outcome == 'reached'):
            tail, samples = inspect_case(folder, case, specs[case['world']], outcome, gate)
            rows.extend(dict(r, M0=status[case['id'], 'M0']) for r in tail)
            sections.extend(samples)
    write_rows(root/'geometry_tail.csv', rows)
    # Arena snapshots have no channel width or throat cross-section.
    schema = dict.fromkeys(k for row in sections for k in row)
    write_rows(root/'geometry_sections.csv', [dict(schema, **row) for row in sections])
    subset = [r for r in rows if r['M0'] == 'reached']
    for arm in ('base', 'tight', 'box'):
        print(arm, 'negative nominal slack:', sum(r[arm + '_slack_mm'] < 0 for r in subset), '/', len(subset))
    print(len(rows), Counter((r['phase'], r['status']) for r in sections))


def audit_dev(folder):
    """At each strict failure, evaluate the current state on both sides of the scan update."""
    cfg = yaml.safe_load((folder/'resolved_config.yaml').read_text())
    if (cfg['split'], cfg['robot'], cfg['noise_std'], cfg['safety']['unknown']) != ('dev', 'qbot', 0, 'occupied'):
        raise ValueError('expected noise-free QBot development data with frontier')
    p = load_profile('qbot')
    if cfg['effective_sensing_range'] != p.sensor.range:
        raise ValueError('expected the profile sensing range')
    kind, kw = options(cfg, 'qbot', 'M4')
    gate = make_filter(p, kind, load_v0(ROBOTS_DIR.parent/p.base_value), **kw)
    specs, sensor = worlds(p), p.sensor
    angles = np.arange(sensor.n_rays) * sensor.fov / sensor.n_rays
    with (folder/'episodes.csv').open() as f:
        cases = [r for r in csv.DictReader(f) if r['method'] == 'M5' and int(r['cbf_infeasible'])]
    rows = []
    for case in cases:
        spec = specs[case['world']]
        world = spec['w']
        grid = (OccupancyGrid.from_profile(p) if spec['grid'] is None
                else OccupancyGrid(*spec['grid'], p.map.resolution))
        ds = json.loads((folder/'trajectories'/f"{case['id']}_M5.json").read_text())['decisions']
        for i, d in enumerate(ds):
            x = np.array(d['state'])
            pose = p.sensor_pose(x)
            z = gate.to_model(x)[None]
            if d['infeasible'] and i:
                before = gate.scene(x, grid).hj_margin(z)[0] * 1000 * gate.units.length
            ranges = world.raycast(pose[:2], angles + pose[2], sensor.range)
            grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
            if d['infeasible']:
                after = gate.scene(x, grid).hj_margin(z)[0] * 1000 * gate.units.length
                rows.append(dict(id=case['id'], tick=i, infeasible=d['infeasible'],
                                 previous_grid_mm=before if i else None, current_grid_mm=after,
                                 logged_m5_mm=d['risk']['h_mm'],
                                 clearance_mm=1000 * (world.distance(x[:2])[0] - p.footprint_radius)))
    if rows:
        write_rows(folder/'geometry_failures.csv', rows)
    print(folder, len(rows), 'decisions with strict failures')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--dev', action='store_true', help='trace failed M5 decisions in a dev run folder')
    args = parser.parse_args()
    (audit_dev if args.dev else audit)(args.root)
