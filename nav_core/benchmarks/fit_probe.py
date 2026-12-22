"""Independent wall-end stress test. Ground truth labels probes, never the fitted faces."""
import argparse
from dataclasses import replace
from itertools import product
from pathlib import Path

import numpy as np

from benchmarks.run import write_rows
from experiments.filter_batch import gap_worlds
from nav_core.mapping import OCCUPIED, OccupancyGrid
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter
from nav_core.sim.world import World


FITS = {'base': {}, 'tight': {'face_tol_cells': 1.0}, 'support': {'short_face_support': True}}


def snapshot(p, reference, degrees, seed, sigma):
    """Rotate and translate the whole scene within a larger map. One map shared by all fits."""
    yaw = np.deg2rad(degrees)
    c, s = np.cos(yaw), np.sin(yaw)
    rot = np.array([[c, s], [-s, c]])
    rng = np.random.default_rng(seed)
    shift = rng.uniform(-.5, .5, 2) * p.map.resolution
    world = World([replace(b, center=tuple(b.center @ rot + shift), yaw=b.yaw + yaw)
                   for b in reference.boxes])
    grid = OccupancyGrid((-2.8, -2.8), (5.6, 5.6), p.map.resolution)
    sensor = p.sensor
    angles = np.arange(sensor.n_rays) * sensor.fov / sensor.n_rays
    for x in np.linspace(-1.12, -.36, 20):
        state = np.r_[[x, 0.] @ rot + shift, yaw, 0.]
        pose = p.sensor_pose(state)
        ranges = world.raycast(pose[:2], angles + pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges + rng.normal(0., sigma, ranges.shape),
                            sensor.range, sensor.range_min)
    return world, grid, state, rot, shift


def occupied_clearance(grid, xy, radius):
    """Exact signed clearance outside the union of occupied cell squares. Ignore unknown cells."""
    i, j = np.nonzero(grid.state() == OCCUPIED)
    xs, ys = grid.cell_centers()
    if not len(i):
        return np.full(len(xy), np.inf)
    delta = np.abs(xy[:, None] - np.column_stack([xs[j], ys[i]])[None]) - grid.res / 2
    return np.linalg.norm(np.maximum(delta, 0), axis=2).min(axis=1) - radius


def probe(p, gates, reference, width, degrees, seed, sigma):
    world, grid, state, rot, shift = snapshot(p, reference, degrees, seed, sigma)
    radius = p.footprint_radius
    # x=0 cuts the flat wall ends. Both negative-clearance probes lie just inside the
    # true disk offset, one on each side. Positive probes span the usable throat.
    half = width / 2 - radius
    y = np.r_[-half - .01, half + .01, np.linspace(-half + .005, half - .005, 25)]
    xy = np.column_stack([np.zeros_like(y), y]) @ rot + shift
    clear = world.distance(xy) - radius
    if not (np.allclose(clear[:2], -.01) and np.all(clear[2:] > 0)):
        raise ValueError('probe geometry does not match the gap')
    z = np.column_stack([xy / p.units.length, np.full_like(y, state[2]), np.zeros_like(y)])
    grid_clear = occupied_clearance(grid, xy, radius)
    for name, gate in gates.items():
        model = gate.scene(state, grid)
        h = model.hj_margin(z) * p.units.length
        rect = model.margin(z)
        both = (h > 1e-9) & (grid_clear > 1e-9)
        yield dict(fit=name, width_m=width, angle_deg=degrees, seed=seed, noise_m=sigma,
                   faces=gate._n_obstacle_faces, false_open=int(sum(h[:2] > 1e-9)),
                   rect_open=int(sum(rect[:2] > 1e-9)), false_block=int(sum(h[2:] <= 1e-9)),
                   missed_by_both=int(sum(both[:2])), blocked_by_either=int(sum(~both[2:])),
                   grid_alone_open=int(sum(grid_clear[:2] > 1e-9)),
                   worst_unsafe_h_mm=1000 * max(h[:2]), center_blocked=bool(h[14] <= 1e-9), center_mm=h[14] * 1000)


def run(out):
    p = load_profile('qbot')
    v0 = load_v0(ROBOTS_DIR.parent / p.base_value)
    gates = {k: make_filter(p, 'hj_cbf', v0, unknown='occupied', corners=False, **kw)
             for k, kw in FITS.items()}
    refs = gap_worlds(p)
    rows = []
    for width, angle, seed, sigma in product((.7, .85), (0, 7.5, 15, 30, 45), range(310, 318), (0, .01, .02)):
        rows.extend(probe(p, gates, refs[f'gap{width:g}']['w'], width, angle, seed, sigma))
    write_rows(out, rows)
    for name in gates:
        for sigma in (0, .01, .02):
            group = [r for r in rows if r['noise_m'] == sigma and r['fit'] == name]
            print(name, sigma, {k: sum(r[k] for r in group)
                                for k in ('false_open', 'rect_open', 'false_block', 'center_blocked', 'missed_by_both', 'blocked_by_either')})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    run(parser.parse_args().out)
