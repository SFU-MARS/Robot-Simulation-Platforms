"""Repeat fixed M5 window solves in isolation after a batch. No replanning or controller tuning."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import yaml

from benchmarks.run import options, write_rows
from benchmarks.scenarios import ROOT
from experiments.filter_batch import worlds
from nav_core.mapping import OccupancyGrid
from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import make_filter, load_v0


def capture(root, robot, index, count):
    """Replay saved poses, capture exact window inputs and warm up compiled kernels."""
    profile = load_profile(robot)
    folder = root/robot
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    case = json.loads((folder/'scenarios.json').read_text())['cases'][index]
    log = json.loads((folder/'trajectories'/f"{case['id']}_M5.json").read_text())
    spec, sensor = worlds(profile)[case['world']], profile.sensor
    angles = np.arange(sensor.n_rays)*sensor.fov/sensor.n_rays
    grid = (OccupancyGrid.from_profile(profile) if spec['grid'] is None
            else OccupancyGrid(*spec['grid'], profile.map.resolution))
    kind, kw = options(cfg, robot, 'M5')
    gate = make_filter(profile, kind, load_v0(ROBOTS_DIR.parent/profile.base_value), **kw)
    captured = []
    solve = gate._solve_window

    def record(faces, spec, previous):
        win = solve(faces, spec, previous)
        job = log['repairs'][len(captured)]
        if (job['point_updates'] != win.stats.point_updates or job['tick'] != tick
                or not np.allclose(job['center_m'], np.asarray(win.grid.center)*profile.units.length)):
            raise ValueError(f"window changed for {case['id']}, tick {tick}")
        captured.append((faces, spec, previous, win))
        return win

    gate._solve_window = record
    for tick, decision in enumerate(log['decisions'], 1):
        x = np.asarray(decision['state'])
        pose = profile.sensor_pose(x)
        ranges = spec['w'].raycast(pose[:2], angles+pose[2], sensor.range)
        grid.integrate_scan(pose, angles, ranges, sensor.range, sensor.range_min)
        gate.scene(x, grid)
        if len(captured) >= count:
            gate._solve_window = solve
            return gate, captured[:count]
    raise ValueError(f"insufficient logged windows for {case['id']}")


def probe(root, repeats):
    from numba import get_num_threads
    rows = []
    for robot, count in [('burger', 4), ('qbot', 3)]:
        gate, jobs = capture(root, robot, 0, count)
        for rep in range(repeats):
            for j, (faces, spec, previous, ref) in enumerate(jobs, 1):
                start = perf_counter()
                win = gate._solve_window(faces, spec, previous)
                elapsed = perf_counter() - start
                np.testing.assert_array_equal(win.value, ref.value)
                rows.append(dict(robot=robot, id=f'{robot}_test_000', method='M5', job=j,
                                 threads=get_num_threads(), repeat=rep+1, wall_s=elapsed,
                                 sweep_s=win.stats.seconds, point_updates=win.stats.point_updates))
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--repeats', type=int, default=3)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('repeats must be positive')
    write_rows(args.root/'isolated_windows.csv', probe(args.root, args.repeats))
